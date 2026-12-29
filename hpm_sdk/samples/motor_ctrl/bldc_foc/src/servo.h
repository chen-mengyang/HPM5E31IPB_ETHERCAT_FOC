/* SPDX-License-Identifier: BSD-3-Clause */
#if PWM_FREQUENCY != 20000U
#error "Recalculate servo timing and discrete gains before changing the PWM frequency"
#endif

/* Runtime electrical angle offset in radians, calibrated by the 'align' command. */
extern volatile float electrical_offset_rad;

static inline float encoder_electrical_rad(void)
{
    uint32_t phase = ENCODER_DIRECTION * feedback.count_q8 * MOTOR_POLE_PAIRS;
    return (float)(phase & ((ENCODER_CPR << 8) - 1U)) * (MCL_2PI / (ENCODER_CPR * 256.0f));
}



static void voltage_ab(float alpha, float beta)
{
    mcl_control_svpwm_duty_t duty;
    if (motor0.control.method.svpwm(alpha, beta, motor0.cfg.mcl.physical.motor.vbus, &duty) != mcl_success ||
        hpm_mcl_drivers_update_bldc_duty(&motor0.drivers, duty.a, duty.b, duty.c) != mcl_success) {
        stop_motor(fault_mcl);
    }

}

static float clamp_axis(float x, float bound)
{
    return MIN(MAX(x, -bound), bound);
}

/* Keep reverse-motion checks independent of the temporary no-motion switch. */
static bool progress_fault(int64_t signed_counts)
{
    return signed_counts <= -40 || (ENABLE_STALL_TRIP && signed_counts < 40);
}

/* u, v are mid-point-subtracted 12-bit ADC counts (992.7 counts per Ampere). */
static void servo_tick(int u, int v)
{
    unsigned k = run_ticks - 1;
    float ia = (float)u / CURRENT_COUNTS_PER_AMP;
    float ib = (float)v / CURRENT_COUNTS_PER_AMP;

    if (test_mode == test_neutral) {
        static int64_t neutral_origin;
        if (!k) {
            neutral_origin = feedback.position;
            trace[0] = u;
            trace[1] = v;
            trace[2] = -u - v;
            trace[3] = (int)start_attempts;
        }
        if (llabs(feedback.position - neutral_origin) > 100) {
            stop_motor(fault_stall);
            return;
        }
        if (k >= PWM_FREQUENCY / 10U) {
            stop_motor(fault_none);
        } else {
            if (k >= PWM_FREQUENCY / 20U) record_adc_window(0);
            voltage_ab(0, 0);
        }
        return;
    }
    if (test_mode == test_probe) {
        unsigned step = k / 400U;
        if (step >= 4) {
            stop_motor(fault_none);
            return;
        }
        if (k % 400 == 100) {
            trace[2 * step] = u;
            trace[2 * step + 1] = v;
        }
        float value = step & 1 ? -0.22f : 0.22f;
        voltage_ab(step < 2 ? value : 0, step < 2 ? 0 : value);
        return;
    }
    /* d-axis alignment: alpha-axis current strong enough to overcome breakaway torque
     * pulls the rotor d-axis to electrical zero, then records the encoder offset. */
    if (test_mode == test_align) {
        static float align_sum;
        static int64_t align_origin;
        if (!k) {
            align_sum = 0;
            align_origin = feedback.position;
        }
        if (k >= 30000U) {
            float raw = encoder_electrical_rad();
            float offset = -raw;
            while (offset > MCL_PI) offset -= MCL_2PI;
            while (offset < -MCL_PI) offset += MCL_2PI;
            electrical_offset_rad = offset;
            align_result_deg = offset * (180.0f / MCL_PI);
            trace[0] = (int)(feedback.position - align_origin);
            trace[1] = (int)(align_result_deg * 100.0f);
            stop_motor(fault_none);
        } else {
            float ed = 0.21f - ia;
            align_sum = clamp_axis(align_sum + ed * (12.5f / PWM_FREQUENCY), VDQ_MAX_VOLTS);
            float valpha = clamp_axis(align_sum + ed * SERVO_CURRENT_KP, VDQ_MAX_VOLTS);
            voltage_ab(valpha, 0.0f);
        }
        return;
    }
    /* Short fixed-axis voltage check. */
    if (test_mode == test_cal) {
        float volts;
        if (k >= 40000U) {
            stop_motor(fault_none);
            return;
        }
        volts = cal_volts * MIN(1.0f, (float)k / 10000.0f);
        voltage_ab(volts, 0.0f);
        if (k % 20U == 0U) {
            trace[0] = (int)(volts * 1000.0f);
            trace[1] = u;
            trace[2] = v;
        }
        return;
    }

    /* Independent rotating field: no encoder-derived commutation during measurement.
     * 1/8 turn ramp, 1/8 turn settle, two measured revolutions, then brake. */
    if (test_mode == test_encscan) {
        static int64_t check_pos;
        static float initial_field;
        static unsigned ref_min, ref_max;
        unsigned rev = scan_ticks;
        unsigned ramp = rev / 4U;
        unsigned settle = rev / 8U;
        unsigned hold = PWM_FREQUENCY / 2U;
        unsigned start = hold + ramp + settle;
        unsigned end = start + 2U * rev;
        if (!k) {
            check_pos = feedback.position;
            initial_field = encoder_electrical_rad() + electrical_offset_rad;
            ref_min = feedback.errors;
            ref_max = incomplete_pairs;
        }
        if (k >= end + ramp) {
            scan_ready = feedback.errors == ref_min && incomplete_pairs == ref_max;
            stop_motor(scan_ready ? fault_none : fault_sensor);
            return;
        }
        if (k % 5000U == 0) {
            int moved = (int)(feedback.position - check_pos) * direction;
            check_pos = feedback.position;
            if (abs(moved) > ENCODER_CPR / 4 ||
                (k >= start && k < end && moved < 100)) {
                stop_motor(fault_stall);
                return;
            }
        }
        float turns = 0;
        float scale = 1;
        if (k < hold) {
            scale = (float)k / hold;
        } else if (k < hold + ramp) {
            float t = (float)(k - hold) / ramp;
            turns = 0.125f * t * t;
        } else if (k < end) {
            turns = 0.125f + (float)(k - hold - ramp) / rev;
        } else {
            float t = (float)(k - end) / ramp;
            turns = 2.25f + 0.125f * t * (2.0f - t);
            scale = 1.0f - t;
        }
        if (k >= start && k <= end && (k - start) % (rev / SCAN_BINS) == 0) {
            unsigned index = (k - start) / (rev / SCAN_BINS);
            scan_counts[index] = feedback.raw >> 2;
        }
        /* Integrate measured current in the encoder frame for each electrical revolution.
         * Average opposite directions offline to reject friction torque. */
        if (k >= start && k < end && (k - start) % 16U == 0) {
            unsigned j = (k - start) / (rev / 8U);
            float angle = encoder_electrical_rad() + electrical_offset_rad;
            float cs = cosf(angle), sn = sinf(angle);
            float beta = (u + 2.0f * v) * 0.57735027f;
            scan_d[j] += (int32_t)(16.0f * (cs * u + sn * beta));
            scan_q[j] += (int32_t)(16.0f * (cs * beta - sn * u));
        }
        float volts = open_voltage;
        if (peak_filtered > ADC_FOLDBACK_COUNTS) {
            volts = MAX(0.0f, volts - 0.003f);
        } else {
            volts += 0.0001f;
        }
        open_voltage = volts = MIN(volts, OPEN_LOOP_VOLTS * scale);
        float phi = initial_field + direction * (MCL_2PI * MOTOR_POLE_PAIRS) * turns;
        voltage_ab(volts * cosf(phi), volts * sinf(phi));
        return;
    }
    if (test_mode == test_cal2) {
        /* Both readings are samples at a fixed PWM phase, not DC input current. */
        if (k >= 40000U) {
            stop_motor(fault_none);
            return;
        }
        static int64_t sum_u, sum_v;
        static unsigned cnt;
        if (!k) {
            sum_u = sum_v = cnt = 0;
        }
        float volts = cal2_volts * MIN(k, 10000U) / 10000.0f;
        unsigned pk = peak_filtered;
        if (pk > 1650U) {
            float r = 1650.0f / (float)pk;
            volts *= r * r;
        }
        voltage_ab(volts, 0.0f);
        if (k >= 10000U) {
            sum_u += u;
            sum_v += last_bus;
            ++cnt;
            if (cnt >= 20000U) {
                cal2_u = (int)(sum_u / (int64_t)cnt);
                cal2_b = (int)(sum_v / (int64_t)cnt);
                cal2_n = (int)cnt;
                sum_u = sum_v = cnt = 0;
            }
        }
        return;
    }
    /* Stationary 0.2 A current hold (id_ref = target, iq_ref = 0): pure ohmic
     * load, no back-EMF, no regenerative bus pumping. Runs until stopped. */
    if (test_mode == test_iqhold) {
        static float id_s_h, iq_s_h;
        if (!k) {
            id_s_h = iq_s_h = 0;
        }
        float theta = encoder_electrical_rad() + electrical_offset_rad;
        if (theta < 0) theta += MCL_2PI;
        float c = cosf(theta), sn = sinf(theta);
        float beta = (ia + 2.0f * ib) * 0.57735027f;
        float id = c * ia + sn * beta;
        float iq = c * beta - sn * ia;
        float target = iqhold_amps * MIN(k, 10000U) / 10000.0f;
        float ed = target - id, eq = 0.0f - iq;
        id_s_h = clamp_axis(id_s_h + ed * (40.0f / PWM_FREQUENCY), 4.0f);
        iq_s_h = clamp_axis(iq_s_h + eq * (40.0f / PWM_FREQUENCY), 4.0f);
        float vd = clamp_axis(id_s_h + ed * 0.5f, 4.0f);
        float vq = clamp_axis(iq_s_h + eq * 0.5f, 4.0f);
        if (vd * vd + vq * vq > 16.0f) {
            float f = 4.0f / sqrtf(vd * vd + vq * vq);
            vd *= f;
            vq *= f;
        }
        unsigned pk = peak_filtered;
        if (pk > ADC_FOLDBACK_COUNTS) {
            float atten = (float)ADC_FOLDBACK_COUNTS / (float)pk;
            vd *= atten;
            vq *= atten;
        }
        if (k % 20U == 0U) {
            trace[0] = 0;
            trace[1] = 0;
            trace[2] = 0;
            trace[3] = 0;
            trace[4] = (int)(target * 1000.0f);
            trace[5] = (int)(id * 1000.0f);
            trace[6] = 0;
            trace[7] = (int)(iq * 1000.0f);
            command_mw = (int)(1500.0f * (vd * id + vq * iq));
            open_voltage = sqrtf(vd * vd + vq * vq);
        }
        voltage_ab(c * vd - sn * vq, sn * vd + c * vq);
        return;
    }

    bool rock = test_mode == test_position && position_profile == pos_rock;
    bool swing = test_mode == test_position && position_profile == pos_swing;
    if (swing) {
        k = swing_tick(k);
        run_ticks = k + 1U;
    }
    static float id_sum, iq_sum, speed_sum, speed, iq_ref;
    static int64_t origin, last, monitor, progress_origin;
    static unsigned slow_ms;
    static int target;
    if (!k) {
        slow_ms = 0;
        origin = last = monitor = progress_origin = feedback.position;
        id_sum = iq_sum = speed_sum = speed = iq_ref = 0;
        target = 0;
    }
    unsigned limit_ms = rock ? ROCK_DURATION_MS : test_mode == test_position ? 8000U :
                        (test_mode == test_cont || test_mode == test_iqhold || test_mode == test_staircal) ? 600000U :
                        test_mode >= test_torque ? leg_duration_ms(leg) :
                        (test_mode == test_hold ? (pair_sweep ? 3250U : 5500U) : test_mode == test_current ? 7000U : 3000U);
    if (k >= limit_ms * 20U) {
        stop_motor(fault_none);
        return;
    }
    int x = (int)(feedback.position - origin);
    float theta = encoder_electrical_rad() + electrical_offset_rad;
    if (theta < 0) theta += MCL_2PI;
    float c = cosf(theta), s = sinf(theta);
    float beta = (ia + 2.0f * ib) * 0.57735027f;
    float id = c * ia + s * beta;
    float iq = c * beta - s * ia;
    float id_ref = 0;
    if (test_mode == test_hold) {
        unsigned ramp = MIN(MIN(k, limit_ms * 20U - k), 5000U);
        id_ref = 0.10f * ramp / 5000.0f;
        if (pair_sweep) {
            static const float levels[] = {0, 0, 0.08f, 0.13f, 0.18f, 0.13f, 0.08f, 0,
                                           -0.08f, -0.13f, -0.18f, -0.13f, -0.08f, 0, 0};
            unsigned i = k / 5000U;
            float weight = MIN(k % 5000U, 1000U) * 0.001f;
            id_ref = levels[i] + (levels[i + 1] - levels[i]) * weight;
        }
        if (abs(x) > 100) {
            stop_motor(fault_stall);
            return;
        }
    }
    if (k % 20U == 0) {
        unsigned ms = k / 20;
        int delta = (int)(feedback.position - last);
        last = feedback.position;
        speed += 0.22f * (delta * (60000.0f / ENCODER_CPR) - speed);
        if (fabsf(speed) > SERVO_TRIP_RPM || abs(delta) > SERVO_MAX_DELTA) {
            stop_motor(fault_stall);
            return;
        }
        float ref = 0;
        if (test_mode == test_spin) {
            if (fabsf(speed) >= 25.0f || abs(delta) > 12 || x < -40 ||
                (ms && ms % 1000U == 0 && progress_fault(last - monitor))) {
                stop_motor(fault_stall);
                return;
            }
            if (ms % 1000U == 0) monitor = last;
            unsigned ramp = MIN(MIN(ms, limit_ms - ms), 250U);
            float amps = 0.10f;
            if (spin_steps) {
                amps = 0.15f;
                if (ms > 1400U) {
                    amps += 0.05f * MIN(ms - 1400U, 250U) / 250.0f;
                }
            }
            iq_ref = amps * ramp / 250.0f;
        } else if (test_mode == test_current) {
            iq_ref = current_amps(ms);
        } else if (test_mode == test_cont) {
            static float cur_rpm;
            if (!k) cur_rpm = 0;
            cur_rpm += clamp_axis(cont_rpm - cur_rpm, 0.2f);
            ref = cur_rpm;
        } else if (test_mode == test_torque || test_mode == test_stairs) {
            if (test_mode == test_torque) {
                iq_ref = torque_amps(ms, direction);
            } else {
                ref = stair_rpm(ms, direction);
            }
            if (ms && ms % 500U == 0) {
                int moved = (int)(last - monitor) * direction;
                monitor = last;
                float avg = moved * (120.0f / ENCODER_CPR);
                if (progress_fault(moved) || (test_mode == test_stairs && ms % 6000U >= 2000U &&
                    fabsf(avg - fabsf(ref)) > 0.2f * fabsf(ref))) {
                    stop_motor(fault_stall);
                    return;
                }
            }
        } else if (test_mode == test_turns) {
            float feed;
            target = turns_target(ms, &feed);
            int error = target - x;
            if (abs(error) > 700 || (ms % 8000U == 7999U &&
                (abs(error) > 24 || fabsf(speed) > 4.0f))) {
                stop_motor(fault_stall);
                return;
            }
            ref = clamp_axis(feed + error * SERVO_POSITION_KP, 60.0f);
        } else if (test_mode == test_staircal) {
            /* Speed staircase for current calibration: 300/600/900/1200 RPM,
             * each stage 15 s with a 2 s linear transition, then repeats. */
            static const float sp[5] = {300.0f, 600.0f, 900.0f, 1200.0f, 300.0f};
            unsigned st = (ms / 15000U) % 4U;
            unsigned t = ms % 15000U;
            ref = sp[st] + (sp[st + 1U] - sp[st]) * (float)MIN(t, 2000U) / 2000.0f;
            target = (int)st + 1;
        } else if (test_mode == test_speed) {
            float scale = MIN(MIN(ms, 3000U - ms), 500U) / 500.0f;
            ref = direction * speed_rpm * scale;
            if (ms && ms % 500 == 0) {
                int change = (int)(last - monitor) * direction;
                monitor = last;
                if (progress_fault(change)) {
                    stop_motor(fault_stall);
                    return;
                }
            }
        } else if (test_mode == test_position) {
            /* Cascade position PID (with velocity feedforward) -> speed PI -> current PI.
             * 8 s repeating cycle: 0 -> +1 turn -> 0 -> -1 turn -> 0. */
            unsigned pms = ms % 8000U;
            float pfeed;
            if (rock) {
                target = rock_target(ms, &pfeed);
                if (rock_outside_limits(ms, x, target - x, speed)) {
                    stop_motor(fault_stall);
                    return;
                }
            } else if (swing) {
                target = swing_target(ms, &pfeed);
            } else if (position_profile == pos_quarter) {
                /* Four 90-degree moves with zero endpoint velocity and 500 ms dwell. */
                static const int points[] = {0, 4096, 0, -4096, 0};
                unsigned t = pms < 500U ? 0U : pms - 500U;
                unsigned leg_index = MIN(t / 1750U, 3U);
                float r = MIN(t - leg_index * 1750U, 1250U) / 1250.0f;
                int span = points[leg_index + 1] - points[leg_index];
                target = points[leg_index] + (int)(span * r * r * (3.0f - 2.0f * r));
                pfeed = span * (288.0f / ENCODER_CPR) * r * (1.0f - r);
            } else if (pms < 1000U) {
                target = 0; pfeed = 0;
            } else if (pms < 1800U) {
                target = (int)(16384.0f * (float)(pms - 1000U) / 800.0f);
                pfeed = 75.0f;
            } else if (pms < 3000U) {
                target = 16384; pfeed = 0;
            } else if (pms < 3800U) {
                target = (int)(16384.0f * (1.0f - (float)(pms - 3000U) / 800.0f));
                pfeed = -75.0f;
            } else if (pms < 4800U) {
                target = 0; pfeed = 0;
            } else if (pms < 5600U) {
                target = -(int)(16384.0f * (float)(pms - 4800U) / 800.0f);
                pfeed = -75.0f;
            } else if (pms < 6800U) {
                target = -16384; pfeed = 0;
            } else if (pms < 7600U) {
                target = -(int)(16384.0f * (1.0f - (float)(pms - 6800U) / 800.0f));
                pfeed = 75.0f;
            } else {
                target = 0; pfeed = 0;
            }
            if (position_profile != pos_full &&
                (abs(target - x) > 640 || fabsf(speed) > 45.0f ||
                 (swing && abs(x) > SWING_EXTENT + 128))) {
                stop_motor(fault_stall);
                return;
            }
            if (swing && (ms == SWING_FIRST_MS || ms == SWING_FIRST_MS + SWING_HALF_MS)) {
                swing_endpoint = true;
            }
            static float i_pos;
            if (!k) i_pos = 0;
            float perr = (float)(target - x);
            if (fabsf(perr) < 4000.0f) {
                i_pos = clamp_axis(i_pos + perr * SERVO_POSITION_KI, 30.0f);
            } else {
                i_pos *= 0.99f;
            }
            if (position_profile != pos_full) pfeed += SERVO_POSITION_KD * pfeed;
            ref = clamp_axis(pfeed + SERVO_POSITION_KP * perr + i_pos - SERVO_POSITION_KD * speed,
                             rock ? 15.0f : position_profile != pos_full ? 30.0f : 100.0f);
        }
        if (test_mode != test_current && test_mode != test_iqhold && test_mode != test_torque &&
            test_mode != test_hold && test_mode != test_spin) {
            float error = ref - speed;
            if (swing) {
                iq_ref = swing_speed_pi(error, &speed_sum, peak_filtered > ADC_FOLDBACK_COUNTS);
            } else {
                speed_sum = clamp_axis(speed_sum + error * SERVO_SPEED_KI_TICK, SERVO_SPEED_INT_AMPS);
                float iq_limit = (rock || (test_mode == test_position && position_profile == pos_quarter))
                               ? QUARTER_LIMIT_AMPS : SERVO_SPEED_LIMIT_AMPS;
                iq_ref = clamp_axis(SERVO_SPEED_KP * error + speed_sum, iq_limit);
            }
        }
        /* Do not wait for the 500 ms window or coast through a stuck ramp. */
        if (test_mode == test_speed || test_mode == test_cont || swing || rock) {
            int sign = ref < 0 ? -1 : 1;
            if (fabsf(ref) < 5.0f || (last - progress_origin) * sign >= 32) {
                progress_origin = last;
                slow_ms = 0;
            } else if (++slow_ms >= 200U) {
                stop_motor(fault_stall);
                return;
            }
        }
        /* Trace currents in mA, targets in mA or tenths of RPM. */
        trace[0] = target;
        trace[1] = x;
        trace[2] = (int)(ref * 10);
        trace[3] = (int)(speed * 10);
        trace[4] = (int)(id_ref * 1000.0f);
        trace[5] = (int)(id * 1000.0f);
        trace[6] = (int)(iq_ref * 1000.0f);
        trace[7] = (int)(iq * 1000.0f);
    }
    float ed = id_ref - id, eq = iq_ref - iq;
    if (peak_filtered <= ADC_FOLDBACK_COUNTS) {
        id_sum = clamp_axis(id_sum + ed * SERVO_CURRENT_KI_TICK, VDQ_MAX_VOLTS);
        iq_sum = clamp_axis(iq_sum + eq * SERVO_CURRENT_KI_TICK, VDQ_MAX_VOLTS);
    }
    float vd = id_sum + ed * SERVO_CURRENT_KP;
    float vq = iq_sum + eq * SERVO_CURRENT_KP;
    float norm = vd * vd + vq * vq;
    bool sweep = test_mode == test_hold && pair_sweep;
    float limit = sweep || test_mode == test_spin ? 0.42f : VDQ_MAX_VOLTS;
    if (norm > limit * limit) {
        float factor = limit / sqrtf(norm);
        vd *= factor;
        vq *= factor;
        id_sum = clamp_axis(vd - ed * SERVO_CURRENT_KP, VDQ_MAX_VOLTS);
        iq_sum = clamp_axis(vq - eq * SERVO_CURRENT_KP, VDQ_MAX_VOLTS);
    }
    if (test_mode == test_spin) open_voltage = MIN(sqrtf(norm), limit);
    if (sweep && k % 5000U >= 3000U) {
        record_adc_window(k / 5000U + 1U);
        static float sums[8];
        float values[] = {id * 1000.0f, iq * 1000.0f, u, v, vd * 1000.0f, vq * 1000.0f, last_w, last_bus};
        for (unsigned j = 0; j < 8; ++j) {
            if (k % 5000U == 3000U) sums[j] = 0;
            sums[j] += values[j];
        }
        if (k % 5000U == 4999U) {
            pair_data[0] = k / 5000U + 1;
            pair_data[1] = (int)(id_ref * 1000.0f);
            for (unsigned j = 0; j < 8; ++j) pair_data[j + 2] = (int)roundf(sums[j] / 2000);
        }
    }
    unsigned pk = peak_filtered;
    if (pk > ADC_FOLDBACK_COUNTS) {
        /* Quadratic voltage pull-back near ADC full scale; integrators are
         * frozen above (see above) so current cannot run into saturation. */
        float ratio = (float)ADC_FOLDBACK_COUNTS / (float)pk;
        float atten = ratio * ratio;
        vd *= atten;
        vq *= atten;
    }
    if (k % 20U == 0) {
        command_mw = (int)(1500.0f * (vd * id + vq * iq));
    }
    if (test_mode == test_cont || test_mode == test_iqhold) {
        open_voltage = sqrtf(vd * vd + vq * vq);
    }
    {
        static float isum;
        static unsigned inum;
        isum += sqrtf(id * id + iq * iq);
        if (++inum >= PWM_FREQUENCY) {
            iavg_ma = (int)(isum / (float)inum * 1000.0f);
            isum = 0;
            inum = 0;
        }
    }
    {
        static int wmin = 1000000, wmax = -1000000;
        static int vsum;
        int qm = (int)(iq * 1000.0f);
        if (qm < wmin) wmin = qm;
        if (qm > wmax) wmax = qm;
        vsum += (int)(vq * 1000.0f);
        if (k % 20U == 19U) {
            iqmin_ma = wmin; iqmax_ma = wmax; vqavg_mv = vsum / 20;
            wmin = 1000000; wmax = -1000000; vsum = 0;
        }
    }
    vd_mv = (int)(vd * 1000.0f);
    vq_mv = (int)(vq * 1000.0f);
    open_voltage = sqrtf(vd * vd + vq * vq);
    voltage_ab(c * vd - s * vq, s * vd + c * vq);
}

/* SPDX-License-Identifier: BSD-3-Clause
 * HPM5E31MC. PWM0 is a clock source only. No inverter output or motor code.
 * Based on the SDK adc16 preemption and qeiv2/sincos examples.
 */
#include "board.h"
#include "hpm_adc16_drv.h"
#include "hpm_trgm_drv.h"
#include "hpm_pwmv2_drv.h"
#include "hpm_mchtmr_drv.h"
#include "hpm_clock_drv.h"
#include "hpm_gpio_drv.h"
#include "console.h"
#include <stdio.h>
#include <stdarg.h>
#include <string.h>

#define TRG BOARD_BLDC_ADC_TRG
#define PWM BOARD_BLDCPWM
#define HZ 20000U
#define N 20000U
#define WARM 32U
#define U BOARD_BLDC_ADC_CH_U
#define V BOARD_BLDC_ADC_CH_V
#define W BOARD_BLDC_ADC_CH_W
#define B BOARD_BLDC_ADC_CH_IBUS
#define D BOARD_BLDC_ADC_CH_VBUS
#define T BOARD_BLDC_ADC_CH_NTC
#define DONE adc16_event_trig_complete
#define WORD(a, j) data[a][4U * TRG + (j)]
static ADC16_Type *const adc[2] = {BOARD_BLDC_ADC_U_BASE, BOARD_BLDC_ADC_V_BASE};
ATTR_PLACE_AT_NONCACHEABLE_BSS_WITH_ALIGNMENT(ADC_SOC_DMA_ADDR_ALIGNMENT)
static volatile uint32_t data[2][ADC_SOC_PMT_MAX_DMA_BUFF_LEN_IN_4BYTES];

typedef struct {
    const char *name;
    uint8_t cmp, mid, slots, ch[6];
} test_t;
static const test_t tests[] = {
    {"single", 16, 1, 1, {U,0,0,V,0,0}},
    {"foc",    BOARD_BLDCPWM_CMP_TRIG_CMP, 0, 3, {U,W,D,V,B,T}},
    {"middle", BOARD_BLDCPWM_CMP_TRIG_CMP, 1, 3, {U,W,D,V,B,T}},
    {"swap",   BOARD_BLDCPWM_CMP_TRIG_CMP, 0, 3, {V,B,T,U,W,D}},
    {"pairI",  16, 1, 3, {U,V,W,U,V,W}},
    {"pairB",  16, 1, 3, {B,D,T,B,D,T}},
    {"order",  20, 0, 3, {D,W,U,T,B,V}},
    {"repeat", 20, 0, 3, {U,W,D,V,B,T}},
};
typedef struct {
    uint32_t sum, lo, hi, first;
    uint64_t ss;
} stats_t;
static stats_t stats[6];
static const test_t *test;
static unsigned period, tick_hz, pwm_hz;
static volatile unsigned frames;
static unsigned late, stale, tag, gaps, extra, lo_phase, hi_phase, lo_dt, hi_dt;
static uint32_t start, last, first_dt, warm_dt, warm_count, cycle_zero;
static void say(const char *fmt, ...)
{
    char s[CONSOLE_LINE_SIZE];
    va_list va;
    va_start(va, fmt);
    int len = vsnprintf(s, sizeof(s), fmt, va);
    va_end(va);
    while (!console_ready()) {}
    if (len > 0 && len < (int)sizeof(s)) console_send(s, len);
}
static void outputs_off(void)
{
    HPM_GPIO0->DO[GPIO_DO_GPIOD].CLEAR = 0x3fU;
    HPM_GPIO0->OE[GPIO_DO_GPIOD].SET = 0x3fU;
    for (unsigned i = 0; i < 6; ++i)
        HPM_IOC->PAD[IOC_PAD_PD00 + i].FUNC_CTL = IOC_PD00_FUNC_CTL_GPIO_D_00;
}

SDK_DECLARE_EXT_ISR_M(BOARD_BLDC_ADC_IRQn, bench_isr)
void bench_isr(void)
{
    unsigned phase = pwmv2_get_counter_value(PWM, pwm_counter_0) >> 8;
    uint32_t time = mchtmr_get_count(HPM_MCHTMR);
    unsigned s0 = adc16_get_status_flags(adc[0]);
    if (!(s0 & DONE)) return;
    adc16_clear_status_flags(adc[0], s0);
    unsigned s1 = adc16_get_status_flags(adc[1]);
    adc16_clear_status_flags(adc[1], s1);
    unsigned n = frames;
    if (n >= N) return;
    if (warm_count < WARM) {
        if (warm_count == 1) first_dt = time - last;
        if (warm_count > 1 && time - last < warm_dt) warm_dt = time - last;
        ++warm_count;
        last = time;
        for (unsigned a = 0; a < 2; ++a)
            for (unsigned j = 0; j < test->slots; ++j) WORD(a,j) = 0;
        return;
    }
    /* Invalidate all six words after reading. No output uses these buffers.
     * An unchanged analog voltage must still produce a fresh tagged DMA word. */
    if (!(s1 & DONE)) ++late;
    extra |= (s0 | s1) & ~DONE;
    for (unsigned a = 0; a < 2; ++a) {
        for (unsigned j = 0; j < test->slots; ++j) {
            unsigned i = 3*a+j;
            union { uint32_t raw; adc16_pmt_dma_data_t p; } v;
            v.raw = WORD(a,j);
            WORD(a,j) = 0;
            if (!v.raw) ++stale;
            if (!v.p.cycle_bit) ++cycle_zero;
            if (v.p.adc_ch != test->ch[i] || v.p.trig_ch != TRG || v.p.seq_num != j) ++tag;
            unsigned x = v.p.result;
            stats_t *s = &stats[i];
            if (!n) s->first = v.raw;
            if (x < s->lo) s->lo = x;
            if (x > s->hi) s->hi = x;
            s->sum += x;
            s->ss += x*x;
        }
    }
    if (n) {
        unsigned dt = time - last;
        if (dt < lo_dt) lo_dt = dt;
        if (dt > hi_dt) hi_dt = dt;
        if (dt < tick_hz / HZ / 2 || dt > tick_hz / HZ * 3 / 2) ++gaps;
        if (phase < lo_phase) lo_phase = phase;
        if (phase > hi_phase) hi_phase = phase;
    } else start = time;
    last = time;
    if (n+1 == N) pwmv2_disable_counter(PWM, pwm_counter_0);
    __asm volatile ("fence rw,rw" ::: "memory");
    frames = n+1;
}

static bool setup(void)
{
    adc16_config_t cfg;
    adc16_get_default_config(&cfg);
    cfg.res = adc16_res_16_bits;
    cfg.conv_mode = adc16_conv_mode_preemption;
    cfg.adc_clk_div = BOARD_BLDC_ADC_CLOCK_DIV;
    cfg.sel_sync_ahb = false;
    const uint8_t channels[] = {U,V,W,B,D,T};
    for (unsigned a = 0; a < 2; ++a) {
        unsigned hz = board_init_adc_clock(adc[a], true) / cfg.adc_clk_div;
        say("ADC%u hz=%u sample=%u\r\n", a,hz,BOARD_BLDC_ADC_CHANNEL_SAMPLE_CYCLE);
        if (!hz || hz > ADC16_SOC_CONV_CLK_FREQ_MAX || adc16_init(adc[a], &cfg) != status_success) return false;
        adc16_channel_config_t channel;
        adc16_get_channel_default_config(&channel);
        channel.sample_cycle = BOARD_BLDC_ADC_CHANNEL_SAMPLE_CYCLE;
        for (unsigned i = 0; i < sizeof(channels); ++i) {
            channel.ch = channels[i];
            if (adc16_init_channel(adc[a], &channel) != status_success) return false;
        }
        adc16_init_pmt_dma(adc[a], core_local_mem_to_sys_address(BOARD_RUNNING_CORE, (uint32_t)data[a]));
    }
    trgm_output_t route = {0};
    route.type = trgm_output_same_as_input;
    route.input = BOARD_BLDC_PWM_TRG_ADC;
    trgm_output_config(BOARD_BLDCPWM_TRGM, BOARD_BLDC_TRG_ADC, &route);
    pwmv2_counter_burst_disable(PWM, pwm_counter_0);
    pwmv2_counter_select_data_offset_from_shadow_value(PWM,pwm_counter_0,PWMV2_SHADOW_INDEX(0));
    pwmv2_set_reload_update_time(PWM,pwm_counter_0,pwm_reload_update_on_reload);
    intc_m_enable_irq_with_priority(BOARD_BLDC_ADC_IRQn, 2);
    return true;
}

static bool capture(const test_t *t)
{
    test = t;
    unsigned cmp_value = t->mid ? (period-1)/2 : 1;
    pwmv2_disable_counter(PWM,pwm_counter_0);
    pwmv2_shadow_register_unlock(PWM);
    pwmv2_set_shadow_val(PWM,PWMV2_SHADOW_INDEX(0),period-1,0,false);
    pwmv2_set_shadow_val(PWM,PWMV2_SHADOW_INDEX(9),cmp_value,0,false);
    pwmv2_select_cmp_source(PWM,t->cmp,cmp_value_from_shadow_val,PWMV2_SHADOW_INDEX(9));
    pwmv2_cmp_select_counter(PWM,t->cmp,pwm_counter_0);
    pwmv2_shadow_register_lock(PWM);
    pwmv2_issue_shadow_register_lock_event(PWM);
    if (pwmv2_set_trigout_cmp_index(PWM,0,t->cmp) != status_success) return false;
    for (unsigned a = 0; a < 2; ++a) {
        adc16_pmt_config_t p = {0};
        p.trig_ch = TRG;
        p.trig_len = t->slots;
        p.inten[p.trig_len-1] = true;
        for (unsigned j = 0; j < p.trig_len; ++j) {
            p.adc_ch[j] = t->ch[3*a+j];
            WORD(a,j) = 0;
        }
        if (adc16_set_pmt_config(adc[a], &p) != status_success ||
            adc16_enable_pmt_queue(adc[a], TRG) != status_success) return false;
        adc16_clear_status_flags(adc[a], adc16_get_status_flags(adc[a]));
    }
    memset(stats,0,sizeof(stats));
    for (unsigned i = 0; i < 6; ++i) stats[i].lo = 65535;
    late = stale = tag = gaps = extra = hi_phase = hi_dt = 0;
    lo_phase = lo_dt = UINT32_MAX;
    warm_count = first_dt = cycle_zero = 0;
    warm_dt = UINT32_MAX;
    frames = 0;
    adc16_enable_interrupts(adc[0], DONE);
    uint64_t timeout = mchtmr_get_count(HPM_MCHTMR) + 2ULL*tick_hz;
    pwmv2_enable_counter(PWM,pwm_counter_0);
    while (frames < N && mchtmr_get_count(HPM_MCHTMR) < timeout) {}
    pwmv2_disable_counter(PWM,pwm_counter_0);
    adc16_disable_interrupts(adc[0], DONE);
    __asm volatile ("fence rw,rw" ::: "memory");
    unsigned n = frames;
    say("WARM %s discarded=%u first_dt=%u later_min=%u cycle_zero=%u\r\n",
        t->name,warm_count,first_dt,warm_dt,cycle_zero);
    say("RUN %s cmp=%u at=%u n=%u elapsed=%u dt=%u..%u phase=%u..%u late=%u stale=%u tag=%u gaps=%u extra=%x\r\n",
        t->name,t->cmp,cmp_value,n,last-start,lo_dt,hi_dt,lo_phase,hi_phase,late,stale,tag,gaps,extra);
    if (n != N) return false;
    for (unsigned i = 0; i < 6; ++i) {
        if (i%3 >= t->slots) continue;
        stats_t *s = &stats[i];
        say("CH %s adc=%u slot=%u ch=%u first=%08x min=%u max=%u sum=%u ss=%u%09u\r\n",
            t->name,i/3,i%3,t->ch[i],s->first,s->lo,s->hi,s->sum,(unsigned)(s->ss/1000000000U),(unsigned)(s->ss%1000000000U));
    }
    return true;
}

int main(void)
{
    board_init_clock();
    outputs_off();
    board_init_pmp();
    if (!console_init_pins()) return 1;
    init_adc_bldc_pins();
    tick_hz = clock_get_frequency(clock_mchtmr0);
    pwm_hz = clock_get_frequency(clock_pwm0);
    period = pwm_hz / HZ;
    board_delay_ms(300);
    say("BENCH outputs=OFF pwm=%u period=%u timer=%u\r\n",pwm_hz,period,tick_hz);
    bool ok = setup();
    for (unsigned i = 0; ok && i < sizeof(tests)/sizeof(tests[0]); ++i) {
        ok = capture(&tests[i]);
    }
    for (;;) {
        say("BENCH %s outputs=OFF n=%u\r\n",ok ? "END" : "FAILED",frames);
        board_delay_ms(500);
    }
}

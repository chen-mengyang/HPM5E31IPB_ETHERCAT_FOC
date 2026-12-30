# HPM5E31MC BLDC FOC 速度环实测

本例程使用 MT6816 编码器、20 kHz d/q 电流环和 1 kHz 增量式速度 PID。2026-12-31 在 24 V 台架上完成了正反转 100 RPM 和正转 300 RPM 测试。下图为当前参数下的正反转结果。

![正反转各 15 秒的转速、Iq 给定与实测电流](tests/measurements/speed_pid_pm100_20261231/directions.png)

| 目标转速 | 运行时间 | RUN 点数 | 稳态位移平均转速 | 稳态 Iq 采样均值 | 数据 |
| --- | ---: | ---: | ---: | ---: | --- |
| +100 RPM | 15 s | 150 | +100.01 RPM | −0.142 A | [CSV](tests/measurements/speed_pid_pm100_20261231/pos.csv) · [串口日志](tests/measurements/speed_pid_pm100_20261231/pos.log) |
| −100 RPM | 15 s | 150 | −100.00 RPM | +0.101 A | [CSV](tests/measurements/speed_pid_pm100_20261231/neg.csv) · [串口日志](tests/measurements/speed_pid_pm100_20261231/neg.log) |
| +300 RPM | 10 s | 100 | +300.02 RPM | −0.162 A | [CSV](tests/measurements/speed_300rpm_20261231/rpm300.csv) · [串口日志](tests/measurements/speed_300rpm_20261231/rpm300.log) |

三次运行都以 `OFF` 结束，未记录编码器错误或控制器故障。稳态统计排除前 2 秒。正转以编码器累计位置增加为准，本机正转时 Iq 为负。

## 控制参数与代码

[速度环](src/speed_loop.h) 每 20 个有效电流环周期更新一次。用编码器累计位移和有效采样间隔计算机械转速，一阶低通系数为 0.2。以目标转速减去滤波转速得到误差 `e`，采样周期 `T = 0.001 s`。

```text
Δu[k] = Kp × (e[k] − e[k−1]) + Ki × T × e[k]
      + Kd / T × (e[k] − 2 × e[k−1] + e[k−2])
Iq_ref[k] = clamp(Iq_ref[k−1] + SPEED_IQ_SIGN × Δu[k], −1.45 A, +1.45 A)
```

| 参数 | 初始值 | 当前值 | 单位 |
| --- | ---: | ---: | --- |
| Kp | 0.004 | 0.009 | A/RPM |
| Ki | 0.08 | 0.04 | A/(RPM·s) |
| Kd | 0.0000002 | 0.000003 | A·s/RPM |

本机 `SPEED_IQ_SIGN = −1`。每次接通桥臂前用新鲜的编码器位置初始化速度环，Id 给定为 0。速度环保留限幅后的 Iq 作为下一次增量的起点。调参时只修改上表三项。[电流环](src/servo.h)、[电流限制与电机参数](src/foc_config.h)保持原配置。

## 复测方法

> **上电前注意**　当前 [control_tick()](src/bldc_foc.c) 中根据 `peak` 触发过流停机的判断仍被注释。±1.45 A 只限制电流指令，实测电流可能超过该值。复测前应固定电机，清空旋转区域，确认外部限流、急停和现场断电手段有效。其他电机或接线需先核对电角度零点和反馈极性。

### 1. 编译与烧录

在配置好 HPM SDK、RISC-V GCC、CMake、Ninja 和 OpenOCD 的 PowerShell 中进入本例程目录。本次使用 FT2232 和板载 Flash。烧录会替换板上应用。

```powershell
$build = Join-Path $env:TEMP "hpm5e31mc_foc_speed"
cmake -S . -B $build -G Ninja -DBOARD=hpm5e31mc -DHPM_BUILD_TYPE=flash_xip -DCMAKE_BUILD_TYPE=release
if ($LASTEXITCODE) { throw "CMake configuration failed" }
cmake --build $build
if ($LASTEXITCODE) { throw "Build failed" }
$elf = (Resolve-Path "$build/output/demo.elf").Path.Replace('\','/')
$cfg = (Resolve-Path "../../../boards/openocd").Path
openocd.exe -s $cfg -f probes/ft2232.cfg -f soc/hpm5e00.cfg -f boards/hpm5e31mc.cfg -c "bindto 127.0.0.1; gdb_port disabled; tcl_port disabled; telnet_port disabled; program {$elf} verify reset exit"
```

确认 OpenOCD 输出 `Verified OK`。仅检查算法时可在主机或 RV32 模拟器运行 [speed_loop_test.c](tests/speed_loop_test.c)，包含增量计算、跨圈、丢帧间隔、限幅与复位测试。

### 2. 接线与启动检查

- MT6816 使用 SPI1，PC10 接时钟、PC11 接片选、PC12 接 MISO、PC13 接 MOSI，每机械圈 16384 计数。
- 板端 PC09 发送、PC08 接收，与串口适配器共地。测试机使用 COM6，115200、8N1、无流控。命令以回车或换行结束。
- 上电后保持轴静止。检查连续的 `OFF` 行、`fault=0`、`mt=0`、稳定的 `pos` 和约 24 V 的母线电压。可发送 `idle` 和 `offset` 检查采样及零点。
- 本次采集脚本在启动前检查多帧静止数据，要求位置变化不超过 4 个计数，母线电压在 22～26 V 之间。遇到故障先排查原因。

### 3. 分次运行与采集

每次从静止的 `OFF` 状态单独启动。上位机开始记录串口后发送一条速度命令，并从发出命令时开始计时。到时发送 `stop`，确认连续回报 `OFF` 且位置稳定，再开始下一项。**固件不会根据下表的测试时长自动停机。**

| 测试 | 命令 | 上位机计时 | 结束动作 |
| --- | --- | ---: | --- |
| 正转 | `speed 100` | 15 s | `stop`，等待停稳 |
| 反转 | `speed -100` | 15 s | `stop`，等待停稳 |
| 正转 | `speed 300` | 10 s | `stop`，等待停稳 |

- `!` 可立即请求停机。`speed 0` 仍保持速度闭环。运行中发送有效的 `iq`、`current`、`id` 或 `dq` 命令会退出速度模式。
- 本次上位机在超过 450 ms 没有有效速度帧、采样 |Iq| 超过 1.5 A、出现故障或转速异常时提前发送停机命令。±100 RPM 测试按指令方向折算后的速度窗口为 −40～200 RPM，+300 RPM 为 −40～360 RPM。这些检查由上位机执行。串口断开时停机命令可能无法送达。
- 记录全部 `RUN` 行以及启动和停止前后的 `OFF` 行。串口每 100 ms 上报一次，最后一帧可能在上位机发出停止命令后才接收完。按帧状态和 `tick` 整理数据。

## 调参前后对比

以初始参数解除外加负载后的 30 秒记录为基准，截取前 15 秒，与调参后的正转记录比较。两次测试的前 2 秒用于计算启动采样超调，余下 130 点用于稳态统计。没有初始参数下的反转基准。

![正转 100 RPM 调参前后的启动、稳态转速与 Iq 波形](tests/measurements/speed_pid_pm100_20261231/comparison.png)

| +100 RPM 指标 | 初始参数 | 当前参数 |
| --- | ---: | ---: |
| 启动采样超调 | 39.53% | 5.77% |
| 稳态转速采样峰峰值 | 14.17 RPM | 11.51 RPM |
| 稳态转速总体标准差 | 4.04 RPM | 3.82 RPM |
| 稳态 Iq 采样标准差 | 27.49 mA | 32.80 mA |

启动采样超调明显减小，稳态转速峰峰值下降 18.8%，同时 Iq 采样标准差有所增加。[15 秒基准 CSV](tests/measurements/speed_pid_pm100_20261231/baseline.csv) · [对比统计 CSV](tests/measurements/speed_pid_pm100_20261231/summary.csv)

## 300 RPM 波形与采样限制

![正转 300 RPM 全程与稳态放大波形，含 0.2 秒位移法转速](tests/measurements/speed_300rpm_20261231/waveforms.png)

从首个 RUN 点算起，0.8 s 时首次采到 300.41 RPM。稳态速度反馈采样均值为 302.51 RPM，同期累计位移计算值为 300.02 RPM。300 RPM 对应每秒 5 圈，10 Hz 串口每圈只采两点，记录中位置反复落在相近的两个角度。固定相位采样可能使瞬时反馈均值出现偏差。图中另绘制了每 0.2 s 位移对应的平均速度，便于对照。

- 时间轴按 `(tick − 首帧 tick) / 20000` 换算。原始日志每行开头是主机接收时间，单位 ms。
- 位移平均转速为 `60 × Δposition_counts / (16384 × Δt)`，其中 Δt 以秒计。稳态均值取稳态首末点，`position_rpm_200ms` 列按当前点与前两个采样间隔之前的点计算。
- `rpm` 为固件滤波反馈。串口中的 `iq` 和 `iq_ref` 为 mA，CSV 中的 `iq_A` 和 `iq_ref_A` 已换算为 A。曲线连接采样点，没有额外平滑。10 Hz 数据无法确定 1 kHz 速度环或 20 kHz 电流环的全部瞬时峰值。

## 初始参数的历史记录

### 解除外加负载后正转 100 RPM

持续 30 秒，共 300 点。图右放大前 2 秒，用于观察启动超调。[CSV](tests/measurements/speed_100rpm_20261231/retest.csv) · [串口日志](tests/measurements/speed_100rpm_20261231/retest.log)

![初始 PID 参数下 100 RPM 的 30 秒记录及启动放大图](tests/measurements/speed_100rpm_20261231/retest.png)

### 首次加载时提前停机

现场施加载荷后，转速降至接近零，Iq 给定触及 −1.45 A，实测最低 −1.475 A。随后采到 200.73 RPM，上位机在 3.60 秒发出停机命令并确认 `OFF`。这次异常工况未纳入调参基准。[CSV](tests/measurements/speed_100rpm_20261231/load.csv) · [串口日志](tests/measurements/speed_100rpm_20261231/load.log)

![初始参数下施加载荷后转速变化和 Iq 限幅记录](tests/measurements/speed_100rpm_20261231/load.png)

相关记录见 [PWM 触发 ADC 测试](tests/pwm_adc/README.md)。

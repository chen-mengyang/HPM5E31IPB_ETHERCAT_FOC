# HPM5E31MC 的 PWM 触发 ADC 实测

板子使用 24 V 电源、MT6816 和 COM6，串口为 115200 8N1。按启动顺序保留了独立测试、挡位测试及最终零点复测的日志。驱动关断时的测试不要求拆除电机。

## 例程选择

本次改动前遍历了工作区内 312 份 app.yaml 和 15,180 个源码及包含文件，按工程归并 PWM、ADC、PMT 和触发路由的匹配。共 17 个候选，包含重复移植和非 PWM0 触发的例子。

| 本地 SDK 例程 | 用法 |
|---|---|
| [drivers/adc/adc16](../../../../drivers/adc/adc16/src/adc16.c) | 首选。用抢占模式、20 kHz 硬件触发、非缓存 DMA、通道号和队列槽位检查。 |
| [drivers/qeiv2/sincos](../../../../drivers/qeiv2/sincos/src/qeiv2.c) 和 sin_togi | 参考同时触发两路 ADC 的配置，无需运行编码器算法。 |
| [motor_ctrl/bldc_smc](../../../bldc_smc/src/bldc_smc.c) 和 bldc_foc | 对照 CMP20、影子寄存器和电流采样中断。诊断程序不链接电机驱动。 |
| bldc_hfi、bldc_littlevgl_foc、bldc_offline_param_detection、bldc_over_zero、step_motor_closed_loop、step_motor_foc | 包含运动或参数辨识逻辑，不作裸 ADC 基准。 |
| ethercat/ecat_cia402、multicore/erpc/erpc_motor/core1、opener/motor | 含相似 FOC 路径，额外的协议栈没有必要。 |
| drivers/adc/adc12、adc16_differential、drivers/rdc | ADC IP、差分序列或触发源和这块板的相电流采样不一致。 |

## 独立程序

从本目录用已设置 SDK 的命令行构建。使用单独的构建目录。烧入它会替换板上的应用。

```powershell
cmake -S . -B "$env:TEMP/hpm5e31mc_adc_bench_1229" -G Ninja -DBOARD=hpm5e31mc -DHPM_BUILD_TYPE=flash_xip -DCMAKE_BUILD_TYPE=release
cmake --build "$env:TEMP/hpm5e31mc_adc_bench_1229"
```

[bench.c](bench.c) 把 PD00～PD05 保持为 GPIO 低电平。只使用 PWM0 的内部计数器，未向桥臂输出 PWM。串口记录从 `BENCH outputs=OFF` 开始，到 `BENCH END` 结束。运行 `python analyze.py` 可复查本次记录，也支持传入另一份完整日志路径。电机控制程序需要单独编译、烧录。

- PWM0 时钟 200 MHz，周期 10,000 拍，TRGO0 经 TRGM0 到 ADCX_PTRGI0A。ADC0、ADC1 各 50 MHz，采样设置 20 周期，16 位单端转换。
- 依次做单槽对照、FOC 同配置、半周期触发、ADC 互换、同源并采两组、倒序和重复测试。FOC 配置第 0 槽同时采 U 和 V，第 1 槽采 W 和 IBUS，第 2 槽采 VBUS 和 NTC。W 比 U、V 晚一个转换槽。中断入口的 PWM 计数不能当作模拟采样时刻。
- [首次切换记录](../measurements/pwm_adc_startup.txt)出现过缩短的首间隔。[正式日志](../measurements/pwm_adc_bench.txt)单独记录每次切换后的 32 帧预热，第一间隔最短 21 µs。稳态每组 20,000 帧，8 组共 160,000 帧、880,000 个转换结果。间隔 1199～1201 个 24 MHz 计时拍，约 49.96～50.04 µs。未检出漏帧、空 DMA 字、标签错误、ADC1 未完成或冲突。
- [逐通道统计](../measurements/pwm_adc_bench.csv)保留原始 16 位刻度及等效 12 位刻度。同一输入接到两个 ADC 时，三相通道的两路均值差最多 1.872 个 16 位计数，约 0.117 个 12 位计数。这里比较的是均值，无外部标定器。

## 电机板带电静止记录

本次只执行了一次 100 ms 零电压矢量和一次 3.25 s 静止 d 轴扫描，未给转速指令。下列数据在修正启动零点之前取得。运行 `python current.py` 复算[原始窗口统计](../measurements/adc_windows.csv)，脚本本身不访问硬件。

- 关断状态下，U、V 均值分别比当次启动使用的整数零点高 5.75、5.49 个等效 12 位计数。接通零矢量后，U、V、W 比关断均值再变化 +3.06、+1.08、+1.78 个计数。两种状态不共用同一实测基线。
- 每档只取最后 100 ms 的 2,000 帧。使用实测的独立 W 通道，未用 −U−V 代替。以零矢量实测均值为基线，13 档的 U+V+W 残差 RMS 1.20，最大绝对值 2.24 个计数。±180 mA 给定的三相半差为 −159.24、+149.85、+7.51 个计数。静止轴角决定三相分配。
- [串口记录](../measurements/adc_pair_serial.txt)中反馈和给定共用相同换算系数。数据可以核对方向、重复性与三相相对一致性，无法以此标定绝对安培数。固定 PWM 时刻的 IBUS 也不代表电源平均电流。还未验证旋转或堵转时的采样窗口和模拟前端增益。

## FOC 修正和复查

FOC 现在检查两路完成标志、触发冲突、帧间隔、六个 DMA 字的更新位与触发号、通道号、槽号。不合格的帧不进入控制环，运行中触发 ADC 停机。启动后先等 300 ms，再累计 4,000 个有效 PWM 帧做零点，运行中不再更新。保留现有 12 位控制与过流阈值单位，未增加电流上限。

最终固件只做了三次停机复位复测，详见上级目录的 measurements 下的 adc_cal_boot1～3 和 adc_cal_stats1～3。各次标定与后续静止窗口的四通道均值差绝对值均小于 1.05 个等效 12 位计数。该比较不含接通桥臂后的偏差。串口只读命令如下。

| 命令 | 数据 |
|---|---|
| `adcraw` | 最近一帧通过检查的 16 位 U、V、W、IBUS、VBUS、NTC，以及有效帧和丢弃原因计数 |
| `idle` | 四通道零点、扣零后的 12 位偏差、母线电压估计、漏采计数 |
| `adcstat 14`、`adcstat 15`、`adcstat 16` | 独立静止窗口、最初 200 ms、正式标定窗口 |
| `adcstat 0`、`adcstat 1` 到 `adcstat 13` | 已完成的零矢量和分档测试，未采集或复位后无结果 |

窗口的四项按 U、V、W、IBUS 排列，均值和标准差以原始 16 位计数的百分之一输出。

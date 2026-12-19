# 快速上手

本仓库已经内置完整的 `sdk_env` 开发环境（`hpm_sdk`、RISC-V 工具链、CMake/Ninja、OpenOCD 与 `start_gui`），板级支持包（BSP）也已放进 `hpm_sdk/boards/hpm5e31mc/`。克隆本仓库后即可生成、编译、烧录和调试，不需要另外下载 SDK，也不需要再复制 BSP。

> 适用板卡：B-HM-5E00-24V / `hpm5e31mc`（MCU：HPM5E31IPB1，eLQFP100，片内 1 MB Flash）
>
> 硬件购买地址：[shop69319031.taobao.com](https://shop69319031.taobao.com)  
> 开源硬件地址：[oshwhub.com/mengydz](https://oshwhub.com/mengydz)
>
> FT2232 下载器实物：
>
> ![FT2232 下载器](doc/img/ft2232_module.jpg)
>
> 开发板实物：
>
> ![开发板实物](doc/img/board_photo.jpg)

---

## 一、准备开发环境

1. 安装 [Git](https://git-scm.com/)。
2. 克隆本仓库：

   ```bash
   git clone https://github.com/chen-mengyang/HPM5E31IPB_ETHERCAT_FOC.git
   ```

3. 安装 FT2232 驱动。双击 `tools/FTDI_InstallDriver.exe` 安装；如果设备管理器里 `USB Serial Converter A` 仍是 `FTDIBUS`，需要用 Zadig 把该通道替换为 `WinUSB` 或 `libusbK`，然后重新插拔 FT2232。

   ![FTDI 驱动安装](doc/img/ftdi_install.png)

   > OpenOCD 的 `ftdi` 适配器需要 libusb/WinUSB 类驱动，普通 FTDI VCP 驱动会导致 `LIBUSB_ERROR_NOT_FOUND`。默认 JTAG 使用 FT2232 的 Channel A；Channel B 可以保留为串口。

---

## 二、开发板上电

1. 上电：给 CN1 接 24 V 电源，注意 `DCBUS_IN/PGND_IN` 极性；检查 PWR_LED。启动配置已固定为 NOR flash 启动，不需要拨码。
2. 最小验证：用 `start_gui.exe` 生成并烧录 `hello_world`，串口助手打开 UART2（TX=PC08 / RX=PC09，H1 排针或 JTAG 座 H2 第 6/8 脚），配置 **115200-8-N-1**，应看到打印输出。
3. EtherCAT 验证：烧录 `ecat_io`，主站（TwinCAT 等）扫描从站进入 OP，按 KEY1/KEY2 观察 TxPDO 位变化，主站写 RxPDO 观察 SYS_LED 亮灭。
4. 电机验证：烧录 `bldc_foc` 前先确认电机相线、编码器与电源接线正确；上电即转，注意安全。外部 PWM 可接 CN5 第 5 脚测占空比。

---

## 三、新建工程、编译、烧录与调试

### 1. 用 start_gui.exe 生成工程

双击仓库根目录的 `start_gui.exe` 打开图形化工程生成器。

![start_gui](doc/img/start_gui.png)

1. `SDK Boards` 选择 **hpm5e31mc**。仓库已内置板级配置，列表中应能直接看到该板卡。
2. `SDK Samples` 选择要跑的例程。建议先用 `hello_world` 验证环境。
3. `HPM Build Type` 选择 `flash_xip`，`CMake Build Type` 按需选择 `debug` 或 `release`。
4. 点击 **Generate** 生成工程。
5. 生成完成后，点击 **Compile** 直接编译，或点击 **Open with IDE** 用 Segger Embedded Studio / IAR 打开工程后编译。

编译产物位于生成目录的 `output/` 或 `Output/Debug/Exe/` 下，主要文件为 `demo.elf` 和 `demo.bin`。

### 2. 烧录与调试

板卡默认下载器为 **FT2232HL**，生成的工程已经自动带上 OpenOCD 的三段配置：

```text
probe:  boards/openocd/probes/ft2232.cfg
soc:    boards/openocd/soc/hpm5e00.cfg
board:  boards/openocd/boards/hpm5e31mc.cfg
```

因此不需要再手工改 `.emProject`。

- **Segger Embedded Studio**：打开生成的工程后，直接点击 Download/Debug。
- **IAR / 其他 IDE**：使用工程自带的 OpenOCD/GDB Server 配置下载调试。
- **start_gui**：也可以用界面里的 GDB Server 快捷入口启动 OpenOCD，或使用 FLASH 镜像烧写按钮（不支持 RAM 镜像直接烧写）。
- **串口输出**：UART2，TX=PC08 / RX=PC09，115200-8-N-1。

> 如果换用其他调试器，编辑 `hpm_sdk/boards/hpm5e31mc/hpm5e31mc.yaml` 的 `openocd-probe:` 字段。可选值对应 `hpm_sdk/boards/openocd/probes/` 下的文件：`ft2232`（默认）、`ft232`、`cmsis_dap`、`jlink`。

---

## 四、已在本板验证过的例程

| 例程 | 路径 | 说明 |
| --- | --- | --- |
| hello_world | `hpm_sdk/samples/hello_world` | 环境验证，UART2 打印 |
| uart_tamagawa | `hpm_sdk/samples/drivers/uart/uart_tamagawa` | 多摩川协议读编码器，UART0 + RS485 口，2.5 Mbps |
| ecat_io | `hpm_sdk/samples/ethercat/ecat_io` | EtherCAT 从站 IO 测试，P0 进 P1 出，KEY1/KEY2 为 TxPDO 输入，SYS_LED 为 RxPDO 输出 |
| ecat_cia402 | `hpm_sdk/samples/ethercat/ecat_cia402` | EtherCAT 伺服（CiA402），配合 TwinCAT 调试 |
| bldc_foc | `hpm_sdk/samples/motor_ctrl/bldc_foc` | 电机 FOC 控制（上电即转，注意电机接线与安全） |

EtherCAT 调试建议：主站用 TwinCAT，先烧 `ecat_io`，扫描从站进入 OP 后按板上 KEY1/KEY2 观察 TxPDO 位变化，主站写 RxPDO 看 SYS_LED 亮灭。

---

## 五、常见问题

### 1. OpenOCD 报 `LIBUSB_ERROR_NOT_FOUND`

说明 FT2232 驱动不对。运行 `tools/FTDI_InstallDriver.exe`；如果 `USB Serial Converter A` 仍是 `FTDIBUS`，用 Zadig 替换为 `WinUSB` 或 `libusbK`，然后重新插拔 FT2232。

### 2. SES 提示 `Unable to connect to localhost:3333`

说明 OpenOCD GDB Server 没有启动。先看 SES Output 窗口左上角 `Show` 切到 `GDB Server` 的报错。常见处理：

- 确认 FT2232 驱动已按上一条处理；
- 重新打开 Segger Embedded Studio；
- 在任务管理器中结束残留的 `openocd.exe` 进程；
- 重新插拔 FT2232 后再试。

### 3. start_gui 里看不到 `hpm5e31mc`

确认仓库克隆完整，`hpm_sdk/boards/hpm5e31mc/hpm5e31mc.yaml` 存在且与文件夹同名。该板级包已随仓库提供，不需要手工复制。

### 4. openocd 连不上目标板

- 确认下载器为 FT2232HL，且 JTAG 接在 H2 座；
- 默认配置使用 FT2232 Channel A。如果接在 Channel B，需要在 `hpm_sdk/boards/openocd/probes/ft2232.cfg` 加 `ftdi_channel 1`；
- 检查 TCK/TMS/TDI/TDO/GND/3V3 接线。

### 5. 编译报 `fence.i` / CSR 指令错误

这是新版 GCC 13 下 SDK 的 `-march` 探测误判。使用本仓库内置工具链一般不会出现；如自行换工具链，可改用官方推荐 GCC 12，或在 CMake 配置中显式指定 `-DRV_ARCH=rv32imac_zicsr_zifencei -DRV_ABI=ilp32`。

### 6. 引脚与外设映射

全部定义集中在 `hpm_sdk/boards/hpm5e31mc/board.h`（含注释）。板卡引脚分配见本文末尾“设计细节”的硬件接口表。

### 7. ADC 通道口径

BSP 按原理图 v1.2 网表取值：`IBUS=PF23/IN15`、`NTC=PF22/IN14`。如拿到早期版本硬件，请核对原理图版本。

---

## 六、设计细节

### 6.1 产品定位

B-HM-5E00-24V 是基于先楫 HPM5E31（HPM5E31IPB1，eLQFP100）的 24 V 电机驱动方案开发板：EtherCAT 从站双口 + FOC/BLDC 驱动 + 三类编码器接口 + OLED 显示。交付完整设计方案（原理图 + 驱动源码 + 应用例程），软件基于官方 `hpm_sdk` 例程，仅做板级宏适配（pinmux + `board.h`）。

> 状态：定版·已验证（对应原理图 HPM5E_FOC_ETHERCAT v1.2，EDA Bridge 实时网表核验）｜文档更新：2026-12-19

- 产品线：方案开发板（B）
- 产品编码：B-HM-5E00-24V（B=方案开发板线，HM=HPM 系列，5E00=芯片型号，24V=供电电压规格码）
- 适用客户：需要快速出电机产品的公司研发团队，以及电机驱动方向的个人开发者

### 6.2 功能特性

| # | 功能 | 说明 |
| --- | --- | --- |
| 1 | EtherCAT 从站双口 | P0(IN)+P1(OUT)，内置 ESC0，PHY=JL1111-NCG21 ×2，flash 模拟 EEPROM，PHY 复位/Link 指示齐全 |
| 2 | BLDC/FOC 电机驱动 | PWM0 六路官方互补对（PD0~PD5），FD6288Q 预驱 + NCE7560K 三相桥，硬件死区+互锁 |
| 3 | 三相电流采样 | IA/IB/IC（PF27/PF24/PF19），RS624XQ 差分调理、VREF=1.65V 偏置，ADC0/1 双通可同步采样 |
| 4 | 母线电流采样 | IBUS=PF23，母线分流电阻（1mΩ）差分检测，软件过流保护 |
| 5 | 母线电压与温度 | VBUS=PF21（24V 标定分压）、NTC=PF22，软件过欠压/过温保护 |
| 6 | 编码器接口 ×3 | QEI1 霍尔/ABZ（CN5 口，PB29/30/31）、SPI1 绝对值编码器（CN47，PC10~13）、多摩川 485（UART0+PA02 硬件 DE，SN65HVD75D） |
| 7 | PWM 占空比测量 | CN5 第 5 脚输入 → PC16（1K 串阻+下拉+滤波），TRGM 路由 GPTMR 输入捕获，测外部 PWM 频率/占空比 |
| 8 | CAN 总线 | MCAN3（PC14/15）经收发器至 CN10 端子 |
| 9 | 应用串口 | UART2（PC08/PC09），默认 115200，兼调试打印；H1 排针 + JTAG 座双引出 |
| 10 | OLED 显示 | 0.42 寸 I2C OLED（I2C3，PD6/PD7），状态参数可视化 |
| 11 | USB device | DP/DN 纯 device，ROM 下载 + CDC 虚拟串口 |
| 12 | JTAG 调试烧录 | H2 12 针座（TDO/TDI/TCK/TMS/RSTN），flash 烧录主通道 |
| 13 | EtherCAT IO 测试 | 2 输入（KEY1=PF18、KEY2=PF26，按下为高）+ 1 输出（SYS_LED=PA22），LED1/LED2（PF16/PF20）扩展指示 |

已明确不做：相电压采样（VA/VB/VC/COM）、QEO 编码器仿真、PWM 硬件故障输入、USB 主机（ID/OC/PWR）、BOOT 拨码开关、外挂 EEPROM。

### 6.3 硬件接口

#### 供电要求

| 项目 | 规格 |
| --- | --- |
| 供电电压 | 24V DC（宽压 12~36V 设计） |
| 电流 | 按电机功率 TBD |
| 接插件 | CN1 电源端子（DCBUS_IN/PGND_IN，防反接保护） |

板上电源树：24V → 12V → 5V → 3.3V/1.2V；内核 1.2V 由 TPS563201 旁路模式外供。

#### 对外接口总览

| 接口 | 类型 | 端子/信号 | 电气规格 | 说明 |
| --- | --- | --- | --- | --- |
| 电源输入 | CN1 端子 | DCBUS_IN / PGND_IN | 24V | 防反接保护 |
| EtherCAT IN (P0) | RJ45 | PHY0 JL1111 ← ESC0 Port0 | 100BASE-TX | 从站输入口，PHY 地址 01 |
| EtherCAT OUT (P1) | RJ45 | PHY1 JL1111 ← ESC0 Port1 | 100BASE-TX | 级联输出口，PHY 地址 15 |
| 电机相线 | CN41 端子 | U/V/W（MA/MB/MC） | 按 24V 电机功率 TBD | FD6288Q + NCE7560K 三相桥，硬件死区 |
| 霍尔/ABZ 编码器 | CN5 8pin | 1=GND，2~4=MA/MB/MC（QEI1），5=PWM 测量输入，6=5V，7/8=GND | 5V 上拉、1K 串阻+1nF 滤波+钳位 | 霍尔/增量编码器 + PWM 占空比测量共用 |
| SPI 编码器 | CN47 8pin | VCC + SPI1 四线（PC10~13）+ GND×3 | 3.3V | 绝对值编码器 |
| 多摩川 485 | RS485 口 | UART0：TX=PA00、RX=PA01、DE=PA02 经 SN65HVD75D | 2.5Mbps 半双工 | 硬件 DE 自动方向；带自恢复保险丝+TVS |
| CAN | CN10 4pin | CAN_H / CAN_L / GND×2 | 经 TJA1051TK/3 | 经典 CAN |
| OLED 显示 | U11 4pin | VCC / GND / SCL(PD7) / SDA(PD6) | I2C3，3.3V | 0.42 寸白色 OLED |
| 应用串口 | H1 排针 + H2 座 | UART2：TX=PC08、RX=PC09 | 3.3V TTL | H1 第 9/7 脚，同时引到 H2（JTAG 座）第 6/8 脚 |
| USB | USB 座 | DP=68 / DN=67 | USB 2.0 HS device | ROM 下载 + 虚拟串口 |
| JTAG | H2 12pin | TDO/TDI/TCK/TMS/RSTN + UART2 复用 | 3.3V | 调试 + flash 烧录主通道；TRST（PA08）经 R18 10K 上拉，未引出 |
| ECAT IO 输入 | 板载按键 | KEY1=PF18、KEY2=PF26 | 3.3V，10K 下拉、按下为高 | ecat_io 例程 TxPDO 输入 |
| ECAT IO 输出/LED | 板载 | SYS_LED=PA22；LED1=PF16、LED2=PF20 | 3.3V | ecat_io RxPDO 输出兼状态指示 |
| 启动配置 | 板上电阻 | PA2/PA3 各 10K 下拉 | 复位采样 [PA03:PA02]=00 | 固定 NOR flash 启动；串口 ISP 经 485 口（UART0）或 USB0 |
| PWM 测量输入 | CN5 第 5 脚 | → R103 1K → PC16 | 3.3V 域，R105 1K 下拉 + C85 100nF | TRGM 路由 GPTMR 输入捕获；C85 截止约 3kHz，高频 PWM 建议改 1nF |

> 电流/电压/温度采样点（IA=PF27、IB=PF24、IC=PF19、IBUS=PF23、VBUS=PF21、NTC=PF22）均在板内，板上留有对应单针测试点（CN20 IA / CN21 IB / CN14 IBUS / CN40 VBUS / CN13 VREF / CN16 偏置中点等）。

#### 接线步骤

1. 接 24V 电源到 CN1（注意 DCBUS_IN/PGND_IN 极性，防反接）
2. 接电机三相线 U/V/W 到 CN41
3. 按编码器类型接对应座：霍尔/ABZ → CN5；SPI 绝对值 → CN47；多摩川 485 → RS485 口
4. OLED 接 U11 座
5. 调试/烧录：JTAG 接 H2 座（主通道），或 USB 连 PC
6. EtherCAT 级联：主站网线接 P0（IN），下一级从站接 P1（OUT）

#### 指示与保护

- 状态 LED：SYS_LED（PA22，EtherCAT IO 输出兼用）；LED1/LED2（PF16/PF20）扩展指示
- EtherCAT Link 灯：RJ45 内置灯由 PHY JL1111 LED1 脚驱动，MCU 经 PB27/PB28 读取链路状态
- 电源指示灯：PWR_LED（板载）
- 输入保护：防反接 MOS + TVS + 自恢复保险丝（485 口）
- 软件保护：IBUS（PF23）过流检测、VBUS（PF21）过欠压检测、NTC（PF22）过温保护

### 6.4 软件接口与协议

| 协议/接口 | 说明 |
| --- | --- |
| EtherCAT 从站 | 官方 SSC 移植（hpm_sdk samples/ethercat），flash 模拟 EEPROM，ecat_io / ecat_cia402 例程 |
| 电机控制 | hpm_sdk bldc/foc 例程，按板级差异改宏（pinmux + board.h）后直跑 |
| 应用串口 | UART2 默认 115200，协议命令表 TBD |
| 多摩川编码器 | 官方 uart_tamagawa 例程，UART0 + TRGM0 触发（TRIG0 组），2.5Mbps，PA02 硬件 DE |
| PWM 占空比测量 | GPTMR 输入捕获（input_capture 例程）+ TRGM 路由 PC16，测频率/占空比 |
| OLED | I2C3 主控（SDK i2c 例程），地址/驱动按所选屏 TBD |
| CAN | MCAN3 + TJA1051TK/3，应用协议 TBD |
| USB | ROM 下载 + CDC 虚拟串口（device 模式） |

通信协议与命令：TBD（UART 命令表、CAN 报文定义、EtherCAT 对象字典索引，定型后填）。

### 6.5 SDK 版本与来源

- 本仓库已内置完整的先楫官方 `sdk_env` 开发环境（`hpm_sdk` + RISC-V 工具链 `toolchains/` + 构建调试工具 `tools/` + 图形工程生成器 `start_gui.exe`），克隆后即可使用，无需另行下载 SDK。
- 内置的 `hpm_sdk` 版本：**v1.13.0**（官方发布于 2026-09-30，可核对 `hpm_sdk/VERSION` 与 `hpm_sdk/CHANGELOG.md`）。
- 官方仓库（HPMicro）：
  - hpm_sdk：https://github.com/hpmicro/hpm_sdk
  - sdk_env（整合包）：https://github.com/hpmicro/sdk_env
- 本板级包已置于 `hpm_sdk/boards/hpm5e31mc/`，仅做板级适配，未改动 SDK 源码。

### 6.6 相关文档

- 原理图与 EDA 网表：`doc/hardware/`
- 板卡 BSP 说明：`hpm_sdk/boards/hpm5e31mc/README_zh.rst`
- SDK 官方演示文档：`doc/`
- 本文件由原软件使用说明与仓库根 `readme.md` 合并整理。

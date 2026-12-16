hpm5e31mc (B-HM-5E00-24V)
==========================

概述
----

``hpm5e31mc`` 是 B-HM-5E00-24V 方案开发板的板级支持包（BSP），基于官方
``hpm5e00evk`` 改写。板卡定位为 24V 三相电机驱动 + EtherCAT 双口从站。

* MCU：HPM5E31IPB1，eLQFP100，片内 1MB flash
* EtherCAT：ESC0 双口（PHY = JL1111 ×2），EEPROM 由片内 flash 模拟
* 功率级：FD6288Q 栅极驱动 + NCE7560K 三相桥
* 反馈：QEI1 霍尔 / ABZ、SPI1 绝对值编码器、UART0 多摩川编码器（RS485）
* 板级版本：HPM5E_FOC_ETHERCAT v1.2

文件说明
--------

============================  ==================================================
文件                          说明
============================  ==================================================
``hpm5e31mc.yaml``            板卡描述（SoC、flash、feature），``start_gui`` 与 CMake
                              依此识别板卡，文件名必须与目录同名
``hpm5e31mc.cfg``             OpenOCD 板级配置（片内 xpi0 flash bank）
``board.h`` / ``board.c``     板级宏与初始化 API，函数签名与官方 EVK 保持一致
``pinmux.h`` / ``pinmux.c``   引脚复用初始化，覆盖全部官方函数符号
``clock.h`` / ``clock.c``     板级时钟初始化，新增 ``init_uart2_clock()``
``CMakeLists.txt``            板级源文件编译入口
============================  ==================================================

与官方 hpm5e00evk 的主要差异
----------------------------

====================  ==========================  ==========================
项目                  hpm5e00evk                  hpm5e31mc
====================  ==========================  ==========================
console / 应用串口     UART0 (PA00/PA01)           UART2 (PC08/PC09)
多摩川编码器           —                           UART0 (PA00/PA01/PA02)，2.5Mbps
CAN                    MCAN1                       MCAN3 (PC14/PC15)
OLED                   —                           I2C3 (PD06/PD07)
EtherCAT 端口数        3 口                        2 口（无 Port2）
PHY 复位               PB24                        PB26
Link0 / Link1 索引     2 / 5 (PC20 / PB25)         7 / 8 (PB27 / PB28)
EEPROM                 I2C 外挂                    flash 模拟，无外挂芯片
ENET PHY               有                          无（仅 ESC0 双口 PHY）
USB                    OTG                        纯 device
====================  ==========================  ==========================

引脚分配
--------

**通信接口**

=============  ==============  ==========================================
信号           引脚            说明
=============  ==============  ==========================================
UART0_TXD      PA00            SN65HVD75D → 多摩川编码器，2.5Mbps
UART0_RXD      PA01
UART0_DE       PA02            硬件自动方向控制（兼 BOOT0）
UART2_TXD      PC08            console / 上位机，115200
UART2_RXD      PC09
I2C3_SCL       PD07            0.42" OLED，板载 4.7K 上拉
I2C3_SDA       PD06
SPI1_SCLK      PC10            CN47 绝对值编码器
SPI1_CS        PC11
SPI1_MISO      PC12
SPI1_MOSI      PC13
MCAN3_RXD      PC14            TJA1051TK/3 → CN10
MCAN3_TXD      PC15
=============  ==============  ==========================================

**电机控制与采样**

=============  ==============  ==========================================
信号           引脚            ADC 通道
=============  ==============  ==========================================
PWM0_P_0~5     PD00 ~ PD05     —
QEI1_A         PB30            —
QEI1_B         PB31
QEI1_Z         PB29
IA             PF27            ADC0/1_IN00
IB             PF24            ADC0/1_IN10
IC             PF19            ADC0/1_IN13
IBUS           PF23            ADC0/1_IN15
VBUS           PF21            ADC0/1_IN02
NTC            PF22            ADC0/1_IN14
=============  ==============  ==========================================

**EtherCAT**

=============  ==============  ==========================================
信号           引脚            说明
=============  ==============  ==========================================
ESC0 P0 (IN)   PA16 ~ PA29     TXCK/TXEN/TXD0-3/RXCK/RXDV/RXER/RXD0-3
ESC0 P1 (OUT)  PF02 ~ PF14     同上
ESC0_REFCK     PA09
ESC0_MDIO      PA30
ESC0_MDC       PA31
PHY 复位       PB26            GPIO 输出，高有效
Link0          PB27            ESC0_CTR_7
Link1          PB28            ESC0_CTR_8
=============  ==============  ==========================================

**按键与指示灯**

=============  ==============  ==========================================
信号           引脚            说明
=============  ==============  ==========================================
KEY1 / ECAT_IN1   PF18         10K 下拉，按下为高
KEY2 / ECAT_IN2   PF26
SYS_LED / OUT1    PA22         灌电流点亮，低有效
LED1 / OUT2       PF16
LED2              PF20
PWM 测量输入      PC16         CN5-5 → R103 1K，仅作 GPIO 输入
=============  ==============  ==========================================

构建方法
--------

**方式一：start_gui**

``boards/hpm5e31mc`` 目录内含同名的 ``hpm5e31mc.yaml`` 与 ``hpm5e31mc.cfg``，
``start_gui`` 会直接把它识别为板级文件夹，选中后即可生成工程。

**方式二：命令行**

.. code-block:: bash

    set HPM_SDK_BASE=<sdk 路径>
    set GNURISCV_TOOLCHAIN_PATH=<工具链路径>

    cmake -GNinja -DBOARD=hpm5e31mc -DCMAKE_BUILD_TYPE=debug ^
          -B build -S samples/hello_world
    cmake --build build

使用 ``rv32imac_zicsr_zifencei_multilib_b_ext-win`` 工具链（GCC 13）时，
如果出现 ``unrecognized opcode csrw ... extension 'zicsr' required``，
是 SDK 的 ``-march`` 探测误判，显式指定 ISA 即可：

.. code-block:: bash

    cmake -GNinja -DBOARD=hpm5e31mc -DRV_ARCH=rv32imac_zicsr_zifencei ^
          -DRV_ABI=ilp32 -B build -S samples/hello_world

样例对应关系
------------

====================================  =====================================
样例                                  板级依赖
====================================  =====================================
``samples/hello_world``               console = UART2
``samples/drivers/uart/uart_tamagawa`` UART0 + PA02 硬件 DE，2.5Mbps
``samples/ethercat/ecat_io``          ESC0 双口 + flash 模拟 EEPROM
``samples/ethercat/ecat_cia402``      ESC0 + board_motor_control（PWM0/ADC/QEI1）
``samples/motor_ctrl/bldc_foc``       PWM0 + ADC + QEI1（软件 FOC 路径）
====================================  =====================================

已知限制与待确认项
------------------

1. **ADC 通道映射存在资料冲突（重要）**

   原理图与网表（v1.2）标注 ``PF23 = IBUS = IN15``、``PF22 = NTC = IN14``；
   而金山云文档《设计文档》与 GitHub README 写的是 ``IBUS = PF22 / IN14``、
   ``NTC = PF23 / IN15``（两者互换）。本 BSP 以更新的原理图 / 网表为准：

   .. code-block:: c

       #define BOARD_BLDC_ADC_CH_IBUS (15U)   /* PF23 */
       #define BOARD_BLDC_ADC_CH_NTC  (14U)   /* PF22 */

   上电前请用万用表确认这两只脚的实际网络，若与文档一致需对调这两个宏。

2. **PC16 无法用于输入捕获**

   金山文档写 ``CN5-5 → R103 → PC16 → TRGM → GPTMR``，但 ``hpm_iomux.h`` 中
   PC16 没有 ``TRGM_P_16`` 复用功能，``hpm_trgmmux_src.h`` 的 TRGM0 输入源仅
   支持 ``P00 ~ P15``。因此 ``pinmux.c`` 只把 PC16 配置为 GPIO 输入，
   ``hpm5e31mc.yaml`` 也未声明 ``board_gpt_pin`` feature。该功能需改板或改用
   软件定时采样。

3. **无 EtherCAT Port2**

   ``BOARD_ECAT_SUPPORT_PORT2 = 0``，ESC0 仅启用 P0(IN) / P1(OUT)。

4. **USB 为纯 device**

   ``init_usb0_pins()`` 刻意保持为空。官方 EVK 会把 PF19 / PF22 / PF23 配成
   ``USB0_PWR / ID / OC``，而本板这三只脚是 IC / NTC / IBUS 模拟输入，绝不能
   复用为 USB 功能。

5. **未装配外设使用空实现**

   I2C0/I2C2、UART4、PPI、SDM、PLB、EUI1、QEI0、QEO1、MCAN1、ENET0 PHY 等
   在本板未引出，``pinmux.c`` 中对应 ``init_*_pins()`` 为链接兼容的空实现。

6. **HPM5E31 无 VSC / CLC**

   ``samples/motor_ctrl/bldc_foc`` 与 ``ecat_cia402`` 的硬件 FOC 加速路径依赖
   ``BOARD_VSC`` / ``BOARD_CLC``，本芯片不具备，只能走软件 FOC。

7. **未提供 ``tool_config.hpmpc``**

   该文件是 HPM Pinmux Tool 的私有工程文件（含工具账号字段），不影响
   ``start_gui`` 识别板卡与生成工程；如需图形化改引脚，可用本目录的
   ``pinmux.c`` 反向导入或重新建工程。

8. **bldc_foc 等启用 FPU 的样例需要显式 ISA 后缀**

   ``samples/motor_ctrl/bldc_foc/CMakeLists.txt`` 会强制设置
   ``RV_ARCH = rv32imafc``，覆盖命令行的 ``-DRV_ARCH``，在 GCC 13 工具链下
   会报 ``unrecognized opcode fence.i, extension 'zifencei' required``。
   这是 SDK 样例侧的设置，与板卡 BSP 无关（本目录的 ``clock.c`` /
   ``pinmux.c`` / ``board.c`` 均已正常编译）。把该行临时改为
   ``rv32imafc_zicsr_zifencei`` 后已验证可完整构建出 ``demo.elf``。

资料来源
--------

* 网表：``HPM5E_FOC_ETHERCAT.tel``（嘉立创 EDA 导出）
* 原理图：``SCH_Schematic1v1_1-P1`` / ``2-P2``（HPM5E_FOC_ETHERCAT v1.2）
* GitHub：``chen-mengyang/B-HM-5E00-24V``（readme.md，定版·已验证）
* 金山云文档：《B-HM-5E00-24V · 设计文档》、《B-HM-5E00-24V · 软硬件接口说明》
* SDK 参考：``boards/hpm5e00evk``、``soc/HPM5E00/HPM5E31/hpm_iomux.h``

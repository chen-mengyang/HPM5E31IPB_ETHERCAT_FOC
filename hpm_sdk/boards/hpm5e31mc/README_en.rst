hpm5e31mc (B-HM-5E00-24V)
==========================

Overview
--------

``hpm5e31mc`` is the board support package for the B-HM-5E00-24V development
board, derived from the official ``hpm5e00evk`` BSP. The board targets a 24V
three-phase motor drive with a dual-port EtherCAT slave.

* MCU: HPM5E31IPB1, eLQFP100, 1MB on-chip flash
* EtherCAT: ESC0 dual port (2x JL1111 PHY), EEPROM emulated in on-chip flash
* Power stage: FD6288Q gate driver + NCE7560K three-phase bridge
* Feedback: QEI1 hall/ABZ, SPI1 absolute encoder, UART0 Tamagawa encoder (RS485)
* Schematic revision: HPM5E_FOC_ETHERCAT v1.2

Files
-----

============================  ==================================================
File                          Description
============================  ==================================================
``hpm5e31mc.yaml``            Board description used by ``start_gui`` and CMake;
                              the file name must match the directory name
``hpm5e31mc.cfg``             OpenOCD board config (on-chip xpi0 flash banks)
``board.h`` / ``board.c``     Board macros and init API, same signatures as EVK
``pinmux.h`` / ``pinmux.c``   Pin muxing, keeps every official function symbol
``clock.h`` / ``clock.c``     Board clock init, adds ``init_uart2_clock()``
``CMakeLists.txt``            Build entry for the board sources
============================  ==================================================

Differences from hpm5e00evk
---------------------------

====================  ==========================  ==========================
Item                  hpm5e00evk                  hpm5e31mc
====================  ==========================  ==========================
Console / app UART    UART0 (PA00/PA01)           UART2 (PC08/PC09)
Tamagawa encoder      —                           UART0 (PA00/PA01/PA02), 2.5 Mbps
CAN                   MCAN1                       MCAN3 (PC14/PC15)
OLED                  —                           I2C3 (PD06/PD07)
EtherCAT ports        3                           2 (no Port2)
PHY reset             PB24                        PB26
Link0 / Link1 index   2 / 5 (PC20 / PB25)         7 / 8 (PB27 / PB28)
EEPROM                external I2C                emulated in flash
ENET PHY              present                     none (ESC0 dual PHY only)
USB                   OTG                         device only
====================  ==========================  ==========================

Pin assignment
--------------

**Communication**

=============  ==============  ==========================================
Signal         Pin             Note
=============  ==============  ==========================================
UART0_TXD      PA00            SN65HVD75D to Tamagawa encoder, 2.5 Mbps
UART0_RXD      PA01
UART0_DE       PA02            hardware DE (shared with BOOT0)
UART2_TXD      PC08            console, 115200
UART2_RXD      PC09
I2C3_SCL       PD07            0.42" OLED, 4.7K on-board pull-up
I2C3_SDA       PD06
SPI1_SCLK      PC10            CN47 absolute encoder
SPI1_CS        PC11
SPI1_MISO      PC12
SPI1_MOSI      PC13
MCAN3_RXD      PC14            TJA1051TK/3 to CN10
MCAN3_TXD      PC15
=============  ==============  ==========================================

**Motor control and sensing**

=============  ==============  ==========================================
Signal         Pin             ADC channel
=============  ==============  ==========================================
PWM0_P_0..5    PD00 ~ PD05     —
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
Signal         Pin             Note
=============  ==============  ==========================================
ESC0 P0 (IN)   PA16 ~ PA29     TXCK/TXEN/TXD0-3/RXCK/RXDV/RXER/RXD0-3
ESC0 P1 (OUT)  PF02 ~ PF14     same set
ESC0_REFCK     PA09
ESC0_MDIO      PA30
ESC0_MDC       PA31
PHY reset      PB26            GPIO output, active high
Link0          PB27            ESC0_CTR_7
Link1          PB28            ESC0_CTR_8
=============  ==============  ==========================================

**Buttons and LEDs**

=============  ==============  ==========================================
Signal         Pin             Note
=============  ==============  ==========================================
KEY1 / ECAT_IN1   PF18         10K pull-down, active high
KEY2 / ECAT_IN2   PF26
SYS_LED / OUT1    PA22         sink drive, active low
LED1 / OUT2       PF16
LED2              PF20
PWM measure in    PC16         CN5-5 via R103 1K, GPIO input only
=============  ==============  ==========================================

Building
--------

**Option 1: start_gui**

The ``boards/hpm5e31mc`` directory contains ``hpm5e31mc.yaml`` and
``hpm5e31mc.cfg`` with matching names, so ``start_gui`` recognizes it as a
board folder and can generate a project directly.

**Option 2: command line**

.. code-block:: bash

    set HPM_SDK_BASE=<sdk path>
    set GNURISCV_TOOLCHAIN_PATH=<toolchain path>

    cmake -GNinja -DBOARD=hpm5e31mc -DCMAKE_BUILD_TYPE=debug ^
          -B build -S samples/hello_world
    cmake --build build

With ``rv32imac_zicsr_zifencei_multilib_b_ext-win`` (GCC 13), if the build
fails with ``unrecognized opcode csrw ... extension 'zicsr' required``, the
``-march`` probe inside the SDK guessed wrong. Specify the ISA explicitly:

.. code-block:: bash

    cmake -GNinja -DBOARD=hpm5e31mc -DRV_ARCH=rv32imac_zicsr_zifencei ^
          -DRV_ABI=ilp32 -B build -S samples/hello_world

Sample mapping
--------------

====================================  =====================================
Sample                                Board dependency
====================================  =====================================
``samples/hello_world``               console = UART2
``samples/drivers/uart/uart_tamagawa`` UART0 + PA02 hardware DE, 2.5 Mbps
``samples/ethercat/ecat_io``          ESC0 dual port + flash-emulated EEPROM
``samples/ethercat/ecat_cia402``      ESC0 + board_motor_control (PWM0/ADC/QEI1)
``samples/motor_ctrl/bldc_foc``       PWM0 + ADC + QEI1 (software FOC path)
====================================  =====================================

Known limitations and open items
--------------------------------

1. **Conflicting ADC channel mapping (important)**

   The schematic and netlist (v1.2) label ``PF23 = IBUS = IN15`` and
   ``PF22 = NTC = IN14``. The Kingsoft design document and the GitHub README
   state the opposite (``IBUS = PF22 / IN14``, ``NTC = PF23 / IN15``).
   This BSP follows the newer schematic/netlist:

   .. code-block:: c

       #define BOARD_BLDC_ADC_CH_IBUS (15U)   /* PF23 */
       #define BOARD_BLDC_ADC_CH_NTC  (14U)   /* PF22 */

   Verify both nets with a multimeter before power-up; swap the two macros if
   the hardware matches the document instead.

2. **PC16 cannot be used for input capture**

   The design document routes ``CN5-5 -> R103 -> PC16 -> TRGM -> GPTMR``, but
   ``hpm_iomux.h`` gives PC16 no ``TRGM_P_16`` function (TRGM0 input sources are
   ``P00 ~ P15`` only). ``pinmux.c`` therefore configures PC16 as a plain GPIO
   input and ``hpm5e31mc.yaml`` does not declare the ``board_gpt_pin`` feature.
   This needs a board change or a software-timed sampling approach.

3. **No EtherCAT Port2** — ``BOARD_ECAT_SUPPORT_PORT2 = 0``; only P0(IN) and
   P1(OUT) are enabled.

4. **USB is device-only** — ``init_usb0_pins()`` is intentionally empty. The
   official EVK maps PF19/PF22/PF23 to ``USB0_PWR/ID/OC``; on this board those
   pins are analog inputs for IC/NTC/IBUS.

5. **Unfitted peripherals use no-op stubs** — I2C0/I2C2, UART4, PPI, SDM, PLB,
   EUI1, QEI0, QEO1, MCAN1 and the ENET0 PHY are not routed on this board.

6. **No VSC / CLC on HPM5E31** — the hardware-FOC paths of ``bldc_foc`` and
   ``ecat_cia402`` rely on ``BOARD_VSC`` / ``BOARD_CLC``, which this SoC does
   not provide; only the software FOC path applies.

7. **``tool_config.hpmpc`` is not provided** — it is a private HPM Pinmux Tool
   project file. It is not needed by ``start_gui`` to recognize the board or to
   generate a project.

8. **FPU samples such as bldc_foc need an explicit ISA suffix**

   ``samples/motor_ctrl/bldc_foc/CMakeLists.txt`` forces
   ``RV_ARCH = rv32imafc`` and overrides the command line ``-DRV_ARCH``, which
   produces ``unrecognized opcode fence.i, extension 'zifencei' required`` on
   GCC 13. This is a sample-side setting, not a BSP issue (``clock.c``,
   ``pinmux.c`` and ``board.c`` from this directory all compile fine). Changing
   that line to ``rv32imafc_zicsr_zifencei`` was verified to build ``demo.elf``
   successfully.

Sources
-------

* Netlist: ``HPM5E_FOC_ETHERCAT.tel`` (EasyEDA export)
* Schematic: ``SCH_Schematic1v1_1-P1`` / ``2-P2`` (HPM5E_FOC_ETHERCAT v1.2)
* GitHub: ``chen-mengyang/B-HM-5E00-24V``
* Kingsoft docs: "B-HM-5E00-24V design document", "hardware/software interface"
* SDK reference: ``boards/hpm5e00evk``, ``soc/HPM5E00/HPM5E31/hpm_iomux.h``

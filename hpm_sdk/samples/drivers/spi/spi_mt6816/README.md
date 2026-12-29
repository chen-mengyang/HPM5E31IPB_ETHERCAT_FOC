# MT6816 单圈角度读取

在 hpm5e31mc 上使用 Flash XIP Release。打开 `hpm5e31mc_flash_xip_release/segger_embedded_studio/spi_mt6816.emProject` 编译下载。用 OpenOCD 时选择 `output/demo.elf`，由 ELF 提供各段的烧录地址。

## 串口输出

FT2232 的通道 A 用于 JTAG，通道 B 在本机为 COM6。串口参数为 115200、8N1、无流控。程序只发送数据，无回显。

PC09（H2.8）接 FT2232 RX，双方共地。GPTMR0 通道 2 按位触发 HDMA 通道 0，通过 GPIO 输出串口波形。PC08（H2.6）保持输入，程序不启用板载 UART2 控制台。

## 读取和输出

CN47 使用 SPI1（PC10 SCLK、PC11 CS0、PC12 MISO、PC13 MOSI），Mode 3，MSB 优先，2 MHz。每 100 ms 分两帧读取 0x83 和 0x84，各 16 个时钟。硬件控制片选，SPI 完成中断通知主循环取数。

COM6 的实测输出示例

    raw=0x7DA5 count=8041 angle=176.68 deg No_Mag=0 parity=1

- `raw` 为两字节拼接值，`count` 为高 14 位，`angle` 按 count × 360 / 16384 换算，保留两位小数。
- `No_Mag` 为 1 时检查磁铁，`parity` 显示原始最低位。程序未做奇偶校验或零位补偿。
- `MT6816 SPI transfer error` 表示控制器传输异常。断线也可能读到持续全零或全一，需结合转动时的角度变化判断。

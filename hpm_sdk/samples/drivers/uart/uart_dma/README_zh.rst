.. _use_dma_to_receive_and_send_uart_data:

UART使用DMA进行数据接收和发送
====================================

概述
------

该示例工程中，展示UART采用DMA的方式接收和发送数据的操作。

端口设置
------------

- 串口波特率设置为 ``115200bps`` ，``1个停止位`` ，``无奇偶校验位``

配置说明
------------

- 使能FIFO模式，设置FIFO阈值。使能DMA。通过 `uart_config_t` 结构体中的 `dma_enable` 和 `fifo_enable` 参数配置。

  - 当FIFO接收到数据大于FIFO阈值时，会触发一次DMA请求。
  - 当FIFO发送数据小于FIFO阈值时，会触发一次DMA请求。

  - 对于FIFO阈值，有两个bit宽度方式的FIFO阈值。通过 `uart_config_t` 结构体中的 `tx_fifo_level` 和 `rx_fifo_level` 参数配置。可查看  `hpm_uart_drv.h` 中的 `uart_fifo_trg_lvl_t` 的定义。

    - 2bit位宽的FIFO阈值，范围为0-3，表示的FIFO阈值是：

      - 发送FIFO阈值

        .. list-table::
                :header-rows: 1

                * - 枚举定义
                  - 16字节的FIFO深度
                  - 32字节的FIFO深度
                * - uart_tx_fifo_trg_not_full
                  - 不为满
                  - 不为满
                * - uart_tx_fifo_trg_lt_three_quarters
                  - 小于12字节
                  - 小于24字节
                * - uart_tx_fifo_trg_lt_half
                  - 小于8字节
                  - 小于16字节
                * - uart_tx_fifo_trg_lt_one_quarter
                  - 小于4字节
                  - 小于8字节

      - 接收FIFO阈值

        .. list-table::
                :header-rows: 1

                * - 枚举定义
                  - 16字节的FIFO深度
                  - 32字节的FIFO深度
                * - uart_rx_fifo_trg_not_empty
                  - 不为空
                  - 不为空
                * - uart_rx_fifo_trg_gt_one_quarter
                  - 大于3字节
                  - 大于7字节
                * - uart_rx_fifo_trg_gt_half
                  - 大于7字节
                  - 大于15字节
                * - uart_rx_fifo_trg_gt_three_quarters
                  - 大于13字节
                  - 大于27字节

      - 举例:

        - tx_fifo_level = uart_tx_fifo_trg_lt_half， 在16字节FIFO深度的SOC下，发送FIFO深度小于8字节时，会触发一次DMA请求。
        - rx_fifo_level = uart_rx_fifo_trg_gt_one_quarter， 在16字节FIFO深度的SOC下，接收FIFO深度大于3字节时，会触发一次DMA请求。

    - 4bit位宽的FIFO阈值，范围为0-31，表示的FIFO阈值是：1到32字节的FIFO阈值。该部分定义只能支持的SOC是有在 `hpm_soc_ip_feature.h` 定义 `HPM_IP_FEATURE_UART_FINE_FIFO_THRLD` 宏定义。

      - 举例:

        - tx_fifo_level = 15， 在32字节FIFO深度的SOC下，发送FIFO深度小于等于15字节时，会触发一次DMA请求。
        - rx_fifo_level = 27， 在32字节FIFO深度的SOC下，接收FIFO深度大于等于27字节时，会触发一次DMA请求。

- **注意**：

  - 当RX FIFO发生timeout时，即使FIFO的数据不足FIFO阈值，也会触发一次DMA请求。
  - 如果需要RX FIFO发生timeout时，FIFO的数据不足FIFO阈值，不触发DMA请求，可通过 `uart_disable_rx_timeout_trig_dma` API 关闭RX FIFO timeout时触发DMA请求。该功能只能支持的SOC是有在 `hpm_soc_ip_feature.h` 定义 `HPM_IP_FEATURE_UART_DISABLE_DMA_TIMEOUT` 宏定义。uart驱动默认是关闭RX FIFO timeout时触发DMA请求的。



环形缓冲说明
------------

- 本例程要求 DMAv2（使用无限循环模式实现连续环形接收）。
- RX 使用 256 字节 DMA 循环缓冲（`RX_DMA_BUF_SIZE`），不产生 DMA 中断，主循环通过 `dma_get_remaining_transfer_size` 计算写入位置并搬入 1024 字节软件 RX 环形缓冲。
- TX 使用 1024 字节软件 TX 环形缓冲，由 DMA 按连续段分批发送，发送完成中断推进读指针并启动下一批。
- 缓冲满时覆盖最旧数据并累计丢弃计数，不阻塞；支持任意长度即时回显，不再需要凑满固定字节数。

运行现象
------------

当工程正确运行后，通过串口输入任意长度字符串，如 'Hi!' 或 '1234567887654321'，串口终端会立即回显相同内容：：

.. code-block:: console

   UART DMA ring buffer example
   RX/TX ring: 1024 bytes, DMA circular RX: 256 bytes, echo any length
   Hi!
   1234567887654321


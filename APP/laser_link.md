# 五路激光使用说明

- Laser0 / LIDAR_0：USART10 (PE2 RX) 直连激光，保留 STP23L 原始协议逐字节接收。
- Laser1..4 / LIDAR_1..4：USART1 (PA10 RX) 接收 F103 四路转发；F103 PB6 TX 接 PA10，两板共地。
- USART1：230400、8N1，DMA1 Stream3 循环，接收和 DMA 中断抢占优先级均为 1。
- 接收包：7B D1H D1L D2H D2L D3H D3L D4H D4L XOR 7D；XOR 覆盖前 9 字节，距离单位 mm。
- app_laser.c 统一负责两种协议；main.c 仅转发回调、调用 lidar_process() 和显示。
- lidar_get_distance(0..4) 返回最近距离，不增加滤波；lidar_is_online() 判断对应接收链路最近 500ms 是否有合法包。
- 屏幕五路每 100ms 刷新，未接收或链路超时显示 -----。返回距离仍保留最近值；控制程序需要自行检查在线状态。
- F103 四路共享链路在线状态：F103 持续上传旧值时，H7 无法判定单个传感器断线；当前转发协议没有单路有效/超时字段。
- 调试变量：lidar_forward_frames 合法转发包数，lidar_forward_bad_frames 错帧窗口数（不是精确丢包数），lidar_uart_errors 串口错误数。

## DMA 内存

Keil 使用 MDK-ARM/laser_dma.sct，把私有 forward_dma[256] 放在 AXI SRAM 0x24000000，避开 DMA1 无法访问的 DTCM。
当前 D-Cache 关闭；若以后开启，需把 DMA 区设为不可缓存或补充缓存一致性处理。
CubeMX 重新生成后检查 Keil 仍使用此 scatter 文件，不要恢复为自动内存布局。
DMA HT/TC/IDLE 回调均保留，以支持分包、粘包、回绕；错帧按字节滑动重新同步。
必须及时响应中断，若被阻塞超过整圈缓冲区的时间仍可能覆盖未处理数据。

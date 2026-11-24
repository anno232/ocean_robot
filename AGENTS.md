# 海洋机器人主控板工程

## 概况

- STM32H723ZGT6,Keil MDK 工程(见 [MDK-ARM/CtrBoard.uvprojx](MDK-ARM/CtrBoard.uvprojx)),**编译器 AC6**,全工程 **UTF-8** 编码
- CubeMX 工程文件:[CtrBoard.ioc](CtrBoard.ioc),改外设配置后重新生成
- 外设:CAN×3(达妙 17 电机 hfdcan1/3、DJI 电机 hfdcan2)、USART10 激光雷达、UART5 DBUS 遥控、USART1 调试口、SPI1 LCD(ST7789 240×280)、ADC1 按键、TIM3 1kHz 控制周期

## 构建与调试

- Keil 打开 uvprojx,F7 编译
- 单文件快速编译验证:
  `/d/keil5/ARM/ARMCLANG/bin/armclang.exe --target=arm-arm-none-eabi -mcpu=cortex-m7 -DSTM32H723xx -c <file.c> -o /tmp/x.o -I Core/Inc -I Drivers/STM32H7xx_HAL_Driver/Inc -I Drivers/STM32H7xx_HAL_Driver/Inc/Legacy -I Drivers/CMSIS/Include -I Drivers/CMSIS/Device/ST/STM32H7xx/Include`
- 导出内存做离线分析(Keil Command 窗口):`SAVE D:\x.hex 0x240001E8, 0x240002E7`(地址从 .map 文件查)
- IDE 的 keil-assistant 诊断经常是旧快照,报错对不上文件时先重新编译再看

## 目录结构

| 目录 | 内容 | 规则 |
|---|---|---|
| Core/ | CubeMX 生成 | 生成区代码**不改**,手写只放 USER CODE 区;改配置去 .ioc |
| Drivers/ | ST HAL | 不动 |
| User/ | 业务模块:dm_motor_ctrl/drv(达妙电机)、bsp_fdcan、bsp_dji、uart_bsp(DBUS)、controller、lcd 及字库、pic | 每个模块一对 .c/.h,私有成员 static |
| APP/ | 应用层(app_laser:雷达句柄/缓冲/回调封装) | 绑定硬件资源的胶水代码 |
| MATLAB/ | Simulink 生成的 PID 代码(PID_MODEL_SYSTEM) | 勿手改 |
| tools/ | gbk2utf8_font.pl 字库转换脚本 | — |
| 踩坑记录.md | 编码/ADC/SPI/UART 排查手册 | 遇到现象先翻它 |

## 关键约定(踩过的坑)

1. **编码**:全 UTF-8 + AC6,中文直接写。若编译报 `missing closing quote`/乱码 = 编译器被 CubeMX 重置回 AC5(改回 V6)或文件被错误编码保存;Keil 编辑器显示注释乱码是外观问题。
2. **字库**:lcdfont.h 索引必须用**无大括号**的十六进制平铺(`0xE8,0xBE,0xBE,0x00,` 后接位图);带 `{}` 会终结初始化组导致位图错位。新增字模跑 `tools/gbk2utf8_font.pl`。
3. **模块规范**:变量/内部函数全放 .c 加 static;.h 只放对外原型;include 谁用谁放(模块 .h 以 main.h 打底)。
4. **激光雷达 STP-23L**:驱动目前是 v2(按 v0.1 手册实现)。**设备 2025 固件帧格式与手册不符** —— 实测帧: `AA AA AA 00 | 02 | 00 00 | B8 00 | 176B 数据(11点×16B) | CS`,周期 186 字节,校验算法未知。雷达**必须接电池供电**(仅 Type-C 时没数据);USART10 RX(PE2)应配上拉防悬空噪声;10Hz 查询在 TIM3 回调里。
5. **ADC**:连续转换模式 + DMA,采样时间 16.5+ cycles;读数恒 0 查 VREF+/是否单次转换;抖动属 16 位正常噪声,软件滤波。
6. **电机使能**:CAN1 管 Motor1~8、CAN3 管 Motor9~17(枚举 0~16),使能发两次保险。

## agents听好了 有啥问题别先改代码 先告诉我 我同意了你再改

## 激光测距STP23L_SendGetDistance() 这个函数是没用的 不要管他
 
## 注重文件安排 文件结构的梳理 

## 很多代码保护 过于臃肿了 

## 我写的不对的地方及时指出

## 代码展示与写入风格
- 给我讲解代码时可以分行排版，方便阅读；实际写入源码时，简单表达式优先写成一行。
- 代码写点注释啊 看不懂


#ifndef __STP23L_H
#define __STP23L_H

#include "main.h"
#include <stdint.h>

/* ================================================================
   STP-23L 激光雷达传感器 — 可移植驱动 v2 (多传感器句柄版)
   适用芯片: STM32H723ZGT6 / 其他 STM32 + HAL 库
   依赖:     CubeMX 生成 HAL 工程, 每个雷达配一个 UART
   用法:     每个雷达创建一个 STP23L_Handle, 调用 STP23L_Init(&h)
             在 UART RX 回调中调用 STP23L_FeedByte(&h, byte)
   ================================================================ */

/* ========== 协议常量 ========== */
#define STP23L_HEADER          0xAA
#define STP23L_DEVICE_ADDR     0x00
#define STP23L_CHUNK_OFFSET    0x00

/* 命令码 */
#define STP23L_CMD_GET_DISTANCE   0x02
#define STP23L_CMD_RESET_SYSTEM   0x0D
#define STP23L_CMD_STOP           0x0F
#define STP23L_CMD_ACK            0x10
#define STP23L_CMD_VERSION        0x14

/* 数据帧规格 */
#define STP23L_POINT_SIZE  15
#define STP23L_POINT_COUNT 12

/* 单板最多支持的雷达数 */
#define STP23L_MAX_LASER   9


/* ========== 数据结构 ========== */

typedef struct __attribute__((packed)) {
    int16_t  distance;
    uint16_t noise;
    uint32_t peak;
    uint8_t  confidence;
    uint32_t intg;
    int16_t  reftof;
} STP23L_Point;

typedef struct {
    STP23L_Point points[STP23L_POINT_COUNT];
    uint32_t     timestamp;
} STP23L_Frame;

typedef struct {
    uint8_t ack_cmd_id;
    uint8_t result;
} STP23L_Ack;

typedef struct {
    uint32_t version;
    uint32_t hardware_version;
    uint32_t manufacture_date;
    uint32_t manufacture_time;
    uint32_t id1, id2, id3;
    uint8_t  sn[8];
    uint16_t pitch_angle[4];
    uint16_t blind_area[2];
    uint32_t frequence;
} STP23L_Info;

/* ========== 回调类型 ========== */
typedef void (*STP23L_FrameCallback)(const STP23L_Frame *frame);

/* ========== 传感器句柄 (每雷达一个) ========== */
typedef struct {
    /* ---- 对外可读 (volatile, 中断写入) ---- */
    volatile uint16_t distance_mm;
    volatile uint8_t  confidence;
    volatile uint32_t frame_count;

    /* ---- 协议状态机 ---- */
    uint8_t  state;
    uint8_t  crc;
    uint8_t  cnt;
    uint8_t  pack_flag;
    uint16_t data_len;
    uint32_t timestamp;

    /* ---- 数据缓冲 ---- */
    STP23L_Point pack_data[STP23L_POINT_COUNT];
    STP23L_Frame current_frame;

    /* ---- 回调 ---- */
    STP23L_FrameCallback callback;
} STP23L_Handle;

/* ========== API ========== */

void STP23L_Init (STP23L_Handle *h, STP23L_FrameCallback callback);
void STP23L_FeedByte(STP23L_Handle *h, uint8_t byte);

/* 发送命令 (传入 UART 句柄, 与传感器通信的同一个) */
void STP23L_SendGetDistance(UART_HandleTypeDef *huart);
void STP23L_SendStop       (UART_HandleTypeDef *huart);
void STP23L_SendReset      (UART_HandleTypeDef *huart);
void STP23L_SendGetVersion (UART_HandleTypeDef *huart);

#endif /* __STP23L_H */

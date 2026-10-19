#include "stp23l.h"
#include <string.h>

/* ================================================================
   STP-23L 激光雷达传感器 — 协议驱动 v2 (多传感器句柄版)
   每个雷达一个 STP23L_Handle, 状态完全隔离, 可运行 1~4 个实例
   ================================================================ */

/* ---- 数据处理 — 距离直接取第 0 点，整帧统计置信度 ---- */
static void STP23L_ProcessData(STP23L_Handle *h)
{
    uint8_t i;
    uint16_t count = 0;
    STP23L_Point sum;
    memset(&sum, 0, sizeof(sum));

    memcpy(h->current_frame.points, h->pack_data, sizeof(h->pack_data));
    h->current_frame.timestamp = h->timestamp;

    for (i = 0; i < STP23L_POINT_COUNT; i++) {
        int16_t d = h->pack_data[i].distance;
        if (d > 0 && d < 15000) {  /* 有效量程: 0~15m, 滤掉跳变异常值 */
            count++;
            sum.noise      += h->pack_data[i].noise;
            sum.peak       += h->pack_data[i].peak;
            sum.confidence += h->pack_data[i].confidence;
            sum.intg       += h->pack_data[i].intg;
            sum.reftof     += h->pack_data[i].reftof;
        }
    }

    if (count > 0) {
        int16_t point0 = h->pack_data[0].distance;
        if (point0 > 0 && point0 < 15000) {
            h->distance_mm = (uint16_t)point0;
        }
        h->confidence  = sum.confidence / count;
    }

    if (h->callback) {
        h->callback(&h->current_frame);
    }
}

/* ---- 初始化 ---- */
void STP23L_Init(STP23L_Handle *h, STP23L_FrameCallback callback)
{
    if (h == NULL) return;
    memset(h, 0, sizeof(STP23L_Handle));
    h->callback = callback;
}

/* ---- 协议状态机 ---- */
void STP23L_FeedByte(STP23L_Handle *h, uint8_t byte)
{
    if (h == NULL) return;

    /* 阶段1: 寻找起始符 (state 0~3) */
    if (h->state < 4) {
        if (byte == STP23L_HEADER) {
            h->state++;
        } else {
            h->state = 0;
        }
        return;
    }

    /* 阶段2: 解析协议头 (state 4~9) */
    if (h->state == 4) {
        if (byte == STP23L_DEVICE_ADDR) { h->state++; h->crc += byte; }
        else { h->state = 0; h->crc = 0; }
        return;
    }
    if (h->state == 5) {
        if (byte == STP23L_CMD_GET_DISTANCE) {
            h->pack_flag = STP23L_CMD_GET_DISTANCE;
        } else if (byte == STP23L_CMD_ACK) {
            h->pack_flag = STP23L_CMD_ACK;
        } else if (byte == STP23L_CMD_VERSION) {
            h->pack_flag = STP23L_CMD_VERSION;
        } else if (byte == STP23L_CMD_STOP) {
            h->pack_flag = STP23L_CMD_STOP;
        } else if (byte == STP23L_CMD_RESET_SYSTEM) {
            h->pack_flag = STP23L_CMD_RESET_SYSTEM;
        } else {
            h->state = 0; h->crc = 0;
            return;
        }
        h->state++; h->crc += byte;
        return;
    }
    if (h->state == 6) {
        if (byte == STP23L_CHUNK_OFFSET) { h->state++; h->crc += byte; }
        else { h->state = 0; h->crc = 0; }
        return;
    }
    if (h->state == 7) {
        if (byte == STP23L_CHUNK_OFFSET) { h->state++; h->crc += byte; }
        else { h->state = 0; h->crc = 0; }
        return;
    }
    if (h->state == 8) {
        h->data_len  = (uint16_t)byte;
        h->state++; h->crc += byte;
        return;
    }
    if (h->state == 9) {
        h->data_len |= ((uint16_t)byte << 8);
        h->state++; h->crc += byte;
        return;
    }

    /* 阶段3: 数据域 (state 10+) */
    if (h->pack_flag != STP23L_CMD_GET_DISTANCE) {
        /* 非测量数据帧: 跳过数据域, 到校验位后复位 */
        if (h->state == (uint8_t)(10 + h->data_len)) {
            h->crc = 0; h->state = 0; h->cnt = 0;
            h->pack_flag = 0; h->data_len = 0;
            return;
        }
        h->state++;
        return;
    }

    /* ----- 测量数据帧路径 ----- */

    /* 数据域: 12 个测量点 (state 10 ~ 189, 共 180 字节) */
    if (h->state < 190) {
        uint8_t idx  = (h->state - 10) % STP23L_POINT_SIZE;
        uint8_t *dst = (uint8_t *)&h->pack_data[h->cnt];

        dst[idx] = byte;
        h->crc += byte;
        h->state++;

        if (idx == STP23L_POINT_SIZE - 1) {
            h->cnt++;
        }
        return;
    }

    /* 时间戳: 4 字节 (state 190~193) */
    if (h->state == 190) {
        h->timestamp  = byte;
        h->crc += byte; h->state++;
        return;
    }
    if (h->state == 191) {
        h->timestamp |= (uint32_t)byte << 8;
        h->crc += byte; h->state++;
        return;
    }
    if (h->state == 192) {
        h->timestamp |= (uint32_t)byte << 16;
        h->crc += byte; h->state++;
        return;
    }
    if (h->state == 193) {
        h->timestamp |= (uint32_t)byte << 24;
        h->crc += byte; h->state++;
        return;
    }

    /* 校验和比对 (state=194) */
    if (h->state == 194) {
        if (byte == (uint8_t)h->crc) {
            STP23L_ProcessData(h);
            h->frame_count++;
        }
        h->crc = 0; h->state = 0; h->cnt = 0;
        h->pack_flag = 0; h->data_len = 0;
    }
}

/* ---- 发送命令 ---- */
static void STP23L_SendCmd(UART_HandleTypeDef *huart, uint8_t cmd)
{
    if (huart == NULL) return;

    uint8_t buf[11];
    uint8_t cs = STP23L_DEVICE_ADDR + cmd
               + STP23L_CHUNK_OFFSET + STP23L_CHUNK_OFFSET
               + 0 + 0;

    buf[0]  = STP23L_HEADER;
    buf[1]  = STP23L_HEADER;
    buf[2]  = STP23L_HEADER;
    buf[3]  = STP23L_HEADER;
    buf[4]  = STP23L_DEVICE_ADDR;
    buf[5]  = cmd;
    buf[6]  = STP23L_CHUNK_OFFSET;
    buf[7]  = STP23L_CHUNK_OFFSET;
    buf[8]  = 0x00;
    buf[9]  = 0x00;
    buf[10] = cs;

    HAL_UART_Transmit(huart, buf, sizeof(buf), 100);
}

void STP23L_SendGetDistance(UART_HandleTypeDef *huart) {
    STP23L_SendCmd(huart, STP23L_CMD_GET_DISTANCE);
}
void STP23L_SendStop(UART_HandleTypeDef *huart) {
    STP23L_SendCmd(huart, STP23L_CMD_STOP);
}
void STP23L_SendReset(UART_HandleTypeDef *huart) {
    STP23L_SendCmd(huart, STP23L_CMD_RESET_SYSTEM);
}
void STP23L_SendGetVersion(UART_HandleTypeDef *huart) {
    STP23L_SendCmd(huart, STP23L_CMD_VERSION);
}

/* ===== END OF FILE ===== */

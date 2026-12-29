#ifndef __BSP_ENCODER_H__
#define __BSP_ENCODER_H__
#include "stdint.h"
#include "fdcan.h"

#define ENCODER_COUNT 3//编码器数量3

typedef struct{
  uint8_t id;
  uint32_t ecd_abs;
  int32_t ecd_rel; //相对于上位机设定的位置的增量值
  float ang_rad;
  float ang_deg;
  uint32_t received_ms; // 最近一次合法位置回复
  volatile uint8_t valid;
}encoder_t;

typedef enum
{
  
  CAN_ID_ENCODER_0  = 0x01,
  CAN_ID_ENCODER_1  = 0x02,
  CAN_ID_ENCODER_2  = 0x03,
  CAN_ID_ENCODER_3  = 0x33,
  CAN_ID_ENCODER_4  = 0x34,
  CAN_ID_ENCODER_5  = 0x35,
  CAN_ID_ENCODER_6  = 0x36,
  CAN_ID_ENCODER_7  = 0x37,

  MASTER_ID_ENCODER_0  = 0x01,
  MASTER_ID_ENCODER_1  = 0x02,
  MASTER_ID_ENCODER_2  = 0x03,
  MASTER_ID_ENCODER_3  = 0x33,
  MASTER_ID_ENCODER_4  = 0x34,
  MASTER_ID_ENCODER_5  = 0x35,
  MASTER_ID_ENCODER_6  = 0x36,
  MASTER_ID_ENCODER_7  = 0x37,
} can_id_encoder_e;

typedef enum{
  CAN_BAUD_500K_ENCODER = 0x00,
  CAN_BAUD_1M_ENCODER = 0x01,
  CAN_BAUD_250K_ENCODER = 0x02,
  CAN_BAUD_125K_ENCODER = 0x03,
  CAN_BAUD_100K_ENCODER = 0x04,
}CAN_BAUD_ENCODER_T;

void fdcan_send_encoder(FDCAN_HandleTypeDef *hfdcan, uint16_t id, uint8_t *data, uint32_t len);
void encoder_init(encoder_t *encoder, uint8_t id);
void encoder_read(FDCAN_HandleTypeDef *hfdcan, encoder_t *encoder);
void encoder_set_zero(FDCAN_HandleTypeDef *hfdcan, encoder_t *encoder);
void encoder_set_id(FDCAN_HandleTypeDef *hfdcan, uint8_t initial_id, uint8_t id);
void encoder_set_baud(FDCAN_HandleTypeDef *hfdcan, encoder_t *encoder, CAN_BAUD_ENCODER_T baud);
void encoder_update(encoder_t *encoder, uint8_t *data);

extern encoder_t encoder[1][3];


#endif /* __BSP_ENCODER_H__ */

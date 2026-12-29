#include "bsp_encoder.h"
// Single-turn absolute encoder, 1024 counts/revolution.
// Keep the returned position unchanged; no software zero offset.

#define PI 3.14159265358979f

FDCAN_TxHeaderTypeDef fdcan_tx_header_encoder;
encoder_t encoder[1][3];

void fdcan_send_encoder(FDCAN_HandleTypeDef *hfdcan, uint16_t id, uint8_t *data, uint32_t len){
  if (len != 4U && len != 8U)
  {
    return;
  }
  fdcan_tx_header_encoder.Identifier = id;
  fdcan_tx_header_encoder.IdType = FDCAN_STANDARD_ID;
  fdcan_tx_header_encoder.TxFrameType = FDCAN_DATA_FRAME;
  fdcan_tx_header_encoder.FDFormat = FDCAN_CLASSIC_CAN;
  fdcan_tx_header_encoder.BitRateSwitch = FDCAN_BRS_OFF;
  fdcan_tx_header_encoder.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
  fdcan_tx_header_encoder.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
  fdcan_tx_header_encoder.MessageMarker = 0U;

  if(len<=4)
		fdcan_tx_header_encoder.DataLength = FDCAN_DLC_BYTES_4;
	else if(len==8)
		fdcan_tx_header_encoder.DataLength = FDCAN_DLC_BYTES_8;

  HAL_FDCAN_AddMessageToTxFifoQ(hfdcan, &fdcan_tx_header_encoder, data);
}

void encoder_init(encoder_t *encoder, uint8_t id)
{
  encoder->id = id;
  encoder->ecd_abs = 0;
  encoder->ecd_rel = 0;
  encoder->ang_rad = 0.0f;
  encoder->ang_deg = 0.0f;
  encoder->received_ms = 0U;
  encoder->valid = 0U;
}

void encoder_read(FDCAN_HandleTypeDef *hfdcan, encoder_t *encoder)
{
  uint8_t data[4];
  data[0] = 0x04;
  data[1] = encoder->id;
  data[2] = 0x01;
  data[3] = 0x00;

  fdcan_send_encoder(hfdcan, encoder->id, data, 4);
}

void encoder_set_zero(FDCAN_HandleTypeDef *hfdcan, encoder_t *encoder)
{
  uint8_t data[4];
  data[0] = 0x04;
  data[1] = encoder->id;
  data[2] = 0x06;
  data[3] = 0x00;

  fdcan_send_encoder(hfdcan, encoder->id, data, 4);
}

void encoder_set_id(FDCAN_HandleTypeDef *hfdcan, uint8_t initial_id, uint8_t id){//将总线上initial_id的编码器设定为指定id
  uint8_t data[4];
  data[0] = 0x04;
  data[1] = initial_id;//默认id为0x01
  data[2] = 0x02;
  data[3] = id;
  fdcan_send_encoder(hfdcan, initial_id, data, 4);//默认id为0x01
}



void encoder_set_baud(FDCAN_HandleTypeDef *hfdcan, encoder_t *encoder, CAN_BAUD_ENCODER_T baud)
{
  uint8_t data[4];
  data[0] = 0x04;
  data[1] = encoder->id;
  data[2] = 0x03;
  data[3] = baud;//0x01 1M

  fdcan_send_encoder(hfdcan, encoder->id, data, 4);
}


void encoder_update(encoder_t *encoder, uint8_t *data)
{
  uint32_t position;

  /* Only position replies (FUNC 0x01) contain the four-byte count. */
  if (data[0] != 0x07 || data[1] != encoder->id || data[2] != 0x01)
  {
    return;
  }

  position = ((uint32_t)data[6] << 24) | ((uint32_t)data[5] << 16) |
             ((uint32_t)data[4] << 8) | (uint32_t)data[3];
  if (position >= 1024U)
  {
    return;
  }

  encoder->ecd_abs = position;
  encoder->ecd_rel = (int32_t)position;
  encoder->ang_deg = (float)position * 360.0f / 1024.0f;
  encoder->ang_rad = (float)position * 2.0f * PI / 1024.0f;
  encoder->received_ms = HAL_GetTick();
  encoder->valid = 1U;
}

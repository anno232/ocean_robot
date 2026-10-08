#include "bsp_encoder.h"
//注意使用的款式，目前实验室的两个都是16圈绝对值、10bit分辨率
//强烈建议使用前设置ecd值为最大值的一半（比如16圈*1024分辨率/2），而不是0（因为该编码器值为无符号）

#define PI 3.14159265358979f

FDCAN_TxHeaderTypeDef fdcan_tx_header_encoder;
encoder_t encoder[3][2];

void fdcan_send_encoder(FDCAN_HandleTypeDef *hfdcan, uint16_t id, uint8_t *data, uint32_t len){
  fdcan_tx_header_encoder.Identifier = id;
  fdcan_tx_header_encoder.IdType = FDCAN_STANDARD_ID;
  fdcan_tx_header_encoder.TxFrameType = FDCAN_DATA_FRAME;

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

void encoder_update(encoder_t *encoder, uint8_t *data)
{
  encoder->ecd_abs = (data[6]<<24) | (data[5]<<16) | (data[4]<<8) | data[3];
  encoder->ecd_rel = (int32_t)(encoder->ecd_abs - 8192);
  encoder->ang_deg = (float)encoder->ecd_rel * 360.0f / 1024.0f; // 10bit分辨率
  encoder->ang_rad = (float)encoder->ecd_rel * 2.0f * PI / 1024.0f;
}

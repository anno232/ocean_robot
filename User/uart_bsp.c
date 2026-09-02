#include "uart_bsp.h"
#include "string.h"
#include "usart.h"

#define SBUS_HEAD 0X0F
#define SBUS_END 0X00
#define REMOTE_RC_OFFSET 1024
#define REMOTE_TOGGLE_DUAL_VAL 1024
#define REMOTE_TOGGLE_THRE_VAL_A 600
#define REMOTE_TOGGLE_THRE_VAL_B 1400
#define DEAD_AREA	120
#define abs(x) x>0?x:-x

uint8_t   dbus_buf[DBUS_BUFLEN];
uint8_t rx_buff[BUFF_SIZE];

rc_info_t rc_ctrl = rc_Init;

static int uart_receive_dma_no_it(UART_HandleTypeDef* huart, uint8_t* pData, uint32_t Size)
{
  uint32_t tmp1 = 0;
  tmp1 = huart->RxState;
	
	if (tmp1 == HAL_UART_STATE_READY)
	{
		if ((pData == NULL) || (Size == 0))
		{
			return HAL_ERROR;
		}
 
		huart->pRxBuffPtr = pData;
		huart->RxXferSize = Size;
		huart->ErrorCode  = HAL_UART_ERROR_NONE;
 
		HAL_DMA_Start(huart->hdmarx, (uint32_t)&huart->Instance->RDR, (uint32_t)pData, Size);
		
	
		SET_BIT(huart->Instance->CR3, USART_CR3_DMAR);
		return HAL_OK;
	}
	else
	{
		return HAL_BUSY;
	}
}


void dbus_uart_init(void)
{
	__HAL_UART_CLEAR_IDLEFLAG(&DBUS_HUART);
	__HAL_UART_ENABLE_IT(&DBUS_HUART, UART_IT_IDLE);
	uart_receive_dma_no_it(&DBUS_HUART, dbus_buf, DBUS_MAX_LEN);
}




void rc_callback_handler(rc_info_t *rc_ctrl, uint8_t *buff)
{
  rc_ctrl->ch0 = (buff[0] | buff[1] << 8) & 0x07FF;0x07FF;
  rc_ctrl->ch0 -= 1024;
  rc_ctrl->ch1 = (buff[1] >> 3 | buff[2] << 5) & 0x07FF;
  rc_ctrl->ch1 -= 1024;
  rc_ctrl->ch2 = (buff[2] >> 6 | buff[3] << 2 | buff[4] << 10) & 0x07FF;
  rc_ctrl->ch2 -= 1024;
  rc_ctrl->ch3 = (buff[4] >> 1 | buff[5] << 7) & 0x07FF;
  rc_ctrl->ch3 -= 1024;
  rc_ctrl->roll = (buff[16] | (buff[17] << 8)) & 0x07FF;  
  rc_ctrl->roll -= 1024;
 
  rc_ctrl->sw1 = ((buff[5] >> 4) & 0x000C) >> 2;
  rc_ctrl->sw2 = (buff[5] >> 4) & 0x0003;
	

}

const rc_info_t *get_remote_control_point(void)
{
    return &rc_ctrl;
}


uint16_t dma_current_data_counter(DMA_Stream_TypeDef *dma_stream)
{
  return ((uint16_t)(dma_stream->NDTR));
}
 
static void uart_rx_idle_callback(UART_HandleTypeDef* huart)
{
	__HAL_UART_CLEAR_IDLEFLAG(huart);
	
	if (huart == &DBUS_HUART)
	{
		__HAL_DMA_DISABLE(huart->hdmarx);
 
		if ((DBUS_MAX_LEN - dma_current_data_counter(huart->hdmarx->Instance)) == DBUS_BUFLEN)
		{
			rc_callback_handler(&rc_ctrl, dbus_buf);	
		}
		__HAL_DMA_SET_COUNTER(huart->hdmarx, DBUS_MAX_LEN);
		__HAL_DMA_ENABLE(huart->hdmarx);

	}
}

void uart_receive_handler(UART_HandleTypeDef *huart)
{
	if (__HAL_UART_GET_FLAG(huart, UART_FLAG_IDLE) && 
			__HAL_UART_GET_IT_SOURCE(huart, UART_IT_IDLE))
	{
		uart_rx_idle_callback(huart);
	}
}



//toidle是什么

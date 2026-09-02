#ifndef __UART_BSP_H__
#define __UART_BSP_H__

#include "main.h"

#define BUFF_SIZE	25
#define DBUS_MAX_LEN     (50)
#define DBUS_BUFLEN      (18)
#define DBUS_HUART       huart5


/* ----------------------- RC Switch Definition----------------------------- */
#define RC_SW_UP                ((uint16_t)1)
#define RC_SW_MID               ((uint16_t)3)
#define RC_SW_DOWN              ((uint16_t)2)
#define right_switch_is_down(s)       (sw2 == RC_SW_DOWN)
#define right_switch_is_mid(s)        (sw2 == RC_SW_MID)
#define right_switch_is_up(s)         (sw2 == RC_SW_UP)

#define left_switch_is_down(s)       (sw1 == RC_SW_DOWN)
#define left_switch_is_mid(s)        (sw1 == RC_SW_MID)
#define left_switch_is_up(s)         (sw1 == RC_SW_UP)


extern uint8_t   dbus_buf[DBUS_BUFLEN];

typedef __packed struct
{
  int16_t ch0;   
  int16_t ch1;   
  int16_t ch2;   
  int16_t ch3;   
  int16_t roll;  
  uint8_t sw1;   
  uint8_t sw2;   
} rc_info_t;
 
#define rc_Init   \
{                 \
		0,            \
		0,            \
		0,            \
		0,            \
		0,            \
		0,            \
		0,            \
}
extern rc_info_t rc_ctrl;

extern const rc_info_t *get_remote_control_point(void);
extern void dbus_uart_init(void);
extern void rc_callback_handler(rc_info_t *rc_ctrl, uint8_t *buff);
extern void uart_receive_handler(UART_HandleTypeDef *huart);
#endif /*__UART_BSP_H__ */


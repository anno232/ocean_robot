#ifndef __APP_LASER_H
#define __APP_LASER_H

#include "main.h"
#include "stp23l.h"
#define LASER_TIMEOUT_MS 500U // 超过此间隔，链路离线且不跨缺样区间测速

/* LASER_0=USART10 direct; LASER_1..4=USART1 forward; LASER_5..8=UART7. */
typedef enum {
    LASER_0 = 0, LASER_1, LASER_2, LASER_3, LASER_4,
    LASER_5, LASER_6, LASER_7, LASER_8, LASER_COUNT
} LASER_ID;
/* Physical wiring: LASER_0 G001 down; LASER_1 G003 lift; LASER_2 G003 front;
 * LASER_3 G003 horizontal; LASER_4 G003 down; LASER_5 G002 horizontal;
 * LASER_6 G002 lift; LASER_7 G001 lift; LASER_8 G001 rear. */

/* 转发板每包带四路距离，序号和接收时间按包更新。 */
typedef struct {
    uint64_t sequence;
    uint32_t received_ms;
    uint16_t distance_mm;
    uint8_t online;
} laser_sample_t;

const laser_sample_t *laser_snapshot(void);
void laser_init(void);
void laser_process(void);
void laser_uart_rx_cplt(UART_HandleTypeDef *huart);
void laser_uart_rx_event(UART_HandleTypeDef *huart, uint16_t size);
void laser_uart_error_cplt(UART_HandleTypeDef *huart);
uint16_t laser_get_distance(uint8_t idx);
uint8_t laser_is_online(uint8_t idx);
extern volatile uint32_t laser_uart1_frames;
extern volatile uint32_t laser_uart1_bad_frames;
extern volatile uint32_t laser_uart7_frames;
extern volatile uint32_t laser_uart7_bad_frames;
extern volatile uint32_t laser_uart_errors;

#endif

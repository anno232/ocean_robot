#ifndef __APP_LASER_H
#define __APP_LASER_H

#include "main.h"
#include "stp23l.h"

/* 0: USART10 direct laser; 1..4: F103 channels via USART1. */
typedef enum {
    LASER_0 = 0, LASER_1, LASER_2, LASER_3, LASER_4, LASER_COUNT
} LASER_ID;

void laser_init(void);
void laser_process(void);
void laser_uart_rx_cplt(UART_HandleTypeDef *huart);
void laser_uart_rx_event(UART_HandleTypeDef *huart, uint16_t size);
void laser_uart_error_cplt(UART_HandleTypeDef *huart);
uint16_t laser_get_distance(uint8_t idx);
uint8_t laser_is_online(uint8_t idx);
extern volatile uint32_t laser_forward_frames;
extern volatile uint32_t laser_forward_bad_frames;
extern volatile uint32_t laser_uart_errors;

#endif

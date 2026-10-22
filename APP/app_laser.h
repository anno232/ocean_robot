#ifndef __APP_LASER_H
#define __APP_LASER_H

#include "main.h"
#include "stp23l.h"

/* 0: USART10 direct laser; 1..4: F103 channels via USART1. */
typedef enum {
    LIDAR_0 = 0, LIDAR_1, LIDAR_2, LIDAR_3, LIDAR_4, LIDAR_COUNT
} LIDAR_ID;

void lidar_init(void);
void lidar_process(void);
void lidar_uart_rx_cplt(UART_HandleTypeDef *huart);
void lidar_uart_rx_event(UART_HandleTypeDef *huart, uint16_t size);
void lidar_uart_error_cplt(UART_HandleTypeDef *huart);
uint16_t lidar_get_distance(uint8_t idx);
uint8_t lidar_is_online(uint8_t idx);
extern volatile uint32_t lidar_forward_frames;
extern volatile uint32_t lidar_forward_bad_frames;
extern volatile uint32_t lidar_uart_errors;

#endif

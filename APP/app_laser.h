#ifndef __APP_LASER_H
#define __APP_LASER_H

#include "main.h"
#include "stp23l.h"

#define LIDAR_COUNT 1

void lidar_init(void);
void lidar_uart_rx_cplt(UART_HandleTypeDef *huart);   /* main 回调转发用 */
void lidar_uart_error_cplt(UART_HandleTypeDef *huart);/* main 错误回调转发用 */
uint16_t lidar_get_distance(uint8_t idx);

#endif

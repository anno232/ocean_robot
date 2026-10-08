#include "app_laser.h"
#include "usart.h"     /* huart10 在这里才需要, 放 .c 而不是 .h */


static STP23L_Handle lidar[STP23L_MAX_LIDAR];
static uint8_t lidar_rx[STP23L_MAX_LIDAR];
static UART_HandleTypeDef* const lidar_uart[] = { &huart10 };

void lidar_init(void)
{
    for (int i = 0; i < LIDAR_COUNT; i++) {
        STP23L_Init(&lidar[i], NULL);
        HAL_UART_Receive_IT(lidar_uart[i], &lidar_rx[i], 1);
    }
}

void lidar_uart_rx_cplt(UART_HandleTypeDef *huart)
{
    for (int i = 0; i < LIDAR_COUNT; i++) {
        if (huart == lidar_uart[i]) {
            STP23L_FeedByte(&lidar[i], lidar_rx[i]);
            HAL_UART_Receive_IT(lidar_uart[i], &lidar_rx[i], 1);
            break;
        }
    }
}

uint16_t lidar_get_distance(uint8_t idx)
{
    return (idx < LIDAR_COUNT) ? lidar[idx].distance_mm : 0;
}

void lidar_uart_error_cplt(UART_HandleTypeDef *huart)
{
    /* UART 出错(过载/帧错误等)导致接收中断停止时, 恢复对应雷达的接收 */
    for (int i = 0; i < LIDAR_COUNT; i++) {
        if (huart->Instance == lidar_uart[i]->Instance) {
            HAL_UART_Receive_IT(lidar_uart[i], &lidar_rx[i], 1);
            return;
        }
    }
}


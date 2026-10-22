#include "app_laser.h"
#include "usart.h"
#include <string.h>

#define FORWARD_DMA_SIZE 256U
#define FORWARD_FRAME_SIZE 11U
#define LASER_TIMEOUT_MS 500U

static STP23L_Handle direct_lidar;
static uint8_t direct_rx;
/* Explicit scatter placement in AXI SRAM: DMA1 cannot access DTCM. */
static uint8_t forward_dma[FORWARD_DMA_SIZE]
    __attribute__((section("laser_dma"), aligned(32)));
static uint16_t forward_read;
static uint8_t forward_frame[FORWARD_FRAME_SIZE];
static uint8_t forward_count;
static volatile uint16_t forward_distance[4];
static volatile uint32_t forward_tick;
static volatile uint8_t forward_seen;
static volatile uint8_t forward_restart;
static volatile uint8_t direct_restart;
static uint32_t direct_tick;
static uint32_t direct_frames;
static uint8_t direct_seen;
volatile uint32_t lidar_forward_frames;
volatile uint32_t lidar_forward_bad_frames;
volatile uint32_t lidar_uart_errors;

static HAL_StatusTypeDef forward_start(void)
{
    forward_read = 0U;
    forward_count = 0U;
    return HAL_UARTEx_ReceiveToIdle_DMA(&huart1, forward_dma, FORWARD_DMA_SIZE);
}

/* Sliding resynchronization also handles delimiters inside payload bytes. */
static void forward_feed(uint8_t byte)
{
    uint8_t check = 0U;
    uint8_t i;
    if (forward_count == 0U && byte != 0x7BU) return;
    forward_frame[forward_count++] = byte;
    if (forward_count < FORWARD_FRAME_SIZE) return;
    for (i = 0U; i < 9U; ++i) check ^= forward_frame[i];
    if (forward_frame[10] == 0x7DU && check == forward_frame[9]) {
        for (i = 0U; i < 4U; ++i) {
            forward_distance[i] = (uint16_t)(((uint16_t)forward_frame[1U + 2U*i] << 8)
                                           | forward_frame[2U + 2U*i]);
        }
        forward_tick = HAL_GetTick();
        forward_seen = 1U;
        ++lidar_forward_frames;
        forward_count = 0U;
    } else {
        ++lidar_forward_bad_frames;
        for (i = 1U; i < FORWARD_FRAME_SIZE; ++i) {
            if (forward_frame[i] == 0x7BU) break;
        }
        forward_count = (uint8_t)(FORWARD_FRAME_SIZE - i);
        memmove(forward_frame, &forward_frame[i], forward_count);
    }
}

void lidar_init(void)
{
    STP23L_Init(&direct_lidar, NULL);
    memset((void *)forward_distance, 0, sizeof(forward_distance));
    forward_seen = 0U;
    direct_seen = 0U;
    direct_frames = 0U;
    lidar_forward_frames = 0U;
    lidar_forward_bad_frames = 0U;
    lidar_uart_errors = 0U;
    direct_restart = (HAL_UART_Receive_IT(&huart10, &direct_rx, 1U) != HAL_OK);
    forward_restart = (forward_start() != HAL_OK);
}

void lidar_uart_rx_cplt(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART10) {
        STP23L_FeedByte(&direct_lidar, direct_rx);
        if (HAL_UART_Receive_IT(&huart10, &direct_rx, 1U) != HAL_OK)
            direct_restart = 1U;
    }
}

void lidar_uart_rx_event(UART_HandleTypeDef *huart, uint16_t size)
{
    uint16_t end;
    if (huart->Instance != USART1 || forward_restart || size > FORWARD_DMA_SIZE) return;
    /* HT, TC and IDLE all report buffer positions, not packet lengths.
       Sample the current hardware position to tolerate a delayed IDLE/TC event. */
    end = (uint16_t)(FORWARD_DMA_SIZE - __HAL_DMA_GET_COUNTER(huart->hdmarx));
    if (end == FORWARD_DMA_SIZE) end = 0U;
    while (forward_read != end) {
        forward_feed(forward_dma[forward_read]);
        forward_read = (uint16_t)((forward_read + 1U) % FORWARD_DMA_SIZE);
    }
}

void lidar_uart_error_cplt(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1) {
        ++lidar_uart_errors;
        forward_restart = 1U;
        forward_seen = 0U;
    } else if (huart->Instance == USART10) {
        ++lidar_uart_errors;
        direct_restart = 1U;
    }
}

/* Retry outside interrupts; do not block or draw the LCD in UART callbacks. */
void lidar_process(void)
{
    if (direct_restart) {
        (void)HAL_UART_AbortReceive(&huart10);
        STP23L_Init(&direct_lidar, NULL);
        direct_seen = 0U;
        direct_frames = 0U;
        direct_restart = 0U;
        if (HAL_UART_Receive_IT(&huart10, &direct_rx, 1U) != HAL_OK)
            direct_restart = 1U;
    }
    if (forward_restart) {
        (void)HAL_UART_AbortReceive(&huart1);
        forward_restart = 0U;
        if (forward_start() != HAL_OK) forward_restart = 1U;
    }
    if (direct_lidar.frame_count != direct_frames) {
        direct_frames = direct_lidar.frame_count;
        direct_tick = HAL_GetTick();
        direct_seen = 1U;
    }
}

uint16_t lidar_get_distance(uint8_t idx)
{
    if (idx == LIDAR_0) return direct_lidar.distance_mm;
    return (idx < LIDAR_COUNT) ? forward_distance[idx - 1U] : 0U;
}

uint8_t lidar_is_online(uint8_t idx)
{
    if (idx == LIDAR_0)
        return (uint8_t)(direct_seen && !direct_restart &&
                        (HAL_GetTick() - direct_tick < LASER_TIMEOUT_MS));
    if (idx < LIDAR_COUNT)
        return (uint8_t)(forward_seen && !forward_restart &&
                        (HAL_GetTick() - forward_tick < LASER_TIMEOUT_MS));
    return 0U;
}

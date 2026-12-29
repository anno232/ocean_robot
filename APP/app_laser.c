#include "app_laser.h"
#include "usart.h"
#include <string.h>

#define UART_RX_DMA_SIZE 256U
#define UART_SENSOR_FRAME_SIZE 11U

STP23L_Handle uart10_laser;
static uint8_t uart10_rx;
/* Explicit scatter placement in AXI SRAM: DMA1 cannot access DTCM. */
static uint8_t uart1_dma[UART_RX_DMA_SIZE]
    __attribute__((section("laser_dma"), aligned(32)));
static uint8_t uart7_dma[UART_RX_DMA_SIZE]
    __attribute__((section("laser_dma"), aligned(32)));
static uint16_t uart1_read;
static uint16_t uart7_read;
static uint8_t uart1_frame[UART_SENSOR_FRAME_SIZE];
static uint8_t uart7_frame[UART_SENSOR_FRAME_SIZE];
static uint8_t uart1_count;
static uint8_t uart7_count;
uint16_t uart1_distance[4];
uint16_t uart7_distance[4];
static volatile uint32_t uart1_tick;
static volatile uint32_t uart7_tick;
static volatile uint8_t uart1_seen;
static volatile uint8_t uart7_seen;
static volatile uint8_t uart1_restart;
static volatile uint8_t uart7_restart;
static volatile uint8_t uart10_restart;
static uint32_t uart10_tick;
static uint32_t uart10_frames;
static uint8_t uart10_seen;
volatile uint32_t laser_uart1_frames;
volatile uint32_t laser_uart1_bad_frames;
volatile uint32_t laser_uart7_frames;
volatile uint32_t laser_uart7_bad_frames;
volatile uint32_t laser_uart_errors;

static uint64_t uart10_sequence;
static uint64_t uart1_sequence;
static uint64_t uart7_sequence;
static uint16_t uart10_sample_mm;
static uint32_t uart10_sample_tick;
static laser_sample_t samples[LASER_COUNT];
static void capture_samples(void);

/* 直连雷达无有效第 0 点时，驱动会保留旧距离；遥测只取本帧。 */
static void uart10_sample(const STP23L_Frame *frame)
{
    int16_t mm = frame->points[0].distance;
    uart10_sample_mm = (mm > 0 && mm < 15000) ? (uint16_t)mm : 0U;
    uart10_sample_tick = HAL_GetTick();
    ++uart10_sequence;
}

//uart10 0 uart1 1-4 uart7 5-8

static HAL_StatusTypeDef uart1_start(void)
{
    uart1_read = 0U;
    uart1_count = 0U;
    return HAL_UARTEx_ReceiveToIdle_DMA(&huart1, uart1_dma, UART_RX_DMA_SIZE);
}

static HAL_StatusTypeDef uart7_start(void)
{
    uart7_read = 0U;
    uart7_count = 0U;
    return HAL_UARTEx_ReceiveToIdle_DMA(&huart7, uart7_dma, UART_RX_DMA_SIZE);
}

/* Sliding resynchronization also handles delimiters inside payload bytes. */
static void uart_feed(uint8_t byte, uint8_t *frame, uint8_t *count,
                      volatile uint16_t *distance, volatile uint32_t *tick,
                      volatile uint8_t *seen, volatile uint32_t *frames,
                      volatile uint32_t *bad_frames)
{
    uint8_t check = 0U;
    uint8_t i;
    if (*count == 0U && byte != 0x7BU) return;
    frame[(*count)++] = byte;
    if (*count < UART_SENSOR_FRAME_SIZE) return;
    for (i = 0U; i < 9U; ++i) check ^= frame[i];
    if (frame[10] == 0x7DU && check == frame[9]) {
        for (i = 0U; i < 4U; ++i) {
            distance[i] = (uint16_t)(((uint16_t)frame[1U + 2U*i] << 8)
                                   | frame[2U + 2U*i]);
        }
        *tick = HAL_GetTick();
        *seen = 1U;
        ++*frames;
        if (distance == uart1_distance) ++uart1_sequence;
        else ++uart7_sequence;
        *count = 0U;
    } else {
        ++*bad_frames;
        for (i = 1U; i < UART_SENSOR_FRAME_SIZE; ++i) {
            if (frame[i] == 0x7BU) break;
        }
        *count = (uint8_t)(UART_SENSOR_FRAME_SIZE - i);
        memmove(frame, &frame[i], *count);
    }
}

void laser_init(void)
{
    uart10_sequence = uart1_sequence = uart7_sequence = 0U;
    uart10_sample_tick = uart1_tick = uart7_tick = 0U;
    STP23L_Init(&uart10_laser, uart10_sample);
    memset((void *)uart1_distance, 0, sizeof(uart1_distance));
    memset((void *)uart7_distance, 0, sizeof(uart7_distance));
    uart1_seen = 0U;
    uart7_seen = 0U;
    uart10_seen = 0U;
    uart10_frames = 0U;
    laser_uart1_frames = 0U;
    laser_uart1_bad_frames = 0U;
    laser_uart7_frames = 0U;
    laser_uart7_bad_frames = 0U;
    laser_uart_errors = 0U;
    uart10_restart = (HAL_UART_Receive_IT(&huart10, &uart10_rx, 1U) != HAL_OK);
    uart1_restart = (uart1_start() != HAL_OK);
    uart7_restart = (uart7_start() != HAL_OK);
}

void laser_uart_rx_cplt(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART10) {
        STP23L_FeedByte(&uart10_laser, uart10_rx);
        if (HAL_UART_Receive_IT(&huart10, &uart10_rx, 1U) != HAL_OK)
            uart10_restart = 1U;
    }
}

void laser_uart_rx_event(UART_HandleTypeDef *huart, uint16_t size)
{
    uint16_t end;
    uint8_t *dma;
    uint16_t *read;
    uint8_t *frame;
    uint8_t *count;
    volatile uint16_t *distance;
    volatile uint32_t *tick;
    volatile uint8_t *seen;
    volatile uint32_t *frames;
    volatile uint32_t *bad_frames;

    if (huart->Instance == USART1) {
        if (uart1_restart) return;
        dma = uart1_dma;
        read = &uart1_read;
        frame = uart1_frame;
        count = &uart1_count;
        distance = uart1_distance;
        tick = &uart1_tick;
        seen = &uart1_seen;
        frames = &laser_uart1_frames;
        bad_frames = &laser_uart1_bad_frames;
    } else if (huart->Instance == UART7) {
        if (uart7_restart) return;
        dma = uart7_dma;
        read = &uart7_read;
        frame = uart7_frame;
        count = &uart7_count;
        distance = uart7_distance;
        tick = &uart7_tick;
        seen = &uart7_seen;
        frames = &laser_uart7_frames;
        bad_frames = &laser_uart7_bad_frames;
    } else {
        return;
    }
    if (size > UART_RX_DMA_SIZE) return;
    /* HT, TC and IDLE all report buffer positions, not packet lengths.
       Sample the current hardware position to tolerate a delayed IDLE/TC event. */
    end = (uint16_t)(UART_RX_DMA_SIZE - __HAL_DMA_GET_COUNTER(huart->hdmarx));
    if (end == UART_RX_DMA_SIZE) end = 0U;
    while (*read != end) {
        uart_feed(dma[*read], frame, count, distance, tick, seen, frames, bad_frames);
        *read = (uint16_t)((*read + 1U) % UART_RX_DMA_SIZE);
    }
}
//DMA event -> HAL_UARTEx_RxEventCallback -> laser_uart_rx_event -> uart_feed

void laser_uart_error_cplt(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1) {
        ++laser_uart_errors;
        uart1_restart = 1U;
        uart1_seen = 0U;
    } else if (huart->Instance == USART10) {
        ++laser_uart_errors;
        uart10_restart = 1U;
    } else if (huart->Instance == UART7) {
        ++laser_uart_errors;
        uart7_restart = 1U;
        uart7_seen = 0U;
    }
}

/* Retry outside interrupts; do not block or draw the LCD in UART callbacks. */
void laser_process(void)
{
    if (uart10_restart) {
        (void)HAL_UART_AbortReceive(&huart10);
        STP23L_Init(&uart10_laser, uart10_sample);
        uart10_seen = 0U;
        uart10_frames = 0U;
        uart10_restart = 0U;
        if (HAL_UART_Receive_IT(&huart10, &uart10_rx, 1U) != HAL_OK)
            uart10_restart = 1U;
    }
    if (uart1_restart) {
        (void)HAL_UART_AbortReceive(&huart1);
        uart1_restart = 0U;
        if (uart1_start() != HAL_OK) uart1_restart = 1U;
    }
    if (uart7_restart) {
        (void)HAL_UART_AbortReceive(&huart7);
        uart7_restart = 0U;
        if (uart7_start() != HAL_OK) uart7_restart = 1U;
    }
    if (uart10_laser.frame_count != uart10_frames) {
        uart10_frames = uart10_laser.frame_count;
        uart10_tick = HAL_GetTick();
        uart10_seen = 1U;
    }
    capture_samples();
}

uint16_t laser_get_distance(uint8_t idx)
{
    if (idx == LASER_0) return uart10_laser.distance_mm;
    if (idx >= LASER_1 && idx <= LASER_4) return uart1_distance[idx - LASER_1];
    if (idx >= LASER_5 && idx <= LASER_8) return uart7_distance[idx - LASER_5];
    return 0U;
}

/* 控制任务每轮采集一次，轴反馈和两帧激光遥测共用这批数据。 */
const laser_sample_t *laser_snapshot(void)
{
    return samples;
}

/* 隔离转发板报出的 65535 mm 异常值。保留原始数组供 Watch 排查。 */
static uint16_t valid_distance_or_zero(uint16_t distance)
{
    return distance == UINT16_MAX ? 0U : distance;
}

static void capture_samples(void)
{
    /* 只在复制数据时屏蔽中断，避免两帧 0x62 取到不同批次的 UART7 数据。 */
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    samples[LASER_0] = (laser_sample_t){uart10_sequence, uart10_sample_tick, uart10_sample_mm,
        uart10_seen && !uart10_restart && HAL_GetTick() - uart10_sample_tick < LASER_TIMEOUT_MS};
    uint8_t online1 = laser_is_online(LASER_1);
    uint8_t online7 = laser_is_online(LASER_5);
    for (uint8_t i = 0; i < 4U; ++i) {
        samples[LASER_1 + i] = (laser_sample_t){uart1_sequence, uart1_tick, valid_distance_or_zero(uart1_distance[i]), online1};
        samples[LASER_5 + i] = (laser_sample_t){uart7_sequence, uart7_tick, valid_distance_or_zero(uart7_distance[i]), online7};
    }
    __set_PRIMASK(primask);
}

uint8_t laser_is_online(uint8_t idx)
{
    if (idx == LASER_0)
        return (uint8_t)(uart10_seen && !uart10_restart &&
                        (HAL_GetTick() - uart10_tick < LASER_TIMEOUT_MS));
    if (idx >= LASER_1 && idx <= LASER_4)
        return (uint8_t)(uart1_seen && !uart1_restart &&
                        (HAL_GetTick() - uart1_tick < LASER_TIMEOUT_MS));
    if (idx >= LASER_5 && idx <= LASER_8)
        return (uint8_t)(uart7_seen && !uart7_restart &&
                        (HAL_GetTick() - uart7_tick < LASER_TIMEOUT_MS));
    return 0U;
}

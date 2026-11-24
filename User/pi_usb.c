#include "pi_usb.h"
#include "mcu_protocol.h"
#include "app_mcu_protocol.h"
#include "usbd_cdc_if.h"
#include "dm_motor_ctrl.h"
#include "app_laser.h"

#define PI_RX_BUFFER_SIZE 512U
#define PI_TX_QUEUE_CAPACITY 32U

static uint8_t rx_ring[PI_RX_BUFFER_SIZE];
static volatile uint16_t rx_write;
static volatile uint16_t rx_read;
static uint8_t frame[MCU_PROTOCOL_MAX_FRAME_SIZE];
static uint32_t last_valid_frame_tick;
static uint8_t valid_frame_seen;
static uint8_t tx_queue[PI_TX_QUEUE_CAPACITY][MCU_PROTOCOL_MAX_FRAME_SIZE];
static uint16_t tx_queue_size[PI_TX_QUEUE_CAPACITY];
static uint8_t tx_queue_head;
static uint8_t tx_queue_tail;
static uint8_t tx_queue_count;

#define PI_USB_LINK_TIMEOUT_MS 1000U

static uint16_t ring_count(void)
{
    return (uint16_t)((rx_write - rx_read) & (PI_RX_BUFFER_SIZE - 1U));
}

static uint8_t ring_peek(uint16_t offset)
{
    return rx_ring[(rx_read + offset) & (PI_RX_BUFFER_SIZE - 1U)];//& 防止数组越界
}

static void ring_drop(uint16_t count)
{
    rx_read = (uint16_t)((rx_read + count) & (PI_RX_BUFFER_SIZE - 1U));
}

//A5 5A | CMD | LEN | DATA | CRC_L | CRC_H
uint8_t pi_usb_send_frame(uint8_t cmd, const uint8_t *data, uint8_t data_size)
{
    uint16_t frame_size;

    if (tx_queue_count >= PI_TX_QUEUE_CAPACITY) {
        return 0U;
    }

    frame_size = mcu_protocol_build_frame(
        cmd, data, data_size, tx_queue[tx_queue_head], MCU_PROTOCOL_MAX_FRAME_SIZE);
    if (frame_size == 0U) {
        return 0U;
    }

    tx_queue_size[tx_queue_head] = frame_size;
    tx_queue_head = (uint8_t)((tx_queue_head + 1U) % PI_TX_QUEUE_CAPACITY);
    ++tx_queue_count;
    return 1U;
}

static void tx_queue_process(void)
{
    if (tx_queue_count != 0U &&
        CDC_Transmit_HS(tx_queue[tx_queue_tail], tx_queue_size[tx_queue_tail]) == USBD_OK) {
        tx_queue_tail = (uint8_t)((tx_queue_tail + 1U) % PI_TX_QUEUE_CAPACITY);
        --tx_queue_count;
    }
}

static void send_ack(uint8_t request_cmd, uint8_t result)//A5 5A | CMD | LEN | DATA | CRC低字节 CRC高字节
{
    uint8_t data[2];

    data[0] = request_cmd;
    data[1] = result;
    (void)pi_usb_send_frame(PI_USB_CMD_ACK, data, sizeof(data));
}

static void send_feedback(void)
{
    uint8_t data[36];
    uint16_t distance;
    int16_t torque;
    uint8_t i;
    uint16_t offset = 0U;

    for (i = 0U; i < (uint8_t)num; ++i)
    {
        torque = (int16_t)(motor[i].para.tor * 100.0f);
        data[offset++] = (uint8_t)torque;
        data[offset++] = (uint8_t)((uint16_t)torque >> 8);
    }

    distance = laser_get_distance(0U);
    data[offset++] = (uint8_t)distance;
    data[offset++] = (uint8_t)(distance >> 8);

    (void)pi_usb_send_frame(PI_USB_CMD_GET_FEEDBACK, data, sizeof(data));
}

static void execute_command(uint8_t cmd, uint8_t length, const uint8_t *data)//00 成功 01 cmd不支持 02 len或data错误 
{
    if (cmd != PI_USB_CMD_GET_FEEDBACK) {
        send_ack(cmd, PI_USB_RESULT_UNSUPPORTED);
    } else if (length != 0U) {
        send_ack(cmd, PI_USB_RESULT_BAD_DATA);
    } else {
        send_feedback();
    }
    (void)data;
}

void pi_usb_init(void)
{
    rx_write = 0U;
    rx_read = 0U;//缓冲区
    last_valid_frame_tick = 0U;
    valid_frame_seen = 0U;//检测连接
    tx_queue_head = 0U;
    tx_queue_tail = 0U;
    tx_queue_count = 0U;
}

uint8_t pi_usb_link_alive(void)
{
    if (valid_frame_seen == 0U)
    {
        return 0U;
    }

    return ((HAL_GetTick() - last_valid_frame_tick) <= PI_USB_LINK_TIMEOUT_MS) ? 1U : 0U;
}

void pi_usb_receive_bytes(const uint8_t *data, uint32_t length)
{
    uint32_t i;
    uint16_t next;

    for (i = 0U; i < length; ++i)
    {
        next = (uint16_t)((rx_write + 1U) & (PI_RX_BUFFER_SIZE - 1U));
        if (next == rx_read)
        {
            break;
        }
        rx_ring[rx_write] = data[i];
        rx_write = next;
    }
}

void pi_usb_process(void)
{
    uint16_t count;
    uint16_t total;
    uint8_t length;
    uint16_t i;

    for (;;)
    {
        count = ring_count();
        if (count < 2U)
        {
            break;
        }
        if (ring_peek(0U) != MCU_PROTOCOL_FRAME_HEAD_1 ||
            ring_peek(1U) != MCU_PROTOCOL_FRAME_HEAD_2)
        {
            ring_drop(1U);
            continue;
        }
        if (count < 4U)
        {
            break;
        }
        length = ring_peek(3U); //获取数据长度
        total = (uint16_t)length + 6U; //总长度 = 帧头2字节 + 命令1字节 + 长度1字节 + 数据长度 + CRC2字节
        if (count < total)
        {
            break;
        }
        for (i = 0U; i < total; ++i)
        {
            frame[i] = ring_peek(i);
        }
        ring_drop(total);
        if (mcu_protocol_validate_frame(frame, total) == 0U)
        {
            continue;//下一轮
        }
        last_valid_frame_tick = HAL_GetTick();
        valid_frame_seen = 1U;
        if (frame[2] >= 0x20U && frame[2] <= 0x71U) {
            app_mcu_protocol_process_request(frame[2], &frame[4], length);
        } else {
            execute_command(frame[2], length, &frame[4]);//旧版cmd
        }
    }

    app_mcu_protocol_telemetry_update();
    tx_queue_process();
}

#include "pi_usb.h"
#include "usbd_cdc_if.h"
#include "dm_motor_ctrl.h"
#include "app_laser.h"

#define PI_FRAME_HEAD_1 0xA5U
#define PI_FRAME_HEAD_2 0x5AU
#define PI_RX_BUFFER_SIZE 512U

static uint8_t rx_ring[PI_RX_BUFFER_SIZE];
static volatile uint16_t rx_write;
static volatile uint16_t rx_read;
static uint8_t frame[261];
static uint32_t last_valid_frame_tick;
static uint8_t valid_frame_seen;

#define PI_USB_LINK_TIMEOUT_MS 1000U

static uint16_t crc16_ccitt_false(const uint8_t *data, uint16_t length)
{
    uint16_t crc = 0xFFFFU;
    uint16_t i;
    uint8_t bit;

    for (i = 0U; i < length; ++i)
    {
        crc ^= (uint16_t)data[i] << 8;
        for (bit = 0U; bit < 8U; ++bit)
        {
            crc = (crc & 0x8000U) ?
                (uint16_t)((crc << 1) ^ 0x1021U) :
                (uint16_t)(crc << 1);
        }
    }
    return crc;
}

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

static void send_ack(uint8_t request_cmd, uint8_t result)//A5 5A | CMD | LEN | DATA | CRC低字节 CRC高字节
{
    static uint8_t tx[8];
    uint16_t crc;

    tx[0] = PI_FRAME_HEAD_1;
    tx[1] = PI_FRAME_HEAD_2;
    tx[2] = PI_USB_CMD_ACK;
    tx[3] = 2U;
    tx[4] = request_cmd;
    tx[5] = result;
    crc = crc16_ccitt_false(&tx[2], 4U);
    tx[6] = (uint8_t)crc;
    tx[7] = (uint8_t)(crc >> 8);
    (void)CDC_Transmit_HS(tx, sizeof(tx));
}

static void send_feedback(void)
{
    uint8_t tx[42];
    uint16_t crc;
    uint16_t distance;
    int16_t torque;
    uint8_t i;
    uint16_t offset = 4U;

    tx[0] = PI_FRAME_HEAD_1;
    tx[1] = PI_FRAME_HEAD_2;
    tx[2] = PI_USB_CMD_GET_FEEDBACK;
    tx[3] = 36U;

    for (i = 0U; i < (uint8_t)num; ++i)
    {
        torque = (int16_t)(motor[i].para.tor * 100.0f);
        tx[offset++] = (uint8_t)torque;
        tx[offset++] = (uint8_t)((uint16_t)torque >> 8);
    }

    distance = lidar_get_distance(0U);
    tx[offset++] = (uint8_t)distance;
    tx[offset++] = (uint8_t)(distance >> 8);

    crc = crc16_ccitt_false(&tx[2], 38U);
    tx[40] = (uint8_t)crc;
    tx[41] = (uint8_t)(crc >> 8);
    (void)CDC_Transmit_HS(tx, sizeof(tx));
}

static void execute_command(uint8_t cmd, uint8_t length, const uint8_t *data)//00 成功 01 cmd不支持 02 len或data错误 
{
    uint8_t i;

    if (length != 0U)
    {
        send_ack(cmd, PI_USB_RESULT_BAD_DATA);
        return;
    }

    if (cmd == PI_USB_CMD_SET_VEL_1)
    {
        for (i = 0U; i < (uint8_t)num; ++i)
        {
            motor[i].ctrl.vel_set = 1.0f;
        }
        send_ack(cmd, PI_USB_RESULT_OK);
    }
    else if (cmd == PI_USB_CMD_SET_VEL_0)
    {
        for (i = 0U; i < (uint8_t)num; ++i)
        {
            motor[i].ctrl.vel_set = 0.0f;
        }
        send_ack(cmd, PI_USB_RESULT_OK);
    }
    else if (cmd == PI_USB_CMD_GET_FEEDBACK)
    {
        send_feedback();
    }
    else
    {
        send_ack(cmd, PI_USB_RESULT_UNSUPPORTED);
    }
    (void)data;
}

void pi_usb_init(void)
{
    rx_write = 0U;
    rx_read = 0U;//缓冲区
    last_valid_frame_tick = 0U;
    valid_frame_seen = 0U;//检测连接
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
    uint16_t crc;
    uint16_t received_crc;
    uint8_t length;
    uint16_t i;

    for (;;)
    {
        count = ring_count();
        if (count < 2U)
        {
            return;
        }
        if (ring_peek(0U) != PI_FRAME_HEAD_1 || ring_peek(1U) != PI_FRAME_HEAD_2)
        {
            ring_drop(1U);
            continue;
        }
        if (count < 4U)
        {
            return;
        }
        length = ring_peek(3U); //获取数据长度
        total = (uint16_t)length + 6U; //总长度 = 帧头2字节 + 命令1字节 + 长度1字节 + 数据长度 + CRC2字节
        if (count < total)
        {
            return;
        }
        for (i = 0U; i < total; ++i)
        {
            frame[i] = ring_peek(i);
        }
        crc = crc16_ccitt_false(&frame[2], (uint16_t)length + 2U);
        received_crc = (uint16_t)frame[total - 2U] |
                       ((uint16_t)frame[total - 1U] << 8);
        ring_drop(total);
        if (crc != received_crc)
        {
            continue;//下一轮
        }
        last_valid_frame_tick = HAL_GetTick();
        valid_frame_seen = 1U;
        execute_command(frame[2], length, &frame[4]);
    }
}

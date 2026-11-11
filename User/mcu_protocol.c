#include "mcu_protocol.h"

static uint16_t crc16_ccitt_false(const uint8_t *data, uint16_t length)
{
    uint16_t crc = 0xFFFFU;
    uint16_t i;
    uint8_t bit;

    for (i = 0U; i < length; ++i) {
        crc ^= (uint16_t)data[i] << 8;
        for (bit = 0U; bit < 8U; ++bit) {
            crc = (crc & 0x8000U) ?
                (uint16_t)((crc << 1) ^ 0x1021U) :
                (uint16_t)(crc << 1);
        }
    }
    return crc;
}

uint16_t mcu_protocol_build_frame(
    uint8_t cmd,
    const uint8_t *data,
    uint8_t data_size,
    uint8_t *dst,
    uint16_t dst_size)
{
    uint16_t frame_size = (uint16_t)data_size + MCU_PROTOCOL_FRAME_OVERHEAD_SIZE;
    uint16_t crc;
    uint16_t i;

    if (dst == 0 || (data == 0 && data_size != 0U) || dst_size < frame_size) {
        return 0U;
    }

    dst[0] = MCU_PROTOCOL_FRAME_HEAD_1;
    dst[1] = MCU_PROTOCOL_FRAME_HEAD_2;
    dst[2] = cmd;
    dst[3] = data_size;
    for (i = 0U; i < data_size; ++i) {
        dst[4U + i] = data[i];
    }

    crc = crc16_ccitt_false(&dst[2], (uint16_t)data_size + 2U);
    dst[frame_size - 2U] = (uint8_t)crc;
    dst[frame_size - 1U] = (uint8_t)(crc >> 8);
    return frame_size;
}

uint8_t mcu_protocol_validate_frame(const uint8_t *frame, uint16_t frame_size)
{
    uint16_t expected_size;
    uint16_t crc;
    uint16_t received_crc;

    if (frame == 0 || frame_size < MCU_PROTOCOL_FRAME_OVERHEAD_SIZE ||
        frame[0] != MCU_PROTOCOL_FRAME_HEAD_1 || frame[1] != MCU_PROTOCOL_FRAME_HEAD_2) {
        return 0U;
    }

    expected_size = (uint16_t)frame[3] + MCU_PROTOCOL_FRAME_OVERHEAD_SIZE;
    if (frame_size != expected_size) {
        return 0U;
    }

    crc = crc16_ccitt_false(&frame[2], (uint16_t)frame[3] + 2U);
    received_crc = (uint16_t)frame[frame_size - 2U] |
                   ((uint16_t)frame[frame_size - 1U] << 8);
    return (crc == received_crc) ? 1U : 0U;
}

void mcu_protocol_write_u16_le(uint8_t *dst, uint16_t value)
{
    dst[0] = (uint8_t)value;
    dst[1] = (uint8_t)(value >> 8);
}

void mcu_protocol_write_u32_le(uint8_t *dst, uint32_t value)
{
    dst[0] = (uint8_t)value;
    dst[1] = (uint8_t)(value >> 8);
    dst[2] = (uint8_t)(value >> 16);
    dst[3] = (uint8_t)(value >> 24);
}

uint16_t mcu_protocol_read_u16_le(const uint8_t *src)
{
    return (uint16_t)src[0] | ((uint16_t)src[1] << 8);
}

uint32_t mcu_protocol_read_u32_le(const uint8_t *src)
{
    return (uint32_t)src[0] |
           ((uint32_t)src[1] << 8) |
           ((uint32_t)src[2] << 16) |
           ((uint32_t)src[3] << 24);
}

void mcu_protocol_write_u64_le(uint8_t *dst, uint64_t value)
{
    uint8_t i;

    for (i = 0U; i < 8U; ++i) {
        dst[i] = (uint8_t)(value >> (8U * i));
    }
}

uint64_t mcu_protocol_read_u64_le(const uint8_t *src)
{
    uint64_t value = 0U;
    uint8_t i;

    for (i = 0U; i < 8U; ++i) {
        value |= (uint64_t)src[i] << (8U * i);
    }
    return value;
}

uint8_t mcu_protocol_encode_request_header(
    uint8_t *dst,
    uint16_t dst_size,
    const mcu_protocol_request_header_t *header)
{
    if (dst == 0 || header == 0 || dst_size < MCU_PROTOCOL_REQUEST_HEADER_SIZE) {
        return 0U;
    }

    dst[0] = MCU_PROTOCOL_VERSION;
    mcu_protocol_write_u32_le(&dst[MCU_PROTOCOL_REQUEST_ID_OFFSET], header->request_id);
    mcu_protocol_write_u64_le(&dst[MCU_PROTOCOL_HOST_SESSION_ID_OFFSET], header->host_session_id);
    mcu_protocol_write_u64_le(&dst[MCU_PROTOCOL_BOOT_ID_OFFSET], header->boot_id);
    mcu_protocol_write_u64_le(&dst[MCU_PROTOCOL_COMMAND_ID_OFFSET], header->command_id);
    return 1U;
}

uint8_t mcu_protocol_decode_request_header(
    const uint8_t *src,
    uint16_t src_size,
    mcu_protocol_request_header_t *header)
{
    mcu_protocol_request_header_t decoded;

    if (src == 0 || header == 0 || src_size < MCU_PROTOCOL_REQUEST_HEADER_SIZE ||
        src[0] != MCU_PROTOCOL_VERSION) {
        return 0U;
    }

    decoded.request_id = mcu_protocol_read_u32_le(&src[MCU_PROTOCOL_REQUEST_ID_OFFSET]);
    decoded.host_session_id = mcu_protocol_read_u64_le(&src[MCU_PROTOCOL_HOST_SESSION_ID_OFFSET]);
    decoded.boot_id = mcu_protocol_read_u64_le(&src[MCU_PROTOCOL_BOOT_ID_OFFSET]);
    decoded.command_id = mcu_protocol_read_u64_le(&src[MCU_PROTOCOL_COMMAND_ID_OFFSET]);
    *header = decoded;
    return 1U;
}

#ifndef MCU_PROTOCOL_H
#define MCU_PROTOCOL_H

#include <stdint.h>

#define MCU_PROTOCOL_FRAME_HEAD_1              0xA5U
#define MCU_PROTOCOL_FRAME_HEAD_2              0x5AU
#define MCU_PROTOCOL_FRAME_OVERHEAD_SIZE      6U
#define MCU_PROTOCOL_MAX_DATA_SIZE            255U
#define MCU_PROTOCOL_MAX_FRAME_SIZE            261U

#define MCU_PROTOCOL_VERSION                  0x01U      //版本字节 固定为0x01
#define MCU_PROTOCOL_REQUEST_HEADER_SIZE      29U
#define MCU_PROTOCOL_REQUEST_ID_OFFSET        1U
#define MCU_PROTOCOL_HOST_SESSION_ID_OFFSET    5U
#define MCU_PROTOCOL_BOOT_ID_OFFSET            13U
#define MCU_PROTOCOL_COMMAND_ID_OFFSET         21U

void mcu_protocol_write_u16_le(uint8_t *dst, uint16_t value);
void mcu_protocol_write_u32_le(uint8_t *dst, uint32_t value);
void mcu_protocol_write_u64_le(uint8_t *dst, uint64_t value);
uint16_t mcu_protocol_read_u16_le(const uint8_t *src);
uint32_t mcu_protocol_read_u32_le(const uint8_t *src);
uint64_t mcu_protocol_read_u64_le(const uint8_t *src);

typedef struct {
    uint32_t request_id;
    uint64_t host_session_id;
    uint64_t boot_id;
    uint64_t command_id;
} mcu_protocol_request_header_t;

/* Builds a complete frame and returns its byte length, or 0 on invalid input. */
uint16_t mcu_protocol_build_frame(
    uint8_t cmd,
    const uint8_t *data,
    uint8_t data_size,
    uint8_t *dst,
    uint16_t dst_size);

/* Validates the frame header, exact declared length, and CRC. */
uint8_t mcu_protocol_validate_frame(const uint8_t *frame, uint16_t frame_size);

/* Returns 1 on success and 0 for invalid pointers or insufficient buffer size. */
uint8_t mcu_protocol_encode_request_header(
    uint8_t *dst,
    uint16_t dst_size,
    const mcu_protocol_request_header_t *header);

/* Decodes the first 29 bytes and rejects protocol versions other than 3. */
uint8_t mcu_protocol_decode_request_header(
    const uint8_t *src,
    uint16_t src_size,
    mcu_protocol_request_header_t *header);

#endif

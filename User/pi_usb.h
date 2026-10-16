#ifndef PI_USB_H
#define PI_USB_H

#include <stdint.h>

/* MCU <-> Raspberry Pi protocol command definitions. */
#define PI_USB_CMD_RESERVED_01    0x01U
#define PI_USB_CMD_RESERVED_02    0x02U
#define PI_USB_CMD_SET_VEL_1      0x10U
#define PI_USB_CMD_SET_VEL_0      0x11U
#define PI_USB_CMD_GET_FEEDBACK   0x13U
#define PI_USB_CMD_ACK            0x7FU

#define PI_USB_RESULT_OK          0x00U
#define PI_USB_RESULT_UNSUPPORTED 0x01U
#define PI_USB_RESULT_BAD_DATA    0x02U

void pi_usb_init(void);
void pi_usb_receive_bytes(const uint8_t *data, uint32_t length);
void pi_usb_process(void);
uint8_t pi_usb_link_alive(void);

#endif

#ifndef APP_MCU_PROTOCOL_H
#define APP_MCU_PROTOCOL_H

#include <stdint.h>

void app_mcu_protocol_process_request(uint8_t cmd, const uint8_t *data, uint8_t data_size);
void app_mcu_protocol_update(void);
void app_mcu_protocol_allow_motion(uint8_t allowed);
void app_mcu_protocol_telemetry_update(void);

#endif

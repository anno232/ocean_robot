#include "app_mcu_protocol.h"
#include "main.h"
#include "mcu_protocol.h"
#include "pi_usb.h"
#include "robot_action.h"
#include <string.h>

#define MCU_TEST_BOOT_ID 0x99ULL
#define MCU_ACTION_RECEIPT_SIZE 43U
#define MCU_REQUEST_RESULT_SIZE 36U
#define MCU_TELEMETRY_HEADER_SIZE 25U
#define MCU_DESCRIPTOR_CHUNK_MAX 217U
#define MCU_REASON_OK 0U
#define MCU_REASON_UNSUPPORTED 1U
#define MCU_REASON_BAD_REQUEST 2U
#define MCU_REASON_BOOT_MISMATCH 11U
#define MCU_REASON_NOT_FOUND 14U
#define MCU_REASON_PERIOD_INVALID 16U
#define MCU_REASON_BUSY 3U
#define MCU_REASON_GRIP_TIMEOUT 9U
#define MCU_REASON_RESULT_EXPIRED 12U
#define MCU_REASON_DUPLICATE_MISMATCH 13U
#define MCU_ACTION_RECORD_CAPACITY 65U
#define MCU_ACTION_MIN_RETAIN_MS 600000U
#define MCU_ACTION_TIMEOUT_MS 5000U

typedef struct {
    uint8_t valid;
    uint8_t action_cmd;
    uint8_t station_id;
    uint8_t phase_code;
    uint8_t state;
    uint8_t execution_started;
    uint8_t active;
    uint16_t reason_code;
    uint32_t request_id;
    uint32_t started_tick;
    uint32_t terminal_tick;
    uint64_t host_session_id;
    uint64_t command_id;
    uint64_t event_time_ns;
} mcu_action_record_t;

static uint64_t snapshot_sequence;
static uint32_t last_heartbeat_tick;
static uint8_t heartbeat_seen;
static mcu_action_record_t action_records[MCU_ACTION_RECORD_CAPACITY];
static int16_t active_action_index = -1;
static uint8_t next_action_record;
static uint64_t current_action_session;
static uint64_t highest_action_id;


static const char device_description_part1[] =
    "{\"protocol\":\"mcu-v0.3\",\"device_id\":\"CtrBoard\",\"firmware_version\":\"unknown\",\"boot_id\":\"0000000000000099\",\"time_unit\":\"ns\",\"axes\":["
    "{\"axis_id\":1,\"joint_name\":\"slide001_joint\",\"motor_id\":null,\"kind\":\"linear\",\"positive_direction\":null,\"zero_reference\":null,\"minimum\":null,\"maximum\":null,\"position_tolerance\":null,\"maximum_speed\":null,\"position_source\":null,\"homing_supported\":null},"
    "{\"axis_id\":2,\"joint_name\":\"slide002x\",\"motor_id\":null,\"kind\":\"linear\",\"positive_direction\":null,\"zero_reference\":null,\"minimum\":null,\"maximum\":null,\"position_tolerance\":null,\"maximum_speed\":null,\"position_source\":null,\"homing_supported\":null},"
    "{\"axis_id\":3,\"joint_name\":\"slide002z\",\"motor_id\":null,\"kind\":\"linear\",\"positive_direction\":null,\"zero_reference\":null,\"minimum\":null,\"maximum\":null,\"position_tolerance\":null,\"maximum_speed\":null,\"position_source\":null,\"homing_supported\":null},"
    "{\"axis_id\":4,\"joint_name\":\"slide003x_joint\",\"motor_id\":null,\"kind\":\"linear\",\"positive_direction\":null,\"zero_reference\":null,\"minimum\":null,\"maximum\":null,\"position_tolerance\":null,\"maximum_speed\":null,\"position_source\":null,\"homing_supported\":null},"
    "{\"axis_id\":5,\"joint_name\":\"slide003z\",\"motor_id\":null,\"kind\":\"linear\",\"positive_direction\":null,\"zero_reference\":null,\"minimum\":null,\"maximum\":null,\"position_tolerance\":null,\"maximum_speed\":null,\"position_source\":null,\"homing_supported\":null},";

static const char device_description_part2[] =
    "{\"axis_id\":6,\"joint_name\":\"slide001wrist_joint\",\"motor_id\":null,\"kind\":\"angular\",\"positive_direction\":null,\"zero_reference\":null,\"minimum\":null,\"maximum\":null,\"position_tolerance\":null,\"maximum_speed\":null,\"position_source\":null,\"homing_supported\":null},"
    "{\"axis_id\":7,\"joint_name\":\"slide002wrist_joint\",\"motor_id\":null,\"kind\":\"angular\",\"positive_direction\":null,\"zero_reference\":null,\"minimum\":null,\"maximum\":null,\"position_tolerance\":null,\"maximum_speed\":null,\"position_source\":null,\"homing_supported\":null},"
    "{\"axis_id\":8,\"joint_name\":\"slide003wrist_joint\",\"motor_id\":null,\"kind\":\"angular\",\"positive_direction\":null,\"zero_reference\":null,\"minimum\":null,\"maximum\":null,\"position_tolerance\":null,\"maximum_speed\":null,\"position_source\":null,\"homing_supported\":null}],"
    "\"grip_detector\":{\"source\":\"G003 dual DM motor torque feedback\",\"sample_period_us\":5000,\"confirmation_time_us\":100000,\"valid_meaning\":\"both motor torques remain at least 1.0 Nm for 100 ms\"},"
    "\"scan_wrist_angles_rad\":[{\"station_id\":1,\"angle\":null},{\"station_id\":2,\"angle\":null},{\"station_id\":3,\"angle\":null}],"
    "\"lasers\":[{\"channel_id\":1,\"channel\":\"front_down\",\"mount_frame\":null,\"origin_m\":null,\"direction\":null,\"minimum_range_m\":null,\"maximum_range_m\":null,\"calibration_id\":null},"
    "{\"channel_id\":2,\"channel\":\"front_horizontal\",\"mount_frame\":null,\"origin_m\":null,\"direction\":null,\"minimum_range_m\":null,\"maximum_range_m\":null,\"calibration_id\":null},"
    "{\"channel_id\":3,\"channel\":\"rear_down\",\"mount_frame\":null,\"origin_m\":null,\"direction\":null,\"minimum_range_m\":null,\"maximum_range_m\":null,\"calibration_id\":null},"
    "{\"channel_id\":4,\"channel\":\"rear_horizontal\",\"mount_frame\":null,\"origin_m\":null,\"direction\":null,\"minimum_range_m\":null,\"maximum_range_m\":null,\"calibration_id\":null}],"
    "\"telemetry\":{\"minimum_period_us\":null,\"maximum_period_us\":null,\"default_period_us\":0,\"maximum_sample_skew_ns\":null,\"request_timeout_ms\":null,\"partial_timeout_ms\":null,\"heartbeat_period_us\":null},"
    "\"disconnect_policy\":null,\"motion_profile\":null,\"position_derivation\":[],\"result_retention\":{\"minimum_terminal_records\":64,\"minimum_retention_s\":600},\"active_action\":null}";

static uint64_t protocol_time_ns(void)
{
    static uint32_t previous_tick;
    static uint64_t elapsed_ms;
    uint32_t now = HAL_GetTick();

    elapsed_ms += (uint32_t)(now - previous_tick);
    previous_tick = now;
    return elapsed_ms * 1000000ULL;
}

static uint8_t build_common_header(
    uint8_t *data,
    uint32_t request_id,
    uint64_t host_session_id,
    uint64_t command_id)
{
    mcu_protocol_request_header_t header;

    header.request_id = request_id;
    header.host_session_id = host_session_id;
    header.boot_id = MCU_TEST_BOOT_ID;
    header.command_id = command_id;
    return mcu_protocol_encode_request_header(data, MCU_PROTOCOL_REQUEST_HEADER_SIZE, &header);
}

static void send_request_result(
    uint8_t request_cmd,
    const mcu_protocol_request_header_t *request,
    uint16_t reason_code,
    uint32_t value)
{
    uint8_t data[MCU_REQUEST_RESULT_SIZE] = {0U};

    if (build_common_header(data, request->request_id, request->host_session_id, 0U) == 0U) {
        return;
    }
    data[29] = request_cmd;
    mcu_protocol_write_u16_le(&data[30], reason_code);
    mcu_protocol_write_u32_le(&data[32], value);
    (void)pi_usb_send_frame(0x71U, data, sizeof(data));
}

static void send_action_failure(
    uint8_t action_cmd,
    uint8_t phase_code,
    const mcu_protocol_request_header_t *request,
    uint16_t reason_code)
{
    uint8_t data[MCU_ACTION_RECEIPT_SIZE] = {0U};

    if (build_common_header(
            data, request->request_id, request->host_session_id, request->command_id) == 0U) {
        return;
    }
    mcu_protocol_write_u64_le(&data[29], protocol_time_ns());
    data[37] = action_cmd;
    data[38] = phase_code;
    data[39] = 4U;
    mcu_protocol_write_u16_le(&data[40], reason_code);
    data[42] = 0U;
    (void)pi_usb_send_frame(0x70U, data, sizeof(data));
}

static void send_action_record(const mcu_action_record_t *record, uint32_t request_id)
{
    uint8_t data[MCU_ACTION_RECEIPT_SIZE] = {0U};

    if (build_common_header(data, request_id, record->host_session_id, record->command_id) == 0U) return;
    mcu_protocol_write_u64_le(&data[29], record->event_time_ns);
    data[37] = record->action_cmd;
    data[38] = record->phase_code;
    data[39] = record->state;
    mcu_protocol_write_u16_le(&data[40], record->reason_code);
    data[42] = record->execution_started;
    (void)pi_usb_send_frame(0x70U, data, sizeof(data));
}

static int16_t find_action_record(uint64_t host_session_id, uint64_t command_id)
{
    uint8_t i;
    for (i = 0U; i < MCU_ACTION_RECORD_CAPACITY; ++i) {
        if (action_records[i].valid != 0U &&
            action_records[i].host_session_id == host_session_id &&
            action_records[i].command_id == command_id) return (int16_t)i;
    }
    return -1;
}

static int16_t allocate_action_record(void)
{
    uint8_t i;
    uint8_t terminal_count = 0U;
    int16_t oldest_index = -1;
    uint32_t oldest_tick = 0U;
    for (i = 0U; i < MCU_ACTION_RECORD_CAPACITY; ++i) {
        uint8_t index = (uint8_t)((next_action_record + i) % MCU_ACTION_RECORD_CAPACITY);
        if (action_records[index].valid == 0U) {
            next_action_record = (uint8_t)((index + 1U) % MCU_ACTION_RECORD_CAPACITY);
            return (int16_t)index;
        }
        if (action_records[index].active == 0U) {
            ++terminal_count;
            if (oldest_index < 0 ||
                (int32_t)(action_records[index].terminal_tick - oldest_tick) < 0) {
                oldest_index = (int16_t)index;
                oldest_tick = action_records[index].terminal_tick;
            }
        }
    }
    if (terminal_count > MCU_ACTION_RECORD_CAPACITY - 1U && oldest_index >= 0 &&
        (uint32_t)(HAL_GetTick() - oldest_tick) >= MCU_ACTION_MIN_RETAIN_MS) {
        next_action_record = (uint8_t)(((uint8_t)oldest_index + 1U) % MCU_ACTION_RECORD_CAPACITY);
        return oldest_index;
    }
    return -1;
}

static void send_action_state_failure(
    uint8_t cmd,
    uint8_t phase,
    const mcu_protocol_request_header_t *request,
    uint16_t reason_code,
    uint8_t execution_started)
{
    uint8_t data[MCU_ACTION_RECEIPT_SIZE] = {0U};
    if (build_common_header(data, request->request_id, request->host_session_id, request->command_id) == 0U) return;
    mcu_protocol_write_u64_le(&data[29], protocol_time_ns());
    data[37] = cmd;
    data[38] = phase;
    data[39] = 4U;
    mcu_protocol_write_u16_le(&data[40], reason_code);
    data[42] = execution_started;
    (void)pi_usb_send_frame(0x70U, data, sizeof(data));
}

static void send_device_description(const mcu_protocol_request_header_t *request)
{
    uint32_t part1_bytes = (uint32_t)strlen(device_description_part1);
    uint32_t part2_bytes = (uint32_t)strlen(device_description_part2);
    uint32_t total_bytes = part1_bytes + part2_bytes;
    uint32_t offset = 0U;
    uint8_t data[MCU_PROTOCOL_MAX_DATA_SIZE];

    while (offset < total_bytes) {
        uint8_t chunk_size = (uint8_t)((total_bytes - offset > MCU_DESCRIPTOR_CHUNK_MAX) ?
            MCU_DESCRIPTOR_CHUNK_MAX : (total_bytes - offset));
        uint8_t data_size = (uint8_t)(38U + chunk_size);

        (void)memset(data, 0, data_size);
        if (build_common_header(data, request->request_id, request->host_session_id, 0U) == 0U) {
            return;
        }
        mcu_protocol_write_u32_le(&data[29], total_bytes);
        mcu_protocol_write_u32_le(&data[33], offset);
        data[37] = chunk_size;
        for (uint8_t i = 0U; i < chunk_size; ++i) {
            uint32_t description_offset = offset + i;
            data[38U + i] = (uint8_t)(description_offset < part1_bytes ?
                device_description_part1[description_offset] :
                device_description_part2[description_offset - part1_bytes]);
        }
        if (pi_usb_send_frame(0x21U, data, data_size) == 0U) {
            return;
        }
        offset += chunk_size;
    }
}

static void fill_telemetry_header(uint8_t *data, uint64_t sequence, uint64_t sample_time_ns)
{
    data[0] = MCU_PROTOCOL_VERSION;
    mcu_protocol_write_u64_le(&data[1], MCU_TEST_BOOT_ID);
    mcu_protocol_write_u64_le(&data[9], sequence);
    mcu_protocol_write_u64_le(&data[17], sample_time_ns);
}




static uint8_t send_snapshot(const mcu_protocol_request_header_t *request)
{
    uint8_t data[250];
    uint64_t sequence = ++snapshot_sequence;
    uint64_t sample_time_ns = protocol_time_ns();
    uint8_t first_axis;
    uint8_t count;
    uint8_t i;
    uint16_t offset;
    uint8_t frame_count = 0U;
    uint8_t footer[49] = {0U};

    for (first_axis = 1U; first_axis <= 8U; first_axis = (uint8_t)(first_axis + count)) {
        count = (uint8_t)((9U - first_axis > 8U) ? 8U : 9U - first_axis);
        (void)memset(data, 0, sizeof(data));
        fill_telemetry_header(data, sequence, sample_time_ns);
        data[25] = count;
        offset = 26U;
        for (i = 0U; i < count; ++i) {
            data[offset] = (uint8_t)(first_axis + i);
            offset = (uint16_t)(offset + 28U);
        }
        if (pi_usb_send_frame(0x60U, data, (uint8_t)(26U + 28U * count)) == 0U) {
            return 0U;
        }
        ++frame_count;
    }

    (void)memset(data, 0, 110U);
    fill_telemetry_header(data, sequence, sample_time_ns);
    data[25] = 3U;
    for (i = 0U; i < 3U; ++i) {
        data[26U + 28U * i] = (uint8_t)(i + 1U);
        data[29U + 28U * i] = 2U;
    }
    if (pi_usb_send_frame(0x61U, data, 110U) == 0U) return 0U;
    ++frame_count;

    (void)memset(data, 0, 130U);
    fill_telemetry_header(data, sequence, sample_time_ns);
    data[25] = 4U;
    for (i = 0U; i < 4U; ++i) {
        data[26U + 26U * i] = (uint8_t)(i + 1U);
        data[27U + 26U * i] = 3U;
    }
    if (pi_usb_send_frame(0x62U, data, 130U) == 0U) return 0U;
    ++frame_count;

    (void)memset(data, 0, 106U);
    fill_telemetry_header(data, sequence, sample_time_ns);
    data[25] = 4U;
    for (i = 0U; i < 4U; ++i) data[26U + 20U * i] = i;
    if (pi_usb_send_frame(0x63U, data, 106U) == 0U) return 0U;
    ++frame_count;

    (void)memset(data, 0, 29U);
    fill_telemetry_header(data, sequence, sample_time_ns);
    data[25] = 1U;
    data[26] = 0U;
    data[27] = (heartbeat_seen != 0U &&
        (uint32_t)(HAL_GetTick() - last_heartbeat_tick) <= 1000U) ? 1U : 2U;
    if (pi_usb_send_frame(0x64U, data, 29U) == 0U) return 0U;
    ++frame_count;

    (void)memset(data, 0, 53U);
    fill_telemetry_header(data, sequence, sample_time_ns);
    data[43] = 1U;
    if (pi_usb_send_frame(0x65U, data, 53U) == 0U) return 0U;
    ++frame_count;

    if (build_common_header(footer, request->request_id, request->host_session_id, 0U) == 0U) {
        return 0U;
    }
    mcu_protocol_write_u64_le(&footer[29], sequence);
    mcu_protocol_write_u64_le(&footer[37], sample_time_ns);
    mcu_protocol_write_u16_le(&footer[45], frame_count);
    mcu_protocol_write_u16_le(&footer[47], 0x003FU);
    return pi_usb_send_frame(0x6FU, footer, sizeof(footer));
}

static uint16_t expected_action_size(uint8_t cmd, const uint8_t *data, uint8_t data_size)
{
    if (cmd == 0x30U) {
        uint8_t phase;
        if (data_size < 31U) return 0U;
        phase = data[30];
        if (phase == 1U || phase == 6U) return 31U;
        if (phase == 2U || phase == 3U || phase == 5U) return 35U;
        if (phase == 4U) return 35U;
        return 0U;
    }
    if (cmd == 0x31U || cmd == 0x32U) return 33U;
    if (cmd == 0x33U || cmd == 0x37U) return 45U;
    if (cmd == 0x34U) return 30U;
    if (cmd == 0x35U) return 34U;
    if (cmd == 0x36U) return 31U;
    return 0U;
}

static uint8_t valid_action_parameters(uint8_t cmd, const uint8_t *data, uint8_t data_size)
{
    uint8_t axis_id;

    if (cmd == 0x30U) {
        if (data[29] < 1U || data[29] > 3U) return 0U;
        return 1U;
    }
    if (cmd == 0x34U || cmd == 0x35U || cmd == 0x36U) {
        axis_id = data[29];
        if (axis_id < 1U || axis_id > 8U) return 0U;
        if (cmd == 0x36U && data[30] > 1U) return 0U;
    }
    if ((cmd == 0x37U || cmd == 0x33U) &&
        (mcu_protocol_read_u64_le(&data[29]) == 0U ||
         mcu_protocol_read_u64_le(&data[37]) == 0U)) return 0U;
    (void)data_size;
    return 1U;
}

static void process_action_request(
    uint8_t cmd,
    const uint8_t *data,
    uint8_t data_size,
    const mcu_protocol_request_header_t *request)
{
    uint8_t phase = (cmd == 0x30U && data_size > 30U) ? data[30] :
        (cmd == 0x31U ? 7U : cmd == 0x32U ? 8U : cmd == 0x33U ? 9U :
         cmd == 0x34U ? 10U : cmd == 0x35U ? 11U : cmd == 0x36U ? 12U : 0U);
    uint16_t expected = expected_action_size(cmd, data, data_size);
    int16_t record_index;
    int16_t slot;
    uint16_t reason = MCU_REASON_UNSUPPORTED;

    if (request->host_session_id == 0U || request->command_id == 0U) {
        send_request_result(cmd, request, MCU_REASON_BAD_REQUEST, 0U);
        return;
    }
    if (expected == 0U || expected != data_size ||
        valid_action_parameters(cmd, data, data_size) == 0U) {
        reason = MCU_REASON_BAD_REQUEST;
    } else if (cmd == 0x33U) {
        reason = MCU_REASON_NOT_FOUND;
    }
    if (reason != MCU_REASON_UNSUPPORTED) {
        send_action_failure(cmd, phase, request, reason);
        return;
    }
    record_index = find_action_record(request->host_session_id, request->command_id);
    if (record_index >= 0) {
        const mcu_action_record_t *old = &action_records[record_index];
        if (old->action_cmd != cmd || old->station_id != data[29] || old->phase_code != phase) {
            send_action_state_failure(cmd, phase, request, MCU_REASON_DUPLICATE_MISMATCH, 0U);
        } else {
            send_action_record(old, request->request_id);
        }
        return;
    }

    if (cmd != 0x30U || phase != 6U || data[29] != 3U) {
        send_action_failure(cmd, phase, request, MCU_REASON_UNSUPPORTED);
        return;
    }

    if (active_action_index >= 0) {
        send_action_state_failure(cmd, phase, request, MCU_REASON_BUSY, 0U);
        return;
    }
    if (current_action_session != request->host_session_id) {
        current_action_session = request->host_session_id;
        highest_action_id = 0U;
    }
    if (request->command_id <= highest_action_id) {
        send_action_state_failure(cmd, phase, request, MCU_REASON_RESULT_EXPIRED, 0U);
        return;
    }
    slot = allocate_action_record();
    if (slot < 0) {
        send_action_state_failure(cmd, phase, request, MCU_REASON_UNSUPPORTED, 0U);
        return;
    }
    (void)memset(&action_records[slot], 0, sizeof(action_records[slot]));
    action_records[slot].valid = 1U;
    action_records[slot].action_cmd = cmd;
    action_records[slot].active = 1U;
    action_records[slot].station_id = data[29];
    action_records[slot].phase_code = phase;
    action_records[slot].state = 1U;
    action_records[slot].request_id = request->request_id;
    action_records[slot].host_session_id = request->host_session_id;
    action_records[slot].command_id = request->command_id;
    action_records[slot].event_time_ns = protocol_time_ns();
    active_action_index = slot;
    highest_action_id = request->command_id;
    send_action_record(&action_records[slot], request->request_id);
}

static void process_action_query(
    const uint8_t *data,
    uint8_t data_size,
    const mcu_protocol_request_header_t *request)
{
    int16_t index;
    uint64_t target_session;
    uint64_t target_command;

    if (data_size != 45U || request->host_session_id == 0U || request->command_id != 0U) {
        send_request_result(0x37U, request, MCU_REASON_BAD_REQUEST, 0U);
        return;
    }
    target_session = mcu_protocol_read_u64_le(&data[29]);
    target_command = mcu_protocol_read_u64_le(&data[37]);
    if (target_session == 0U || target_command == 0U) {
        send_request_result(0x37U, request, MCU_REASON_BAD_REQUEST, 0U);
        return;
    }
    index = find_action_record(target_session, target_command);
    if (index < 0) {
        send_request_result(0x37U, request, MCU_REASON_NOT_FOUND, 0U);
        return;
    }
    send_action_record(&action_records[index], request->request_id);
}

void app_mcu_protocol_update(void)
{
    mcu_action_record_t *record;
    uint32_t elapsed;
    uint8_t action_status;

    if (active_action_index < 0) return;
    record = &action_records[active_action_index];
    if (record->execution_started == 0U) {
        if (robot_action_gripper_start(record->station_id, record->phase_code) == 0U) {
            record->state = 4U;
            record->reason_code = MCU_REASON_UNSUPPORTED;
            record->active = 0U;
            record->terminal_tick = HAL_GetTick();
            record->event_time_ns = protocol_time_ns();
            active_action_index = -1;
            send_action_record(record, 0U);
            return;
        }
        record->execution_started = 1U;
        record->state = 2U;
        record->started_tick = HAL_GetTick();
        record->event_time_ns = protocol_time_ns();
        send_action_record(record, 0U);
        return;
    }

    elapsed = (uint32_t)(HAL_GetTick() - record->started_tick);
    action_status = robot_action_gripper_poll(record->station_id);
    if (action_status == 1U) {
        record->state = 3U;
        record->reason_code = MCU_REASON_OK;
        record->active = 0U;
        record->terminal_tick = HAL_GetTick();
        record->event_time_ns = protocol_time_ns();
        active_action_index = -1;
        send_action_record(record, 0U);
    } else if (elapsed >= MCU_ACTION_TIMEOUT_MS) {
        record->state = 4U;
        record->reason_code = MCU_REASON_GRIP_TIMEOUT;
        record->active = 0U;
        record->terminal_tick = HAL_GetTick();
        record->event_time_ns = protocol_time_ns();
        active_action_index = -1;
        gripper_stop(&station_g003.gripper);
        send_action_record(record, 0U);
    }
}

void app_mcu_protocol_process_request(uint8_t cmd, const uint8_t *data, uint8_t data_size)
{
    mcu_protocol_request_header_t request;
    uint32_t period_us;

    if (data == 0 || mcu_protocol_decode_request_header(data, data_size, &request) == 0U) {
        return;
    }

    if (cmd == 0x20U) {
        if (request.boot_id != 0U && request.boot_id != MCU_TEST_BOOT_ID) {
            send_request_result(cmd, &request, MCU_REASON_BOOT_MISMATCH, 0U);
        } else if (data_size != 29U || request.command_id != 0U) {
            send_request_result(cmd, &request, MCU_REASON_BAD_REQUEST, 0U);
        } else {
            send_device_description(&request);
        }
        return;
    }

    if (request.boot_id != MCU_TEST_BOOT_ID) {
        if (cmd >= 0x30U && cmd <= 0x36U) {
            send_action_failure(cmd, 0U, &request, MCU_REASON_BOOT_MISMATCH);
        } else {
            send_request_result(cmd, &request, MCU_REASON_BOOT_MISMATCH, 0U);
        }
        return;
    }

    if (cmd == 0x22U) {
        if (data_size != 29U || request.command_id != 0U) {
            send_request_result(cmd, &request, MCU_REASON_BAD_REQUEST, 0U);
        } else if (send_snapshot(&request) == 0U) {
            send_request_result(cmd, &request, MCU_REASON_UNSUPPORTED, 0U);
        }
    } else if (cmd == 0x23U) {
        if (data_size != 33U || request.command_id != 0U) {
            send_request_result(cmd, &request, MCU_REASON_BAD_REQUEST, 0U);
        } else {
            period_us = mcu_protocol_read_u32_le(&data[29]);
            send_request_result(cmd, &request,
                (period_us == 0U) ? MCU_REASON_OK : MCU_REASON_PERIOD_INVALID, 0U);
        }
    } else if (cmd == 0x24U) {
        if (data_size != 29U || request.command_id != 0U) {
            send_request_result(cmd, &request, MCU_REASON_BAD_REQUEST, 0U);
        } else {
            heartbeat_seen = 1U;
            last_heartbeat_tick = HAL_GetTick();
            send_request_result(cmd, &request, MCU_REASON_OK, 0U);
        }
    } else if (cmd == 0x37U) {
        process_action_query(data, data_size, &request);
    } else if (cmd >= 0x30U && cmd <= 0x36U) {
        process_action_request(cmd, data, data_size, &request);
    } else {
        send_request_result(cmd, &request, MCU_REASON_UNSUPPORTED, 0U);
    }
}

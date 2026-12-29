#include "robot_action.h"
#include "dm_motor_ctrl.h"
#include "dm_motor_drv.h"
#include "bsp_dji.h"
#include "bsp_encoder.h"
#include "app_laser.h"
#include <math.h>

#define WRIST_HOME_TOLERANCE_RAD 0.02f
#define ENCODER_TIMEOUT_MS 300U  // 编码器每 100 ms 查询一次
#define GRIP_FEEDBACK_TIMEOUT_MS 50U // 任一侧反馈超时即中断力矩确认
#define LIFT_DRIVE_GAIN (-30.0f)     // 三组升降方向相同，单位 rpm/mm
#define LIFT_DRIVE_SPEED_LIMIT 800.0f // rpm
#define LIFT_MIN_POSITION_MM 20.0f  // 三组升降的最小目标位置，mm
#define LIFT_MAX_POSITION_MM 300.0f // 三组升降的最大目标位置，mm
#define G003_HORIZONTAL_DRIVE_GAIN (-30.0f) // G002 水平取相反符号
#define HORIZONTAL_DRIVE_SPEED_LIMIT 1.0f   // rad/s
#define LINEAR_POSITION_TOLERANCE_MM 3.0f
#define GRIPPER_CLOSE_SPEED_RAD_S 3.0f
#define GRIPPER_CLOSE_TORQUE_NM 1.0f
#define GRIPPER_CONFIRM_MS 100U
#define GRIPPER_RELEASE_MS 5000U
#define GRIPPER_ACTION_TIMEOUT_MS 30000U
//实际限速 = min(上位机请求限速, 固件配置限速); 速度指令 = clamp(drive_gain × 位置误差, -实际限速, +实际限速);


station_t station_g001 = {
    /* 腕部控制参数待实测。 */
    .station_id = 0x01,
    .has_horizontal = 0U,

    .lift = {
        .axis_id = 0x01,
        .kind = AXIS_LINEAR,
        .motor_type = AXIS_MOTOR_DJI,
        .motor_index = 8U,    //1 * 8 + 0 = 8  motor_dji[1][0]
        .drive_gain = LIFT_DRIVE_GAIN,
        .drive_speed_limit = LIFT_DRIVE_SPEED_LIMIT,
        .position_tolerance = LINEAR_POSITION_TOLERANCE_MM,
        .positive_direction = 0, //待确认：传感器读数增大时填 +1 或 -1
        .zero_offset = 0.0f,     //待填写：传感器读数到轴坐标的零点偏移
        .homing_supported = -1,
        .feedback_source = FEEDBACK_LASER,
        .feedback_index = LASER_7, // UART7 转发第 2 路：G001 升降
        .maximum = LIFT_MAX_POSITION_MM,
        .minimum = LIFT_MIN_POSITION_MM,
    },
    
    .gripper = {
        .left_motor_index = Motor5,
        .right_motor_index = Motor2,
        .left_close_speed = GRIPPER_CLOSE_SPEED_RAD_S,
        .right_close_speed = GRIPPER_CLOSE_SPEED_RAD_S,
        .close_torque_nm = GRIPPER_CLOSE_TORQUE_NM,
        .confirm_ms = GRIPPER_CONFIRM_MS,
        .release_ms = GRIPPER_RELEASE_MS,
        .timeout_ms = GRIPPER_ACTION_TIMEOUT_MS,
        .feedback_source = FEEDBACK_LASER,
        .feedback_index = LASER_5,
        .state = GRIPPER_UNKNOWN
    },

    .wrist = {
        .axis_id = 0x06,
        .kind = AXIS_ANGULAR,
        .motor_type = AXIS_MOTOR_DM,
        .motor_index = Motor3,
        .positive_direction = 0, //待确认：反馈角度增大时填 +1 或 -1
        .zero_offset = 0.0f,     //待填写：传感器读数到轴坐标的零点偏移
        .homing_supported = 1, // 在当前位置设定编码器零点
        .feedback_source = FEEDBACK_ENCODER,
        .feedback_index = 0U, // G001 腕部：encoder[0][0]，CAN ID 0x01
        .minimum = 0.0f,
        .maximum = 0.873f, //50°
        .position_tolerance = 0.02f
        
    }
};

station_t station_g002 = {
    /* 腕部控制参数待实测。 */
    .station_id = 0x02,
    .has_horizontal = 1U,

    .lift = {
        .axis_id = 0x03,
        .kind = AXIS_LINEAR,
        .motor_type = AXIS_MOTOR_DJI,
        .motor_index = 9U,    //1 * 8 + 1 = 9   motor_dji[1][1]
        .drive_gain = LIFT_DRIVE_GAIN,
        .drive_speed_limit = LIFT_DRIVE_SPEED_LIMIT,
        .positive_direction = 0, //待确认：传感器读数增大时填 +1 或 -1
        .zero_offset = 0.0f,     //待填写：传感器读数到轴坐标的零点偏移
        .feedback_source = FEEDBACK_LASER,
        .feedback_index = LASER_6, // UART7 转发第 1 路：G002 升降
        .homing_supported = -1,
        .maximum = LIFT_MAX_POSITION_MM,
        .minimum = LIFT_MIN_POSITION_MM,
        .position_tolerance = LINEAR_POSITION_TOLERANCE_MM,
    },

    .horizontal ={
        .axis_id = 0x02,    
        .kind = AXIS_LINEAR,
        .motor_type = AXIS_MOTOR_DM,
        .maximum = 200.0f,
        .minimum = 10.0f,
        .motor_index = Motor16,
        .drive_gain = -G003_HORIZONTAL_DRIVE_GAIN,
        .drive_speed_limit = HORIZONTAL_DRIVE_SPEED_LIMIT,
        .position_tolerance = LINEAR_POSITION_TOLERANCE_MM,
        .positive_direction = 0, //待确认：传感器读数增大时填 +1 或 -1
        .zero_offset = 0.0f,     //待填写：传感器读数到轴坐标的零点偏移
        .feedback_source = FEEDBACK_LASER,
        .feedback_index = LASER_5, // UART7 转发第 0 路：G002 水平
        .homing_supported = -1,
    },

    .gripper = {
        .left_motor_index = Motor10,
        .right_motor_index = Motor7,
        .left_close_speed = GRIPPER_CLOSE_SPEED_RAD_S,
        .right_close_speed = GRIPPER_CLOSE_SPEED_RAD_S,
        .close_torque_nm = GRIPPER_CLOSE_TORQUE_NM,
        .confirm_ms = GRIPPER_CONFIRM_MS,
        .release_ms = GRIPPER_RELEASE_MS,
        .timeout_ms = GRIPPER_ACTION_TIMEOUT_MS,
        .feedback_source = FEEDBACK_LASER,
        .feedback_index = LASER_3,
        .state = GRIPPER_UNKNOWN
    },

    .wrist = {
        .axis_id = 0x07,
        .kind = AXIS_ANGULAR,
        .motor_type = AXIS_MOTOR_DM,
        .motor_index = Motor8,
        .positive_direction = 0, //待确认：反馈角度增大时填 +1 或 -1
        .zero_offset = 0.0f,     //待填写：传感器读数到轴坐标的零点偏移
        .feedback_source = FEEDBACK_ENCODER,
        .feedback_index = 1U, // G002 腕部：encoder[0][1]，CAN ID 0x02
        .homing_supported = 1, // 在当前位置设定编码器零点
        .minimum = 0.0f,
        .maximum = 0.873f, //50°
        .position_tolerance = 0.02f
        
    }
};

station_t station_g003 = {
    .station_id = 0x03,
    .has_horizontal = 1U,

    .lift = {
        .axis_id = 0x05,
        .kind = AXIS_LINEAR,
        .motor_type = AXIS_MOTOR_DJI,
        .motor_index = 10U,    //1 * 8 + 2 = 10   motor_dji[1][2]
        .feedback_source = FEEDBACK_LASER,
        .feedback_index = LASER_1, // USART1 转发第 0 路：G003 升降
        .drive_gain = LIFT_DRIVE_GAIN,
        .drive_speed_limit = LIFT_DRIVE_SPEED_LIMIT,
        .position_tolerance = LINEAR_POSITION_TOLERANCE_MM,
        .positive_direction = 0, //待确认：激光距离增大时填 +1 或 -1
        .zero_offset = 0.0f,     //待填写：激光距离到升降坐标的零点偏移
        .homing_supported = -1,
        .maximum = LIFT_MAX_POSITION_MM,
        .minimum = LIFT_MIN_POSITION_MM,
    },
   
    .horizontal ={
        .axis_id = 0x04,    
        .kind = AXIS_LINEAR,
        .motor_type = AXIS_MOTOR_DM,
        .feedback_source = FEEDBACK_LASER,
        .feedback_index = LASER_3, // USART1 转发第 2 路：G003 水平   距离头部的距离
        .positive_direction = 0, //待确认：激光距离增大时填 +1 或 -1
        .zero_offset = 0.0f,     //待填写：激光距离到水平坐标的零点偏移
        .maximum = 200.0f,
        .minimum = 0.0f,
        .motor_index = Motor17,
        .drive_gain = G003_HORIZONTAL_DRIVE_GAIN,
        .drive_speed_limit = HORIZONTAL_DRIVE_SPEED_LIMIT,
        .position_tolerance = LINEAR_POSITION_TOLERANCE_MM,
        .homing_supported = -1,
    },

    .gripper = {
        .left_motor_index = Motor15,
        .right_motor_index = Motor12,
        .left_close_speed = GRIPPER_CLOSE_SPEED_RAD_S,
        .right_close_speed = GRIPPER_CLOSE_SPEED_RAD_S,
        .close_torque_nm = GRIPPER_CLOSE_TORQUE_NM,
        .confirm_ms = GRIPPER_CONFIRM_MS,
        .release_ms = GRIPPER_RELEASE_MS,
        .timeout_ms = GRIPPER_ACTION_TIMEOUT_MS,
        .feedback_source = FEEDBACK_LASER,
        .feedback_index = LASER_5,
        .state = GRIPPER_UNKNOWN
    },

    .wrist = {
        .axis_id = 0x08,
        .kind = AXIS_ANGULAR,
        .motor_type = AXIS_MOTOR_DM,
        .motor_index = Motor13,
        .drive_gain = 30.0f,
        .drive_speed_limit = 1.0f,
        .feedback_source = FEEDBACK_ENCODER,
        .feedback_index = 2U, // G003 腕部：encoder[0][2]，CAN ID 0x03
        .positive_direction = 0, //待确认：编码器角度增大时填 +1 或 -1
        .zero_offset = 0.0f,     //待填写：编码器角度到折叠腕坐标的零点偏移
        .homing_supported = 1,
        .minimum = 0.0f,
        .maximum = 0.873f, //50°
        .position_tolerance = 0.02f
        
    }

};

volatile uint8_t gripper_debug_command = 0U;
static station_t *const stations[] = {&station_g001, &station_g002, &station_g003};

uint8_t robot_action_gripper_supported(const gripper_t *gripper)
{
    return gripper && gripper->left_motor_index < num && gripper->right_motor_index < num &&
           isfinite(gripper->left_close_speed) && gripper->left_close_speed != 0.0f &&
           isfinite(gripper->right_close_speed) && gripper->right_close_speed != 0.0f &&
           isfinite(gripper->close_torque_nm) && gripper->close_torque_nm > 0.0f &&
           gripper->confirm_ms && gripper->release_ms &&
           gripper->timeout_ms > gripper->release_ms && gripper->timeout_ms > gripper->confirm_ms;
}

volatile float lift_debug_target_mm = -1.0f;
volatile float horizontal_debug_target_mm = -1.0f;

//左侧 速度正 面朝电机屁股为逆时针 即为往下夹

void gripper_control(gripper_t *gripper, uint8_t command)
{
    float direction;

    if (gripper == 0 || gripper->left_motor_index >= num ||
        gripper->right_motor_index >= num) {
        return;
    }

    if (command == GRIPPER_CMD_CLOSE) {
        if (!robot_action_gripper_supported(gripper)) return;
        direction = 1.0f;
        gripper->state = GRIPPER_CLOSING;
    } else if (command == GRIPPER_CMD_OPEN) {
        if (!robot_action_gripper_supported(gripper)) return;
        direction = -1.0f;
        gripper->state = GRIPPER_RELEASING;
    } else if (command == GRIPPER_CMD_STOP) {
        direction = 0.0f;
        if (gripper->state == GRIPPER_CLOSING || gripper->state == GRIPPER_RELEASING) {
            gripper->state = GRIPPER_UNKNOWN;
            gripper->detector_code = GRIP_DETECT_INVALID;
            gripper->detector_valid = 0U;
        }
    } else {
        return;
    }

    motor[gripper->left_motor_index].ctrl.vel_set = direction ? direction * gripper->left_close_speed : 0.0f;
    motor[gripper->right_motor_index].ctrl.vel_set = direction ? direction * gripper->right_close_speed : 0.0f;
    if (command != GRIPPER_CMD_STOP) {
        gripper->command_ms = HAL_GetTick();
        gripper->detector_valid = 0U;
        gripper->detector_code = GRIP_DETECT_WAIT;
        gripper->detected_ms = 0U;
        gripper->grip_complete = 0U;
        gripper->release_complete = 0U;
        gripper->action_host_session_id = 0;
        gripper->action_command_id = 0;
    }
    gripper->detector_timing = 0U;
}


station_t *robot_station_find(uint8_t station_id)
{
    for (uint8_t i = 0; i < sizeof(stations) / sizeof(stations[0]); ++i) {
        if (stations[i]->station_id == station_id) return stations[i];
    }
    return NULL;
}

static axis_t *find_axis(uint8_t axis_id, uint8_t *station_id)
{
    for (uint8_t i = 0; i < sizeof(stations) / sizeof(stations[0]); ++i) {
        station_t *station = stations[i];
        axis_t *axes[] = {&station->lift, &station->wrist, station->has_horizontal ? &station->horizontal : NULL};
        for (uint8_t j = 0; j < sizeof(axes) / sizeof(axes[0]); ++j) {
            if (axes[j] && axes[j]->axis_id == axis_id) {
                if (station_id) *station_id = station->station_id;
                return axes[j];
            }
        }
    }
    return NULL;
}

uint8_t robot_axis_station_id(uint8_t axis_id)
{
    uint8_t station_id = 0U;
    (void)find_axis(axis_id, &station_id);
    return station_id;
}

static uint8_t axis_drive_configured(const axis_t *axis)
{
    return isfinite(axis->drive_gain) && axis->drive_gain != 0.0f &&
           isfinite(axis->drive_speed_limit) && axis->drive_speed_limit > 0.0f &&
           axis->position_tolerance > 0.0f && axis->minimum < axis->maximum;
}

static uint8_t axis_set_target(axis_t *axis, float target)
{
    if (!axis_drive_configured(axis) || !(target >= axis->minimum && target <= axis->maximum)) return 0U;
    axis->target_position = target;
    axis->target_speed_limit = 0.0f;
    axis->target_valid = 1U;
    return 1U;
}

uint8_t set_lift_target(station_t *station, float target_mm)
{
    return station && axis_set_target(&station->lift, target_mm);
}

uint8_t set_horizontal_target(station_t *station, float target_mm)
{
    return station && station->has_horizontal && axis_set_target(&station->horizontal, target_mm);
}

uint8_t set_wrist_target(station_t *station, float target_rad)
{
    return station && axis_set_target(&station->wrist, target_rad);
}

/* 0x35 直线轴用微米，腕部轴用微弧度。 */
static float axis_target_decode(const axis_t *axis, int32_t target_scaled)
{
    return (float)target_scaled / (axis->kind == AXIS_ANGULAR ? 1000000.0f : 1000.0f);
}

uint8_t robot_action_axis_target_validate(uint8_t axis_id, int32_t target_scaled)
{
    axis_t *axis = find_axis(axis_id, NULL);
    if (!axis || !axis_drive_configured(axis)) return 1U;
    if (axis->kind == AXIS_ANGULAR && !axis->homed) return 4U;
    if (!axis->position_valid) return 2U;
    float target = axis_target_decode(axis, target_scaled);
    if (target < axis->minimum || target > axis->maximum) return 3U;
    return 0U;
}

uint8_t robot_action_axis_target_start(uint8_t axis_id, int32_t target_scaled, uint32_t speed_limit_milli)
{
    uint8_t result = robot_action_axis_target_validate(axis_id, target_scaled);
    if (result) return result;
    axis_t *axis = find_axis(axis_id, NULL);
    if (!axis_set_target(axis, axis_target_decode(axis, target_scaled))) return 3U;
    axis->target_speed_limit = (float)speed_limit_milli / 1000.0f;
    return 0U;
}

static void clear_axis_target(axis_t *axis)
{
    axis->target_valid = 0U;
    axis->target_speed_limit = 0.0f;
}

uint8_t robot_action_axis_target_poll(uint8_t axis_id)
{
    axis_t *axis = find_axis(axis_id, NULL);
    if (!axis || !axis->position_valid || !axis->target_valid) return 2U;
    if (axis->kind == AXIS_ANGULAR && !axis->homed) return 2U;
    if (fabsf(axis->target_position - axis->position) > axis->position_tolerance) return 0U;
    clear_axis_target(axis);
    return 1U;
}

void robot_action_axis_target_stop(uint8_t axis_id)
{
    axis_t *axis = find_axis(axis_id, NULL);
    if (axis) clear_axis_target(axis);
}

uint8_t robot_action_axis_home_validate(uint8_t axis_id)
{
    axis_t *axis = find_axis(axis_id, NULL);
    if (!axis || axis->homing_supported != 1 || axis->feedback_source != FEEDBACK_ENCODER) return 1U;
    return axis->position_valid ? 0U : 2U;
}

uint8_t robot_action_axis_home_start(uint8_t axis_id)
{
    uint8_t result = robot_action_axis_home_validate(axis_id);
    if (result) return result;
    axis_t *axis = find_axis(axis_id, NULL);
    axis->homed = axis->position_valid = axis->encoder_valid = axis->velocity_valid = 0U;
    clear_axis_target(axis);
    encoder_t *sensor = &encoder[0][axis->feedback_index];
    sensor->valid = 0U;
    encoder_set_zero(&hfdcan2, sensor);
    return 0U;
}

uint8_t robot_action_axis_home_poll(uint8_t axis_id)
{
    axis_t *axis = find_axis(axis_id, NULL);
    if (!axis) return 2U;
    if (!axis->encoder_valid || fabsf(axis->position) > WRIST_HOME_TOLERANCE_RAD) return 0U;
    axis->homed = 1U;
    return 1U;
}

/* 只有两个不同时间的有效样本才能估算速度。腕部取跨零点的最短角差。 */
static void update_position(axis_t *axis, float position, uint32_t tick, uint8_t valid)
{
    uint32_t dt = tick - axis->received_ms;
    if (!valid) {
        axis->position_valid = 0U;
        axis->velocity_valid = 0U;
        return;
    }
    uint32_t max_gap = axis->kind == AXIS_ANGULAR ? ENCODER_TIMEOUT_MS : LASER_TIMEOUT_MS;
    if (axis->position_valid && dt != 0U && dt < max_gap) {
        float delta = position - axis->position;
        if (axis->kind == AXIS_ANGULAR) {
            if (delta > 3.14159265f) delta -= 6.28318531f;
            if (delta < -3.14159265f) delta += 6.28318531f;
        }
        axis->velocity = delta * 1000.0f / dt;
        float scale = axis->kind == AXIS_ANGULAR ? 1000000.0f : 1000.0f;
        axis->velocity_valid = fabsf(axis->velocity * scale) < 2147483648.0f;
    } else if (!axis->position_valid || dt || position != axis->position) {
        axis->velocity_valid = 0U;
    }
    axis->position = position;
    axis->received_ms = tick;
    axis->position_valid = 1U;
}

static void update_wrist(axis_t *axis)
{
    const encoder_t *source = &encoder[0][axis->feedback_index];
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    encoder_t sample = *source; // 避免读到两次 CAN 回复的角度和计数
    __set_PRIMASK(mask);
    axis->encoder_valid = sample.valid && HAL_GetTick() - sample.received_ms < ENCODER_TIMEOUT_MS;
    axis->encoder_count = sample.ecd_abs;
    update_position(axis, sample.ang_rad, sample.received_ms, axis->encoder_valid);
    axis->error_code = (sample.valid && !axis->encoder_valid) ? 7U : 0U;
}

static void sample_gripper(gripper_t *gripper)
{
    const motor_fbpara_t *left = &motor[gripper->left_motor_index].para;
    const motor_fbpara_t *right = &motor[gripper->right_motor_index].para;
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    uint32_t lt = left->received_ms, rt = right->received_ms;
    float ltor = left->tor, rtor = right->tor;
    uint8_t seen = left->feedback_seen && right->feedback_seen;
    __set_PRIMASK(mask);
    uint32_t now = HAL_GetTick();
    gripper->feedback_valid = seen && now - lt < GRIP_FEEDBACK_TIMEOUT_MS &&
                              now - rt < GRIP_FEEDBACK_TIMEOUT_MS && isfinite(ltor) && isfinite(rtor);
    gripper->torque_reached = gripper->close_torque_nm > 0.0f &&
        fabsf(ltor) >= gripper->close_torque_nm && fabsf(rtor) >= gripper->close_torque_nm;
    /* 双侧都更新后才能推进确认计时，以较早一侧为准。 */
    uint32_t sample_ms = (now - lt > now - rt) ? lt : rt;
    if (sample_ms - gripper->feedback_ms >= GRIP_FEEDBACK_TIMEOUT_MS) gripper->detector_timing = 0U;
    gripper->feedback_ms = sample_ms;
    if (gripper->state == GRIPPER_RELEASED || gripper->state == GRIPPER_RELEASING) return;
    if (gripper->state == GRIPPER_UNKNOWN && gripper->detector_code != GRIP_DETECT_TIMEOUT) {
        gripper->detector_code = GRIP_DETECT_INVALID;
    }
    if (!gripper->feedback_valid) {
        gripper->detector_timing = 0U;
        gripper->detector_valid = 0U;
        if (gripper->detector_code != GRIP_DETECT_TIMEOUT) gripper->detector_code = GRIP_DETECT_INVALID;
    }
}

static void update_laser_axis(axis_t *axis, const laser_sample_t *lasers)
{
    const laser_sample_t *sample = &lasers[axis->feedback_index];
    update_position(axis, sample->distance_mm, sample->received_ms, sample->online && sample->distance_mm != 0U);
    axis->error_code = (sample->sequence && !axis->position_valid) ? 7U : 0U;
}

void all_data_update(void)
{
    const laser_sample_t *lasers = laser_snapshot();
    for (uint8_t i = 0; i < sizeof(stations) / sizeof(stations[0]); ++i) {
        station_t *station = stations[i];
        update_laser_axis(&station->lift, lasers);
        if (station->has_horizontal) update_laser_axis(&station->horizontal, lasers);
        update_wrist(&station->wrist);
        sample_gripper(&station->gripper);
    }
}

static void axis_control(axis_t *axis)
{
    /* 未标定的轴不接受自动目标；清零输出以免沿用遥控速度。 */
    float speed = 0.0f;
    if (axis_drive_configured(axis) && axis->target_valid && axis->position_valid &&
        (axis->kind == AXIS_LINEAR || axis->homed)) {
        float error = axis->target_position - axis->position;
        float limit = axis->drive_speed_limit;
        if (axis->target_speed_limit > 0.0f) limit = fminf(limit, axis->target_speed_limit);
        if (fabsf(error) > axis->position_tolerance) {
            speed = fmaxf(-limit, fminf(limit, axis->drive_gain * error));
        }
    }
    if (axis->motor_type == AXIS_MOTOR_DJI) {
        motor_dji[axis->motor_index / 8U][axis->motor_index % 8U].target = speed;
    } else if (axis->motor_type == AXIS_MOTOR_DM) {
        motor[axis->motor_index].ctrl.vel_set = speed;
    }
}

void robot_target_update(void)
{
    for (uint8_t i = 0; i < sizeof(stations) / sizeof(stations[0]); ++i) {
        station_t *station = stations[i];
        axis_control(&station->lift);
        if (station->has_horizontal) axis_control(&station->horizontal);
        axis_control(&station->wrist);
        gripper_update(&station->gripper);
    }
}

void robot_action_debug_process(void)
{
    uint8_t command = gripper_debug_command;
    float target_mm = lift_debug_target_mm; //暂时为手动给
    float horizontal_target_mm = horizontal_debug_target_mm;

    if (target_mm >= 0.0f) {
        (void)set_lift_target(&station_g003, target_mm);
        lift_debug_target_mm = -1.0f;//无效值
    }

    if (horizontal_target_mm >= 0.0f) {
        (void)set_horizontal_target(&station_g003, horizontal_target_mm);
        horizontal_debug_target_mm = -1.0f;
    }

    if (command == 0U) {
        return;
    }

    gripper_debug_command = 0U;

    if (command == 1U) {
        gripper_control(&station_g003.gripper, GRIPPER_CMD_CLOSE);
    } else if (command == 2U) {
        gripper_control(&station_g003.gripper, GRIPPER_CMD_OPEN);
    } else if (command == 3U) {
        gripper_control(&station_g003.gripper, GRIPPER_CMD_STOP);
    }
}

void gripper_update(gripper_t *gripper)
{
    if (!gripper || gripper->state != GRIPPER_CLOSING || !gripper->feedback_valid) return;
    uint32_t now = gripper->feedback_ms;
    if ((int32_t)(now - gripper->command_ms) <= 0) return;
    gripper->detected_ms = now;
    gripper->detector_valid = 1U;
    gripper->detector_code = GRIP_DETECT_WAIT;
    if (gripper->torque_reached) {
        if (gripper->detector_timing == 0U) {
            gripper->detector_since_tick = now;
            gripper->detector_timing = 1U;
        } else if ((uint32_t)(now - gripper->detector_since_tick) >= gripper->confirm_ms) {
            gripper_control(gripper, GRIPPER_CMD_STOP);
            gripper->grip_complete = 1U;
            gripper->detector_valid = 1U;
            gripper->state = GRIPPER_HOLDING;
            gripper->detector_code = GRIP_DETECT_OK;
        }
    } else {
        gripper->detector_timing = 0U;
    }
}

uint8_t robot_action_gripper_start(uint8_t station_id, uint8_t phase_code)
{
    station_t *station = robot_station_find(station_id);
    if (!station || !robot_action_gripper_supported(&station->gripper)) return 0U;
    if (phase_code != 1U && phase_code != 6U) return 0U;
    gripper_control(&station->gripper, phase_code == 1U ? GRIPPER_CMD_OPEN : GRIPPER_CMD_CLOSE);
    return 1U;
}

uint8_t robot_action_gripper_poll(uint8_t station_id)
{
    station_t *station = robot_station_find(station_id);
    if (!station) return 2U;
    gripper_t *gripper = &station->gripper;
    if (gripper->state == GRIPPER_RELEASING &&
        (uint32_t)(HAL_GetTick() - gripper->command_ms) >= gripper->release_ms) {
        gripper_control(gripper, GRIPPER_CMD_STOP);
        gripper->release_complete = 1U;
        gripper->state = GRIPPER_RELEASED;
        gripper->detector_code = GRIP_DETECT_OK;
        return 1U;
    }
    if (gripper->state == GRIPPER_RELEASED && gripper->release_complete != 0U) return 1U;
    if (gripper->state == GRIPPER_HOLDING && gripper->grip_complete != 0U) return 1U;
    return 0U;
}

#include "robot_action.h"
#include "dm_motor_ctrl.h"
#include "dm_motor_drv.h"
#include "bsp_dji.h"
#include "bsp_encoder.h"
#include "app_laser.h"
#include <math.h>

/* 夹紧力矩阈值，单位 Nm；1.0f 为暂定值，需实测调整。 */
#define GRIPPER_TORQUE_THRESHOLD 1.0f
/* 张开阶段按定时结束，不使用力矩反馈判断是否已物理释放。 */
#define GRIPPER_RELEASE_DURATION_MS 5000U
#define WRIST_HOME_TOLERANCE_RAD 0.02f
#define LIFT_MAX_SPEED 800.0f //升降
#define WRIST_MAX_SPEED 1.0f  //腕部 单位弧度
#define LIFT_POSITION_DEADBAND 3.0f
#define HORIZONTAL_POSITION_DEADBAND 3.0f
#define GRIPPER_CONFIRM_MS 100U


station_t station_g001 = {
    .station_id = 0x01,
    .has_horizontal = 0U,

    .lift = {
        .axis_id = 0x01,
        .kind = AXIS_LINEAR,
        .motor_type = AXIS_MOTOR_DJI,
        .motor_index = 8U,    //1 * 8 + 0 = 8  motor_dji[1][0]
        .positive_direction = 0, //待确认：传感器读数增大时填 +1 或 -1
        .zero_offset = 0.0f,     //待填写：传感器读数到轴坐标的零点偏移
        .homing_supported = -1,
        .feedback_source = FEEDBACK_LASER,
        .feedback_index = LASER_7, // UART7 转发第 2 路：G001 升降
        .maximum =  400.0f,    //轴向上为正方向 单位mm
        .minimum =  100.0f,
    },
    
    .gripper = {
        .left_motor_index = Motor5,
        .right_motor_index = Motor2,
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
        .homing_supported = -1,
        .feedback_source = FEEDBACK_ENCODER,
        .feedback_index = 2, //encoder[0][2]
        .minimum = 0.0f,
        .maximum = 0.873f, //50°
        .position_tolerance = 0.02f
        
    }
};

station_t station_g002 = {
    .station_id = 0x02,
    .has_horizontal = 1U,

    .lift = {
        .axis_id = 0x03,
        .kind = AXIS_LINEAR,
        .motor_type = AXIS_MOTOR_DJI,
        .motor_index = 9U,    //1 * 8 + 1 = 9   motor_dji[1][1]
        .positive_direction = 0, //待确认：传感器读数增大时填 +1 或 -1
        .zero_offset = 0.0f,     //待填写：传感器读数到轴坐标的零点偏移
        .feedback_source = FEEDBACK_LASER,
        .feedback_index = LASER_6, // UART7 转发第 1 路：G002 升降
        .homing_supported = -1,
        .maximum =  400.0f,           //轴向上为正方向 单位mm
        .minimum =  100.0f,
        .position_tolerance = 2.0f,
    },

    .horizontal ={
        .axis_id = 0x02,    
        .kind = AXIS_LINEAR,
        .motor_type = AXIS_MOTOR_DM,
        .maximum = 200.0f,
        .minimum = 10.0f,
        .motor_index = Motor16,
        .positive_direction = 0, //待确认：传感器读数增大时填 +1 或 -1
        .zero_offset = 0.0f,     //待填写：传感器读数到轴坐标的零点偏移
        .feedback_source = FEEDBACK_LASER,
        .feedback_index = LASER_5, // UART7 转发第 0 路：G002 水平
        .homing_supported = -1,
    },

    .gripper = {
        .left_motor_index = Motor10,
        .right_motor_index = Motor7,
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
        .feedback_index = 1, //encoder[0][1]
        .homing_supported = -1,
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
        .positive_direction = 0, //待确认：激光距离增大时填 +1 或 -1
        .zero_offset = 0.0f,     //待填写：激光距离到升降坐标的零点偏移
        .homing_supported = -1,
        .maximum =  400.0f,    //轴向上为正方向 单位mm
        .minimum =  100.0f,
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
        .homing_supported = -1,
    },

    .gripper = {
        .left_motor_index = Motor15,
        .right_motor_index = Motor12,
        .feedback_source = FEEDBACK_LASER,
        .feedback_index = LASER_5,
        .state = GRIPPER_UNKNOWN
    },

    .wrist = {
        .axis_id = 0x08,
        .kind = AXIS_ANGULAR,
        .motor_type = AXIS_MOTOR_DM,
        .motor_index = Motor13,
        .feedback_source = FEEDBACK_ENCODER,
        .feedback_index = 0U, //encoder[0][0]
        .positive_direction = 0, //待确认：编码器角度增大时填 +1 或 -1
        .zero_offset = 0.0f,     //待填写：编码器角度到折叠腕坐标的零点偏移
        .homing_supported = -1,
        .minimum = 0.0f,
        .maximum = 0.873f, //50°
        .position_tolerance = 0.02f
        
    }

};

volatile uint8_t gripper_debug_command = 0U;
static uint32_t g003_release_started_tick;

volatile float lift_debug_target_mm = -1.0f;
volatile float horizontal_debug_target_mm = -1.0f;

//左侧 速度正 面朝电机屁股为逆时针 即为往下夹

void gripper_control(gripper_t *gripper, uint8_t command)
{
    float speed;

    if (gripper == 0 || gripper->left_motor_index >= num ||
        gripper->right_motor_index >= num) {
        return;
    }

    if (command == GRIPPER_CMD_CLOSE) {
        speed = 3.0f;
        gripper->state = GRIPPER_CLOSING;
    } else if (command == GRIPPER_CMD_OPEN) {
        speed = -3.0f;
        gripper->state = GRIPPER_RELEASING;
    } else if (command == GRIPPER_CMD_STOP) {
        speed = 0.0f;
        if (gripper->state == GRIPPER_CLOSING || gripper->state == GRIPPER_RELEASING) {
            gripper->state = GRIPPER_UNKNOWN;
        }
    } else {
        return;
    }

    motor[gripper->left_motor_index].ctrl.vel_set = speed;
    motor[gripper->right_motor_index].ctrl.vel_set = speed;
    if (command != GRIPPER_CMD_STOP) {
        gripper->grip_complete = 0U;
        gripper->release_complete = 0U;
        gripper->action_host_session_id = 0;
        gripper->action_command_id = 0;
    }
    gripper->detector_timing = 0U;
}


static const float kp = 30.0f;
#define HORIZONTAL_MAX_SPEED 1.0f

uint8_t set_lift_target(station_t *station, float target_mm)
{
    if (station == 0 || target_mm < station->lift.minimum ||
        target_mm > station->lift.maximum) {
        return 0U;
    }

    station->lift.target_position = target_mm;
    station->lift.target_valid = 1U;
    return 1U;
}
uint8_t set_horizontal_target(station_t *station, float target_mm){
    if (station == 0 || target_mm < station->horizontal.minimum ||
        target_mm > station->horizontal.maximum) {
        return 0U;
    }

    station->horizontal.target_position = target_mm;
    station->horizontal.target_valid = 1U;
    return 1U;
}

static axis_t *get_g003_linear_axis(uint8_t axis_id)
{
    if (axis_id == station_g003.lift.axis_id) return &station_g003.lift;
    if (axis_id == station_g003.horizontal.axis_id) return &station_g003.horizontal;
    return 0;
}

uint8_t robot_action_axis_target_validate(uint8_t axis_id, int32_t target_um)
{
    axis_t *axis = get_g003_linear_axis(axis_id);
    float target_mm = (float)target_um / 1000.0f;

    if (axis == 0) return 1U;
    if (axis->position_valid == 0U) return 2U;
    if (target_mm < axis->minimum || target_mm > axis->maximum) return 3U;
    return 0U;
}

uint8_t robot_action_axis_target_start(uint8_t axis_id, int32_t target_um)
{
    uint8_t result = robot_action_axis_target_validate(axis_id, target_um);
    float target_mm = (float)target_um / 1000.0f;

    if (result != 0U) return result;
    if (axis_id == station_g003.lift.axis_id) {
        return set_lift_target(&station_g003, target_mm) ? 0U : 3U;
    }
    return set_horizontal_target(&station_g003, target_mm) ? 0U : 3U;
}

uint8_t robot_action_axis_target_poll(uint8_t axis_id)
{
    axis_t *axis = get_g003_linear_axis(axis_id);

    if (axis == 0) return 2U;
    if (axis->position_valid == 0U) return 2U;
    if (fabsf(axis->target_position - axis->position) > 3.0f) return 0U;
    axis->target_valid = 0U;
    return 1U;
}

void robot_action_axis_target_stop(uint8_t axis_id)
{
    axis_t *axis = get_g003_linear_axis(axis_id);
    if (axis != 0) axis->target_valid = 0U;
}

uint8_t robot_action_axis_home_validate(uint8_t axis_id)
{
    if (axis_id != station_g003.wrist.axis_id) return 1U;
    if (station_g003.wrist.position_valid == 0U) return 2U;
    return 0U;
}

uint8_t robot_action_axis_home_start(uint8_t axis_id)
{
    if (robot_action_axis_home_validate(axis_id) != 0U) return 2U;
    station_g003.wrist.homed = 0U;
    station_g003.wrist.target_valid = 0U;
    encoder[0][station_g003.wrist.feedback_index].valid = 0U;
    encoder_set_zero(&hfdcan2, &encoder[0][station_g003.wrist.feedback_index]);
    return 0U;
}

uint8_t robot_action_axis_home_poll(uint8_t axis_id)
{
    axis_t *axis = &station_g003.wrist;
    encoder_t *wrist_encoder;

    if (axis_id != axis->axis_id) return 2U;
    wrist_encoder = &encoder[0][axis->feedback_index];
    if (wrist_encoder->valid == 0U) return 0U;
    if (fabsf(wrist_encoder->ang_rad) > WRIST_HOME_TOLERANCE_RAD) return 0U;
    axis->position = 0.0f;
    axis->position_valid = 1U;
    axis->homed = 1U;
    return 1U;
}


uint8_t set_wrist_target(station_t *station, float target_rad)
{
    if (station == 0 || target_rad < station->wrist.minimum ||
        target_rad > station->wrist.maximum) {
        return 0U;
    }

    station->wrist.target_position = target_rad;
    station->wrist.target_valid = 1U;
    return 1U;
}

void all_data_update(void)
{
    axis_t *laser_axes[] = {
        &station_g001.lift,
        &station_g002.horizontal, &station_g002.lift,
        &station_g003.horizontal, &station_g003.lift
    };
    uint8_t i;

    for (i = 0; i < sizeof(laser_axes) / sizeof(laser_axes[0]); i++) {
        axis_t *axis = laser_axes[i];
        if (laser_is_online(axis->feedback_index)) {
            axis->position = (float)laser_get_distance(axis->feedback_index);
            axis->position_valid = 1U;
        } else {
            axis->position_valid = 0U;
        }
    }

    //编码器
    if (encoder[0][0].valid != 0U) {
        station_g003.wrist.position = encoder[0][0].ang_rad;
        station_g003.wrist.position_valid = 1U;
    } else {
        station_g003.wrist.position_valid = 0U;
    }
    //夹爪就是电机力矩
}

void robot_target_update(void)
{
    float error;
    float speed;
    uint8_t dji_group = station_g003.lift.motor_index / 8U;
    uint8_t dji_index = station_g003.lift.motor_index % 8U;

//升降target
    if (station_g003.lift.target_valid != 0U &&
        station_g003.lift.position_valid != 0U) {
        error = station_g003.lift.target_position - station_g003.lift.position;
        speed = -kp * error;
        if (fabsf(error) <= LIFT_POSITION_DEADBAND) {
            speed = 0.0f;
        } else if (speed > LIFT_MAX_SPEED) {
            speed = LIFT_MAX_SPEED;
        } else if (speed < -LIFT_MAX_SPEED) {
            speed = -LIFT_MAX_SPEED;
        }
        motor_dji[dji_group][dji_index].target = speed;
    } else {
        motor_dji[dji_group][dji_index].target = 0.0f;
    }
//腕部target
    if (station_g003.wrist.target_valid != 0U &&
        station_g003.wrist.homed != 0U &&
        station_g003.wrist.position_valid != 0U) {
        error = station_g003.wrist.target_position - station_g003.wrist.position;
        speed = (fabsf(error) <= station_g003.wrist.position_tolerance) ? 0.0f : kp * error;
        if (speed > WRIST_MAX_SPEED) {
            speed = WRIST_MAX_SPEED;
        } else if (speed < -WRIST_MAX_SPEED) {
            speed = -WRIST_MAX_SPEED;
        }
        motor[station_g003.wrist.motor_index].ctrl.vel_set = speed;
    } else {
        motor[station_g003.wrist.motor_index].ctrl.vel_set = 0.0f;
    }
//水平target
    if (station_g003.horizontal.target_valid != 0U &&
        station_g003.horizontal.position_valid != 0U) {
        error = station_g003.horizontal.target_position - station_g003.horizontal.position;
        if (fabsf(error) <= HORIZONTAL_POSITION_DEADBAND) {
            speed = 0.0f;
        } else {
            speed = -kp * error;
            speed = (speed > HORIZONTAL_MAX_SPEED) ? HORIZONTAL_MAX_SPEED : (speed < -HORIZONTAL_MAX_SPEED) ? -HORIZONTAL_MAX_SPEED : speed;
        }
        motor[station_g003.horizontal.motor_index].ctrl.vel_set = speed;
    } else {
        motor[station_g003.horizontal.motor_index].ctrl.vel_set = 0.0f;
    }

    gripper_update(&station_g001.gripper);
    gripper_update(&station_g002.gripper);
    gripper_update(&station_g003.gripper);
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
    uint32_t now = HAL_GetTick();
    motor_t *left;
    motor_t *right;

    if (gripper == 0 || gripper->left_motor_index >= num || gripper->right_motor_index >= num ||
        !isfinite(GRIPPER_TORQUE_THRESHOLD) || GRIPPER_TORQUE_THRESHOLD <= 0.0f) {
        return;
    }

    if (gripper->state != GRIPPER_CLOSING) {
        return;
    }

    left = &motor[gripper->left_motor_index];
    right = &motor[gripper->right_motor_index];

    if (fabsf(left->para.tor) >= GRIPPER_TORQUE_THRESHOLD &&
        fabsf(right->para.tor) >= GRIPPER_TORQUE_THRESHOLD) {
        if (gripper->detector_timing == 0U) {
            gripper->detector_since_tick = now;
            gripper->detector_timing = 1U;
        } else if ((uint32_t)(now - gripper->detector_since_tick) >= GRIPPER_CONFIRM_MS) {
            gripper_control(gripper, GRIPPER_CMD_STOP);
            gripper->grip_complete = 1U;
            gripper->state = GRIPPER_HOLDING;
        }
    } else {
        gripper->detector_timing = 0U;
    }
}

uint8_t robot_action_gripper_start(uint8_t station_id, uint8_t phase_code)
{
    gripper_t *gripper = &station_g003.gripper;

    if (station_id != 3U || gripper->left_motor_index >= num ||
        gripper->right_motor_index >= num) return 0U;
    if (phase_code == 1U) {
        gripper_control(gripper, GRIPPER_CMD_OPEN);
        g003_release_started_tick = HAL_GetTick();
        return 1U;
    }
    if (phase_code != 6U) return 0U;
    gripper_control(&station_g003.gripper, GRIPPER_CMD_CLOSE);
    return 1U;
}

uint8_t robot_action_gripper_poll(uint8_t station_id)
{
    gripper_t *gripper;
    if (station_id != 3U) return 2U;
    gripper = &station_g003.gripper;
    if (gripper->state == GRIPPER_RELEASING &&
        (uint32_t)(HAL_GetTick() - g003_release_started_tick) >= GRIPPER_RELEASE_DURATION_MS) {
        gripper_control(gripper, GRIPPER_CMD_STOP);
        gripper->release_complete = 1U;
        gripper->state = GRIPPER_RELEASED;
        return 1U;
    }
    if (gripper->state == GRIPPER_RELEASED && gripper->release_complete != 0U) return 1U;
    if (gripper->state == GRIPPER_HOLDING && gripper->grip_complete != 0U) return 1U;
    return 0U;
}

#include "robot_action.h"
#include "dm_motor_ctrl.h"
#include "dm_motor_drv.h"
#include "bsp_dji.h"
#include "bsp_encoder.h"
#include "app_laser.h"
#include <math.h>

/* 夹紧力矩阈值，单位 Nm；1.0f 为暂定值，需实测调整。 */
#define GRIPPER_TORQUE_THRESHOLD 1.0f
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
        .feedback_source = AXIS_FEEDBACK_LASER,
        .feedback_index = LASER_0,
        .maximum =  400.0f,    //轴向上为正方向 单位mm
        .minimum =  100.0f,
    },
    
    .gripper = {
        .left_motor_index = Motor5,
        .right_motor_index = Motor2,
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
        .feedback_source = AXIS_FEEDBACK_ENCODER,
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
        .feedback_source = AXIS_FEEDBACK_LASER,
        .feedback_index = LASER_1,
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
        .motor_index = Motor17,
        .positive_direction = 0, //待确认：传感器读数增大时填 +1 或 -1
        .zero_offset = 0.0f,     //待填写：传感器读数到轴坐标的零点偏移
        .feedback_source = AXIS_FEEDBACK_LASER,
        .feedback_index = LASER_2,
        .homing_supported = -1,
    },

    .gripper = {
        .left_motor_index = Motor10,
        .right_motor_index = Motor7,
        .state = GRIPPER_UNKNOWN
    },

    .wrist = {
        .axis_id = 0x07,
        .kind = AXIS_ANGULAR,
        .motor_type = AXIS_MOTOR_DM,
        .motor_index = Motor8,
        .positive_direction = 0, //待确认：反馈角度增大时填 +1 或 -1
        .zero_offset = 0.0f,     //待填写：传感器读数到轴坐标的零点偏移
        .feedback_source = AXIS_FEEDBACK_ENCODER,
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
        .feedback_source = AXIS_FEEDBACK_LASER,
        .feedback_index = LASER_3,
        .positive_direction = 0, //待确认：LASER_0 距离增大时填 +1 或 -1
        .zero_offset = 0.0f,     //待填写：激光距离到升降坐标的零点偏移
        .homing_supported = -1,
        .maximum =  400.0f,    //轴向上为正方向 单位mm
        .minimum =  100.0f,
    },
   
    .horizontal ={
        .axis_id = 0x04,    
        .kind = AXIS_LINEAR,
        .motor_type = AXIS_MOTOR_DM,
        .feedback_source = AXIS_FEEDBACK_LASER,
        .feedback_index = LASER_4,
        .positive_direction = 0, //待确认：LASER_1 距离增大时填 +1 或 -1
        .zero_offset = 0.0f,     //待填写：激光距离到水平坐标的零点偏移
        .maximum = 200.0f,
        .minimum = 0.0f,
        .motor_index = Motor16,
        .homing_supported = -1,
    },

    .gripper = {
        .left_motor_index = Motor15,
        .right_motor_index = Motor12,
        .state = GRIPPER_UNKNOWN
    },

    .wrist = {
        .axis_id = 0x08,
        .kind = AXIS_ANGULAR,
        .motor_type = AXIS_MOTOR_DM,
        .motor_index = Motor13,
        .feedback_source = AXIS_FEEDBACK_ENCODER,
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

volatile float lift_debug_target_mm = -1.0f;
volatile float horizontal_debug_target_mm = -1.0f;

//左侧 速度正 面朝电机屁股为逆时针 即为往下夹

void gripper_close(gripper_t *gripper){
    if (gripper == 0 || gripper->left_motor_index >= num ||
        gripper->right_motor_index >= num) {
        return;
    }

    motor[gripper -> left_motor_index].ctrl.vel_set = 3.0f;
    motor[gripper -> right_motor_index].ctrl.vel_set = 3.0f;

    gripper->state = GRIPPER_CLOSING;
    gripper->grip_complete = 0U;
    gripper->release_complete = 0U;
    gripper->detector_timing = 0U;
}

void gripper_open(gripper_t *gripper){
    if (gripper == 0 || gripper->left_motor_index >= num ||
        gripper->right_motor_index >= num) {
        return;
    }

    // 释放方向与夹紧相反，速度幅值暂与夹紧保持一致。 速度居然是一样没问题
    motor[gripper->left_motor_index].ctrl.vel_set =  -3.0f;
    motor[gripper->right_motor_index].ctrl.vel_set = -3.0f;

    gripper->state = GRIPPER_RELEASING;
    gripper->grip_complete = 0U;
    gripper->release_complete = 0U;
    gripper->detector_timing = 0U;
}

void gripper_stop(gripper_t *gripper)
{
    if (gripper == 0 || gripper->left_motor_index >= num ||
        gripper->right_motor_index >= num) {
        return;
    }

    motor[gripper->left_motor_index].ctrl.vel_set = 0.0f;
    motor[gripper->right_motor_index].ctrl.vel_set = 0.0f;
}


static const float kp = 1.0f;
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

void robot_action_update(void)
{
    float error;
    float speed;
    uint8_t dji_group = station_g003.lift.motor_index / 8U;
    uint8_t dji_index = station_g003.lift.motor_index % 8U;

    if (laser_is_online(LASER_0)) {
        station_g003.lift.position = (float)laser_get_distance(LASER_0);
        station_g003.lift.position_valid = 1U;
    } else {
        station_g003.lift.position_valid = 0U;
    }

    if (laser_is_online(LASER_1)) {
        station_g003.horizontal.position = (float)laser_get_distance(LASER_1);
        station_g003.horizontal.position_valid = 1U;
    } else {
        station_g003.horizontal.position_valid = 0U;
    }

    if (encoder[0][0].valid != 0U) {
        station_g003.wrist.position = encoder[0][0].ang_rad;
        station_g003.wrist.position_valid = 1U;
    } else {
        station_g003.wrist.position_valid = 0U;
    }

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
        gripper_close(&station_g003.gripper);
    } else if (command == 2U) {
        gripper_open(&station_g003.gripper);
    } else if (command == 3U) {
        gripper_stop(&station_g003.gripper);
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
            gripper_stop(gripper);
            gripper->grip_complete = 1U;
            gripper->state = GRIPPER_HOLDING;
        }
    } else {
        gripper->detector_timing = 0U;
    }
}

uint8_t robot_action_gripper_start(uint8_t station_id, uint8_t phase_code)
{
    if (station_id != 3U || phase_code != 6U) return 0U;
    gripper_close(&station_g003.gripper);
    return 1U;
}

uint8_t robot_action_gripper_poll(uint8_t station_id)
{
    gripper_t *gripper;
    if (station_id != 3U) return 2U;
    gripper = &station_g003.gripper;
    gripper_update(gripper);
    if (gripper->state == GRIPPER_HOLDING && gripper->grip_complete != 0U) return 1U;
    return 0U;
}

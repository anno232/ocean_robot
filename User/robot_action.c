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


station_t station_g001 = {
    .station_id = 0x01,
    .has_horizontal = 0U,
    .gripper = {
        .left_motor_index = Motor5,
        .right_motor_index = Motor2,
        .state = GRIPPER_UNKNOWN
    }
};

station_t station_g002 = {
    .station_id = 0x02,
    .has_horizontal = 1U,
    .gripper = {
        .left_motor_index = Motor10,
        .right_motor_index = Motor7,
        .state = GRIPPER_UNKNOWN
    }
};

station_t station_g003 = {
    .station_id = 0x03,
    .lift.motor_index = 10U,    //1 * 8 + 2 = 10   motor_dji[1][2]
    .lift.maximum =  400.0f,    //轴向上为正方向 单位mm
    .lift.minimum =  100.0f,
    .has_horizontal = 1U,

    .horizontal ={
        .axis_id = 0x03,
        .kind = AXIS_LINEAR,
        .maximum = 200.0f,
        .minimum = 0.0f,
        .motor_index = Motor16,
    },

    .gripper = {
        .left_motor_index = Motor15,
        .right_motor_index = Motor12,
        .state = GRIPPER_UNKNOWN
    },

    .wrist = {
        .motor_index = Motor13,
        .kind = AXIS_ANGULAR,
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

    if (lidar_is_online(LIDAR_0)) {
        station_g003.lift.position = (float)lidar_get_distance(LIDAR_0);
        station_g003.lift.position_valid = 1U;
    } else {
        station_g003.lift.position_valid = 0U;
    }

    if (lidar_is_online(LIDAR_1)) {
        station_g003.horizontal.position = (float)lidar_get_distance(LIDAR_1);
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
    if (gripper == 0 || gripper->left_motor_index >= num || gripper->right_motor_index >= num ||
        !isfinite(GRIPPER_TORQUE_THRESHOLD) || GRIPPER_TORQUE_THRESHOLD <= 0.0f) {
        return;
    }

    if (gripper->state != GRIPPER_CLOSING) {
        return;
    }

    if (fabsf(motor[gripper->left_motor_index].para.tor) >= GRIPPER_TORQUE_THRESHOLD &&
        fabsf(motor[gripper->right_motor_index].para.tor) >= GRIPPER_TORQUE_THRESHOLD) {
        gripper->grip_complete = 1U;
        gripper->state = GRIPPER_HOLDING;
    }
}

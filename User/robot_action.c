#include "robot_action.h"
#include "dm_motor_ctrl.h"
#include "dm_motor_drv.h"
#include "bsp_dji.h"
#include "app_laser.h"
#include <math.h>

/* 夹紧力矩阈值，单位 Nm；1.0f 为暂定值，需实测调整。 */
#define GRIPPER_TORQUE_THRESHOLD 1.0f
#define LIFT_MAX_SPEED 800.0f
#define LIFT_POSITION_DEADBAND 3.0f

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
    .lift.maximum =  400.0f,    //轴向上为正方向 单位mm
    .lift.minimum =  20.0f,
    .has_horizontal = 1U,
    .gripper = {
        .left_motor_index = Motor15,
        .right_motor_index = Motor12,
        .state = GRIPPER_UNKNOWN
    }
};

volatile uint8_t gripper_debug_command = 0U;

volatile float lift_debug_target_mm = 200.0f;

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
#define LIFT_MAX_SPEED 800.0f

uint8_t set_lift_target(station_t *station, float target_mm)
{
    float vel_set;
    float distance_mm;

    if (station == 0) {
        return 0U;
    }
    if (target_mm < station->lift.minimum || target_mm > station->lift.maximum) {
        motor_dji[1][2].target = 0.0f;
        return 0U;
    }

    /* 目标值先保存；即使激光暂时离线，也不能丢失目标。 */
    station->lift.target_position = target_mm;

    if (!lidar_is_online(LIDAR_0)) {
        motor_dji[1][2].target = 0.0f;
        return 0U;
    }

    distance_mm = (float)lidar_get_distance(LIDAR_0);
    if (distance_mm <= 0.0f) {
        motor_dji[1][2].target = 0.0f;
        return 0U;
    }

    station->lift.position = distance_mm;
    station->lift.position_valid = 1U;
    vel_set = -kp * (target_mm - distance_mm);
    if (fabsf(vel_set) > LIFT_MAX_SPEED) {
        vel_set = (vel_set > 0.0f) ? LIFT_MAX_SPEED : -LIFT_MAX_SPEED;
    }
    motor_dji[1][2].target = vel_set;
    return 1U;
}

void lift_update(station_t *station)
{
    uint16_t distance_mm;

    if (station == 0) {
        return;
    }

    /* LIDAR_1 竖直向下，直接把测距值作为升降位置（mm），不做零点/方向换算。
     * 只应对实际由 LIDAR_1 观测的那个 station 调用本函数。
     */
    if (!lidar_is_online(LIDAR_1)) {
        station->lift.position_valid = 0U;
       return;
    }

    distance_mm = lidar_get_distance(LIDAR_1);
    if (distance_mm == 0U) {
        station->lift.position_valid = 0U;
        return;
    }

    station->lift.position = (float)distance_mm;
    station->lift.position_valid = 1U;

}

void robot_action_debug_process(void)
{
    uint8_t command = gripper_debug_command;
    float target_mm = lift_debug_target_mm;

    if (target_mm >= 0.0f) {
        (void)set_lift_target(&station_g003, target_mm);
        lift_debug_target_mm = -1.0f;
    }

    if (station_g003.lift.target_position >= station_g003.lift.minimum &&
        station_g003.lift.target_position <= station_g003.lift.maximum) {
        (void)set_lift_target(&station_g003, station_g003.lift.target_position);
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

    /* 简易判据：左右反馈力矩的绝对值同时达到阈值。
     * 尚未加入反馈新鲜度、持续确认时间和超时处理。
     */
    if (fabsf(motor[gripper->left_motor_index].para.tor) >= GRIPPER_TORQUE_THRESHOLD &&
        fabsf(motor[gripper->right_motor_index].para.tor) >= GRIPPER_TORQUE_THRESHOLD) {
        gripper->grip_complete = 1U;
        gripper->state = GRIPPER_HOLDING;
    }
}

#include "robot_action.h"
#include "dm_motor_ctrl.h"
#include "dm_motor_drv.h"
#include <math.h>

/* 夹紧力矩阈值，单位 Nm；1.0f 为暂定值，需实测调整。 */
#define GRIPPER_TORQUE_THRESHOLD 1.0f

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
    .has_horizontal = 1U,
    .gripper = {
        .left_motor_index = Motor15,
        .right_motor_index = Motor12,
        .state = GRIPPER_UNKNOWN
    }
};

volatile uint8_t gripper_debug_command = 0U;

//左侧 速度正 面朝电机屁股为逆时针 即为往下夹



void gripper_close(gripper_t *gripper){
    if (gripper == 0 || gripper->left_motor_index >= num ||
        gripper->right_motor_index >= num) {
        return;
    }

    motor[gripper -> left_motor_index].ctrl.vel_set = 3.0f;
    motor[gripper -> right_motor_index].ctrl.vel_set = -3.0f;

    gripper->state = GRIPPER_CLOSING;
    gripper->grip_complete = 0U;
    gripper->release_complete = 0U;
}

void gripper_open(gripper_t *gripper){
    if (gripper == 0 || gripper->left_motor_index >= num ||
        gripper->right_motor_index >= num) {
        return;
    }

    // 释放方向与夹紧相反，速度幅值暂与夹紧保持一致。
    motor[gripper->left_motor_index].ctrl.vel_set = -3.0f;
    motor[gripper->right_motor_index].ctrl.vel_set = 3.0f;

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

void robot_action_debug_process(void)
{
    uint8_t command = gripper_debug_command;

    if (command == 0U) {
        return;
    }

    gripper_debug_command = 0U;

    if (command == 1U) {
        gripper_close(&station_g001.gripper);
    } else if (command == 2U) {
        gripper_open(&station_g001.gripper);
    } else if (command == 3U) {
        gripper_stop(&station_g001.gripper);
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

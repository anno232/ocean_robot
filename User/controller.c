#include "controller.h"
#include "main.h"
#include "uart_bsp.h"
#include "dm_motor_ctrl.h"
#include "bsp_dji.h"
#include "dm_motor_drv.h"



extern motor_dji_t motor_dji[3][8];




// 遥控器摇杆死区阈值，防止摇杆不归中误触 (具体值根据遥控器修正)
#define RC_DEADZONE      100
#define RC_TO_VEL(ch)    ((float)(ch) * 3.0f / 660.0f)   //这里可调最大速度大小
#define DJI_MOTOR_MAX_SPEED 1500.0f 

float rc_channel_to_velocity(int16_t ch)
{
    //死区判断
    if (ch > -RC_DEADZONE && ch < RC_DEADZONE) {
        return 0.0f;
    }

    float vel = RC_TO_VEL(ch);
    if (vel > 3.0f) {
        vel = 3.0f;
    } else if (vel < -3.0f) {
        vel = -3.0f;
    }
    return vel;
}



/**
 * @brief 将遥控器通道值映射为 DJI 电机速度
 * @param ch 遥控器通道值 (-660 ~ 660)
 * @return 映射后的电机速度 (-1500 ~ 1500)
 */ 
int16_t rc_to_dji_speed(int16_t ch)
{
    // 1. 死区处理
    if (ch > -RC_DEADZONE && ch < RC_DEADZONE) {
        return 0;
    }

    // 2. 线性映射: (ch / 660.0) * DJI_MOTOR_MAX_SPEED
    float speed = (float)ch * DJI_MOTOR_MAX_SPEED / 660.0f;

    // 3. 限幅保护
    if (speed > DJI_MOTOR_MAX_SPEED) {
        speed = DJI_MOTOR_MAX_SPEED;
    } else if (speed < -DJI_MOTOR_MAX_SPEED) {
        speed = -DJI_MOTOR_MAX_SPEED;
    }

    return (int16_t)speed;
}


// ... existing code ...

void speed_control(void)
{
    // 1. 初始化所有电机速度为 0
    for (int i = Motor1; i < num; i++) {
        motor[i].ctrl.vel_set = 0.0f;
    }

        motor_dji[1][0].target = 0;
        motor_dji[1][1].target = 0;
        motor_dji[1][2].target = 0;



  



    // 2. 读取开关状态并计算当前模式 (1-9)
    // 左开关 sw1: 1(上), 3(中), 2(下)
    // 右开关 sw2: 1(上), 3(中), 2(下)
    uint8_t left_sw  = rc_ctrl.sw1; 
    uint8_t right_sw = rc_ctrl.sw2;

    // 将物理开关值映射为逻辑索引: 1(上)->1, 3(中)->2, 2(下)->3
    uint8_t left_logical = (left_sw == 1) ? 1 : ((left_sw == 3) ? 2 : 3);
    uint8_t right_logical = (right_sw == 1) ? 1 : ((right_sw == 3) ? 2 : 3);

    // 计算组合模式: 1~9
    // 例如: 左上右上 -> 模式1, 左上右中 -> 模式2, ..., 左下右下 -> 模式9
    uint8_t current_mode = (left_logical - 1) * 3 + right_logical;

    // 3. 读取摇杆值并转换为速度
    float vel_ch3 = rc_channel_to_velocity(rc_ctrl.ch3); // 左摇杆上下
    float vel_ch2 = rc_channel_to_velocity(rc_ctrl.ch2); // 左摇杆左右
    float vel_ch1 = rc_channel_to_velocity(rc_ctrl.ch1); // 右摇杆上下
    float vel_ch0 = rc_channel_to_velocity(rc_ctrl.ch0); // 右摇杆左右


    int16_t vel_ch3_dji = rc_to_dji_speed(rc_ctrl.ch3); // 左摇杆上下
    int16_t vel_ch2_dji = rc_to_dji_speed(rc_ctrl.ch2); // 左摇杆左右
    int16_t vel_ch1_dji = rc_to_dji_speed(rc_ctrl.ch1); // 右摇杆上下
    int16_t vel_ch0_dji = rc_to_dji_speed(rc_ctrl.ch0); // 右摇杆左右
    // 4. 根据 9 种模式分配电机 (依据遥控器映射说明)
    switch (current_mode) {
        case 1: // sw1 == 1 && sw2 == 1: six-wheel drive
        {
            float wheel_vel = (float)rc_ctrl.ch3 / 660.0f;
            if (rc_ctrl.ch3 > -RC_DEADZONE && rc_ctrl.ch3 < RC_DEADZONE) {
                wheel_vel = 0.0f;
            }
            if (wheel_vel > 1.0f) {
                wheel_vel = 1.0f;
            } else if (wheel_vel < -1.0f) {
                wheel_vel = -1.0f;
            }

            motor[Motor1].ctrl.vel_set  =  wheel_vel; // G003 right
            motor[Motor4].ctrl.vel_set  = -wheel_vel; // G003 left
            motor[Motor6].ctrl.vel_set  =  wheel_vel; // G002 right
            motor[Motor9].ctrl.vel_set  = -wheel_vel; // G002 left
            motor[Motor11].ctrl.vel_set =  wheel_vel; // G001 right
            motor[Motor14].ctrl.vel_set = -wheel_vel; // G001 left
            break;
        }
        case 2: // 模式2：左开关上(1) + 右开关中(3) -> 电机调试
            motor[Motor6].ctrl.vel_set  = vel_ch3; // 左上下 -> Motor 6
            motor[Motor9].ctrl.vel_set  = -vel_ch1; // 右上下 -> Motor 9
            motor[Motor7].ctrl.vel_set  = vel_ch2; // 左左右 -> Motor 7
            motor[Motor10].ctrl.vel_set = -vel_ch0; // 右左右 -> Motor 10
            break;

        case 3: // 模式3：左开关上(1) + 右开关下(2) -> 越障测试
            motor[Motor3].ctrl.vel_set  = vel_ch3; // 左上下 -> Motor 3
            motor[Motor8].ctrl.vel_set  = vel_ch1; // 右上下 -> Motor 8
            motor[Motor13].ctrl.vel_set = -vel_ch2; // 左左右 -> Motor 13
            break;

        case 4: // 模式4：左开关中(3) + 右开关上(1) -> 电机调试
            motor[Motor11].ctrl.vel_set = vel_ch3; // 左上下 -> Motor 11
            motor[Motor14].ctrl.vel_set = -vel_ch1; // 右上下 -> Motor 14
            motor[Motor12].ctrl.vel_set = vel_ch2; // 左左右 -> Motor 12
            motor[Motor15].ctrl.vel_set = -vel_ch0; // 右左右 -> Motor 15
            break;

        case 5: // 模式5：左开关中(3) + 右开关中(3) -> 电机调试
            motor[Motor3].ctrl.vel_set  = vel_ch3; // 左上下 -> Motor 3
            motor[Motor8].ctrl.vel_set  = vel_ch1; // 右上下 -> Motor 8
            motor_dji[1][0].target = vel_ch2_dji;
        motor_dji[1][1].target = vel_ch0_dji; // 右左右 -> Motor 19
            break;

        case 6: // 模式6：左开关中(3) + 右开关下(2) -> 越障测试
            motor[Motor16].ctrl.vel_set = 10*vel_ch3; // 左上下 -> Motor 16
            motor[Motor17].ctrl.vel_set = 10*vel_ch1; // 右上下 -> Motor 17
            motor[Motor6].ctrl.vel_set  = vel_ch2; // 左左右 -> Motor 6, 9
            motor[Motor9].ctrl.vel_set  = -vel_ch2;
            motor[Motor1].ctrl.vel_set  = vel_ch0; // 右左右 -> Motor 1, 4
            motor[Motor4].ctrl.vel_set  = -vel_ch0;
            break;

        case 7: // 模式7：左开关下(2) + 右开关上(1) -> 电机调试
            motor[Motor16].ctrl.vel_set = 10*vel_ch3; // 左上下 -> Motor 16
            motor[Motor17].ctrl.vel_set = 10*vel_ch1; // 右上下 -> Motor 17
            motor[Motor13].ctrl.vel_set = -vel_ch2; // 左左右 -> Motor 13
            motor_dji[1][2].target = vel_ch0_dji;// 右左右 -> Motor 20
            break;

        case 8: // 模式8：左开关下(2) + 右开关中(3) -> 电机调试 (全驱动)
            // 左摇杆上下控制 6 个轮子 (1, 4, 6, 9, 11, 14)
            motor[Motor1].ctrl.vel_set  = vel_ch3;
            motor[Motor4].ctrl.vel_set  = -vel_ch3;
            motor[Motor6].ctrl.vel_set  = vel_ch3;
            motor[Motor9].ctrl.vel_set  = -vel_ch3;
            motor[Motor11].ctrl.vel_set = vel_ch3;
            motor[Motor14].ctrl.vel_set = -vel_ch3;
            // 右摇杆上下控制 (18, 19, 20)
            motor_dji[1][0].target = vel_ch1_dji;
            motor_dji[1][1].target = vel_ch1_dji;
            motor_dji[1][2].target = vel_ch1_dji;

            // 左摇杆左右控制 (3, 8, 13)
            motor[Motor3].ctrl.vel_set  = -vel_ch2;
            motor[Motor8].ctrl.vel_set  = -vel_ch2;
            motor[Motor13].ctrl.vel_set = -vel_ch2;
            // 右摇杆左右控制 (2, 7, 12, 5, 10, 15)
            motor[Motor2].ctrl.vel_set  = -vel_ch0;
            motor[Motor7].ctrl.vel_set  = -vel_ch0;
            motor[Motor12].ctrl.vel_set = -vel_ch0;
            motor[Motor5].ctrl.vel_set  = -vel_ch0;
            motor[Motor10].ctrl.vel_set = -vel_ch0;
            motor[Motor15].ctrl.vel_set = -vel_ch0;
            break;

        case 9: // 模式9：左开关下(2) + 右开关下(2) -> 越障测试
            motor_dji[1][0].target = -vel_ch3_dji;
            motor_dji[1][1].target = -vel_ch1_dji;
            motor_dji[1][2].target = -vel_ch0_dji;// 右左右 -> Motor 20
      

            motor[Motor11].ctrl.vel_set = vel_ch2; // 左左右 -> Motor 11, 14
            motor[Motor14].ctrl.vel_set = -vel_ch2;
           
            break;

        default:
            break;
    }
}

// ... existing code ...






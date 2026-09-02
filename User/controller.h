#ifndef __CONTROLLER_H__
#define __CONTROLLER_H__

#include "main.h"
#include "uart_bsp.h"
#include "dm_motor_drv.h"

/* ----------------------- 遥控器定义 ---------------------------------- */
#define RC_DEAD_ZONE        30              // 摇杆死区范围
#define RC_MAX_VALUE        660             // 遥控器最大值
#define RC_MIN_VALUE        (-RC_MAX_VALUE) // 遥控器最小值

/* ----------------------- 电机速度限制 -------------------------------- */
#define MOTOR_MAX_SPEED     3.0f            // 电机最大速度
#define MOTOR_MIN_SPEED     (-MOTOR_MAX_SPEED) // 电机最小速度

/* ----------------------- 控制模式定义 -------------------------------- */
typedef enum {
    CTRL_MODE_MANUAL = 0,   // 手动控制模式
    CTRL_MODE_AUTO = 1,     // 自动控制模式
    CTRL_MODE_STOP = 2      // 停止模式
} ctrl_mode_e;

/* ----------------------- 函数声明 ------------------------------------ */

void speed_control(void);
float rc_channel_to_velocity(int16_t ch);
int16_t rc_to_dji_speed(int16_t ch);


#endif /* __CONTROLLER_H__ */

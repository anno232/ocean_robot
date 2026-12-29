#ifndef ROBOT_ACTION_H
#define ROBOT_ACTION_H

#include "main.h"

#define GRIPPER_CMD_CLOSE 1
#define GRIPPER_CMD_OPEN  2
#define GRIPPER_CMD_STOP  3

/* 单个位置轴；具体单位按机构约定：升降/水平为长度，腕轴为 rad。 */
typedef enum {
    AXIS_LINEAR = 0,
    AXIS_ANGULAR
} axis_kind_t;

typedef enum {
    AXIS_MOTOR_UNSET = 0,
    AXIS_MOTOR_DM,
    AXIS_MOTOR_DJI
} axis_motor_type_t;

typedef enum {
    FEEDBACK_UNSET = 0,
    FEEDBACK_MOTOR,
    FEEDBACK_ENCODER,
    FEEDBACK_LASER
}feedback_source_t;

typedef struct {
    uint8_t axis_id;          // 1026 协议轴编号，0 表示尚未配置
    axis_kind_t kind;
    axis_motor_type_t motor_type;
    uint8_t motor_index;      // DM: MotorN；DJI: motor_dji 的 group * 8 + index
    feedback_source_t feedback_source;
    uint8_t feedback_index;   // 激光通道号或 encoder[0][index] 下标
    int8_t positive_direction;// +1/-1；0 表示尚未确认   
    float zero_offset;        // 传感器读数到轴坐标的零点偏移，单位 mm 或 rad
    uint8_t zero_reference_valid;
    float maximum_speed;      // mm/s 或 rad/s；0 表示尚未配置
    float drive_gain;         // 位置误差到电机速度指令的带符号增益，0 表示未标定
    float drive_speed_limit;  // 电机速度指令限幅：DJI 为 rpm，DM 为 rad/s
    int8_t homing_supported;  // -1 未确认，0 不支持，1 支持

    float position;           // 实际位置，单位 mm 或 rad
    float velocity;           // 实际速度，单位 mm/s 或 rad/s
    int64_t encoder_count;     // 原始编码器计数
    uint32_t received_ms;     // 位置反馈到达主控的时间，打包时换为 ns
    uint16_t error_code;
    float target_position;    // 目标位置，单位 mm 或 rad
    float target_speed_limit; // 本次动作请求的电机限速，0 表示只用本机上限
    float minimum;            // 最小允许位置，单位 mm 或 rad
    float maximum;            // 最大允许位置，单位 mm 或 rad
    float position_tolerance; // 到位误差容限，单位 mm 或 rad

    uint8_t position_valid;  // 1：位置反馈有效
    uint8_t velocity_valid;
    uint8_t encoder_valid;
    uint8_t homed;           // 1：已经建立实际零点参考
    uint8_t enabled;         // 1：已确认实际使能，不是使能请求
    uint8_t negative_limit;
    uint8_t positive_limit;
    uint8_t target_valid;
} axis_t;

typedef struct{
    uint8_t wrist_id;
    uint8_t motor_index; //折叠模块对应电机下标
    uint16_t angle;
}wrist_t;


typedef enum {
    GRIPPER_UNKNOWN = 0,     // 尚未确认状态；上电清零不表示已释放
    GRIPPER_CLOSING,
    GRIPPER_HOLDING,
    GRIPPER_RELEASING,
    GRIPPER_RELEASED
} gripper_state_t;

/* 对应 0x61 的 detector_code。 */
typedef enum {
    GRIP_DETECT_OK, GRIP_DETECT_WAIT, GRIP_DETECT_INVALID,
    GRIP_DETECT_TIMEOUT, GRIP_DETECT_LOST
} grip_detector_t;

/* 夹爪按固定力矩控制，不作为位置轴。 */
typedef struct {
    uint8_t left_motor_index;   // 左夹爪 motor[] 下标
    uint8_t right_motor_index;  // 右夹爪 motor[] 下标
    float left_close_speed;    // 左侧夹紧速度 rad/s，符号由安装方向决定
    float right_close_speed;   // 右侧夹紧速度 rad/s，张开用相反方向
    float close_torque_nm;     // 两侧夹紧确认阈值，Nm
    uint32_t confirm_ms;       // 力矩连续达标时间
    uint32_t release_ms;       // 张开运行时间
    uint32_t timeout_ms;       // 协议夹爪动作超时
    feedback_source_t feedback_source;//夹爪below激光
    uint8_t feedback_index;
    gripper_state_t state;
    uint8_t grip_complete;   //已夹紧         
    uint8_t release_complete;   //已释放
    uint8_t detector_timing;
    uint8_t feedback_valid;   // 两侧都收到新鲜力矩反馈
    uint8_t torque_reached;   // 两侧同时达到夹紧力矩
    uint32_t feedback_ms;
    uint8_t detector_valid;   // 本次抓牢判定有效
    grip_detector_t detector_code;
    uint32_t detected_ms;     // 本次判定使用的反馈时间
    uint32_t command_ms;
    uint32_t detector_since_tick;
    uint64_t action_host_session_id;
    uint64_t action_command_id;
} gripper_t;

/* 一整组机构：G001、G002、G003 均使用此类型。 */
typedef struct {
    uint8_t station_id;      // 1=G001，2=G002，3=G003
    uint8_t has_horizontal;  // G001 配置为 0，G002/G003 配置为 1

    axis_t horizontal;      // 水平轴，单位 mm；has_horizontal=0 时不得使用
    axis_t lift;            // 本组升降轴，位置、目标、行程和容差单位均为 mm
    axis_t wrist;           // 单电机折叠轴，单位 rad；position 来自独立编码器
    gripper_t gripper;      // 左右两个夹爪电机及抓牢状态
} station_t;

extern station_t station_g001;
extern station_t station_g002;
extern station_t station_g003;
station_t *robot_station_find(uint8_t station_id);
uint8_t robot_axis_station_id(uint8_t axis_id);

/* Keil Watch：1=G003 夹紧，2=G003 释放，3=停止。处理后自动清零。 */
extern volatile uint8_t gripper_debug_command;
/* Keil Watch 中写入目标高度(mm)；处理后自动恢复为 -1，当前用于 G003。 */
extern volatile float lift_debug_target_mm;
/* Keil Watch 中写入 G003 水平目标(mm)；处理后自动恢复为 -1。 */
extern volatile float horizontal_debug_target_mm;
uint8_t set_lift_target(station_t *station, float target_mm);
uint8_t set_horizontal_target(station_t *station, float target_mm);
uint8_t set_wrist_target(station_t *station, float target_rad);
uint8_t robot_action_axis_target_validate(uint8_t axis_id, int32_t target_scaled);
uint8_t robot_action_axis_target_start(uint8_t axis_id, int32_t target_scaled, uint32_t speed_limit_milli);
uint8_t robot_action_axis_target_poll(uint8_t axis_id);
void robot_action_axis_target_stop(uint8_t axis_id);
uint8_t robot_action_axis_home_validate(uint8_t axis_id);
uint8_t robot_action_axis_home_start(uint8_t axis_id);
uint8_t robot_action_axis_home_poll(uint8_t axis_id);
void all_data_update(void);
void robot_target_update(void);

void gripper_control(gripper_t *gripper, uint8_t command);
void robot_action_debug_process(void);
/* 升降绝对目标设置，单位 mm；返回 1=目标已接受，0=无效/越界。 */
/* 周期调用；需要两侧有效反馈连续达到力矩阈值后才确认夹紧。 */
void gripper_update(gripper_t *gripper);
uint8_t robot_action_gripper_supported(const gripper_t *gripper);
uint8_t robot_action_gripper_start(uint8_t station_id, uint8_t phase_code);
uint8_t robot_action_gripper_poll(uint8_t station_id);

/* 上述类型仅用于内部数据，不能直接 memcpy 作为串口协议报文。
 * 实例、电机映射和内部函数放在 robot_action.c 中。
 * 使用前须配置电机下标、轴类型、行程和容差；清零不代表配置完成。
 */
#endif

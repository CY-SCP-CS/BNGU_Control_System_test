//
// Created by 33140 on 2026/12/3.
//

#ifndef BNGU_CONTROL_SYSTEM_APP_ARMORED_CMD_H
#define BNGU_CONTROL_SYSTEM_APP_ARMORED_CMD_H

#include <stdint.h>

/** 离散请求，只在触发那一拍置位。 */
typedef enum {
    ARMORED_REQ_STAND          = 1U << 0,
    ARMORED_REQ_SIT            = 1U << 1,
    ARMORED_REQ_MIT_START      = 1U << 2,
    ARMORED_REQ_MIT_NEXT       = 1U << 3,
    ARMORED_REQ_TOGGLE_FRAME   = 1U << 4,
    ARMORED_REQ_ATTITUDE_RESET = 1U << 5,
} armored_req_t;

/** 整车控制源 */
typedef enum {
    ARMORED_SOURCE_STOP = 0,  // 停止
    ARMORED_SOURCE_DBUS,      // 遥控器控制
    ARMORED_SOURCE_PC,        // 小电脑控制旋转、云台
} armored_control_source_t;

/** 云台控制命令 */
typedef struct {
    uint8_t enable;       // 云台使能
    float yaw_rate_dps;   // 对地角速度，°/s
    float pitch_rate_dps; // 相对角速度，°/s，低头为正
} armored_gimbal_cmd_t;

/** 龙门架单轴控制模式 */
typedef enum {
    ARMORED_GANTRY_STOP = 0, // 停止，发送零电流
    ARMORED_GANTRY_RATE,     // 速度控制，零速保持目标位置
    ARMORED_GANTRY_POSITION, // 指定目标位置
} armored_gantry_mode_t;

/** 龙门架伸缩控制命令 */
typedef struct {
    armored_gantry_mode_t mode;

    float speed_rpm;       // 速度模式，伸出为正，缩回为负
    int32_t target_count;  // 位置模式，目标编码器计数
    float max_speed_rpm;   // 位置模式，最大规划转速
} armored_extension_cmd_t;

/** 龙门架升降控制命令 */
typedef struct {
    armored_gantry_mode_t mode;

    float speed_rpm;       // 速度模式，上升为正，下降为负
    int32_t target_count;  // 位置模式，目标编码器计数
} armored_lift_cmd_t;

/** 舵机控制命令 */
typedef struct {
    uint8_t enable;      // 为 0 时跳过 PWM 更新，保持上次脉宽
    uint16_t pulse1_us;  // 舵机1目标脉宽，μs
    uint16_t pulse2_us;  // 舵机2目标脉宽，μs
} armored_servo_cmd_t;

/** 拨盘与加速轮的持续使能请求，零值表示关闭。 */
typedef struct {
    uint8_t feeder_enable;
    uint8_t friction_enable;
} armored_launcher_cmd_t;

typedef struct {
    uint8_t enable;
    uint8_t follow_gimbal; // 1 由总控计算跟随角速度，0 直接使用 wz
    float vx;            // m/s，未做斜坡
    float vy;            // m/s
    float wz;            // rad/s
    float height_rate;   // mm/s
    float pitch_rate;    // deg/s
    float roll_rate;     // deg/s
    uint32_t req;        // armored_req_t 组合
} armored_chassis_cmd_t;

/** 操作手意图，不包含机构运行状态。 */
typedef struct {
    uint8_t valid;                    // 输入源在线
    armored_control_source_t source;  // 请求的控制源

    armored_chassis_cmd_t chassis;     // 底盘
    armored_gimbal_cmd_t gimbal;       // 云台
    armored_extension_cmd_t extension; // 伸缩
    armored_lift_cmd_t lift;           // 升降
    armored_servo_cmd_t servo;         // 舵机
    armored_launcher_cmd_t launcher;   // 拨盘和加速轮

} armored_cmd_t;

#endif // BNGU_CONTROL_SYSTEM_APP_ARMORED_CMD_H

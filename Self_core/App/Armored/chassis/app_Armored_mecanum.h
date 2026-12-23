//
// Created by 33140 on 2026/10/26.
//

#ifndef BNGU_CONTROL_SYSTEM_APP_ARMORED_MECANUM_C_H
#define BNGU_CONTROL_SYSTEM_APP_ARMORED_MECANUM_C_H

#include "Drv/Drv_motor/drv_motor.h"
#include "Lib/Lib_pid/lib_pid.h"

typedef struct {
    drv_motor_data_t motor_data;
    lib_pid_t pid;
    uint16_t feedback_id;
    int16_t send_current;
    float tar_omega_speed;
    uint32_t feedback_rx_us;  // 最近一帧有效反馈的 TIM2 时间戳
    uint8_t has_feedback;     // 是否已收到有效反馈
    int16_t submitted_current; // 最近一次成功提交的电流指令原始值

}M3508_wheel_drive;

extern uint32_t sendcurrent_tx_us; // 四轮电流帧最近一次成功提交的 TIM2 时间戳
extern uint8_t has_send_current;

/** 最近一次成功提交的四轮电流指令所对应的功率估算。 */
typedef struct {
    float power_w;
    uint32_t estimate_us; // 采集估算输入时的 TIM2 时间戳
    uint8_t valid;        // 四个轮子均已收到转速反馈
} armored_wheel_power_sample_t;

extern armored_wheel_power_sample_t armored_submitted_wheel_power;

/**
 * @brief 将麦轮电机初始化并且注册麦轮电机can回调
 */
void mecnum_init(void);

/**
 * @brief 检查四个麦轮最近一次有效反馈是否都在 10 ms 内。
 * @return 四轮均有反馈且未超时返回 1，否则返回 0。
 */
uint8_t mecanum_feedback_is_fresh(void);

/**
 * @brief 执行一次世界坐标系麦轮底盘控制：坐标转换、逆运动学解算、PID 计算及 CAN2 电流发送。
 * @param vx_world 世界坐标系 x 方向目标线速度，单位 m/s。
 * @param vy_world 世界坐标系 y 方向目标线速度，x方向从上往下看逆时针转90°方向为正 ，单位 m/s。
 * @param wz 底盘绕竖直 z 轴的目标角速度，单位 rad/s，从上往下看逆时针为正；
 * @param yaw 底盘当前偏航角，单位度；世界坐标系 +x 方向为零，逆时针为正。
 * @param pitch 底盘当前俯仰角，单位度，用于坡度前馈补偿。
 * @return CAN 发送状态：0 表示已接受发送，1 表示提交失败；不代表电调已收到或输入有效。
 * @note 调用前须启动 CAN2 并调用 mecnum_init()；当前 PID 按 4 ms 控制周期计算。
 *       任一输入为 NaN 或无穷大时，重置四路 PID、清零目标转速和发送电流，
 *       并尝试发送零电流帧，返回该次发送状态。
 */
uint8_t mecanum_ctrl_world(float vx_world, float vy_world, float wz,float yaw, float pitch);

/**
 * @brief 执行一次车体坐标系麦轮底盘控制：逆运动学解算、轮速限幅、PID 计算及 CAN2 电流发送。
 * @param vx_body 车体 x 方向目标线速度，向前为正，单位 m/s。
 * @param vy_body 车体 y 方向目标线速度，向左为正，单位 m/s。
 * @param wz 底盘绕竖直 z 轴的目标角速度，从上往下看逆时针为正，单位 rad/s。
 * @param pitch 底盘当前俯仰角，单位度，用于坡度前馈补偿。
 * @return CAN 发送状态：0 表示已接受发送，1 表示提交失败；不代表电调已收到或输入有效。
 * @note 调用前须启动 CAN2 并调用 mecnum_init()；当前 PID 按 4 ms 控制周期计算。
 *       与 mecanum_ctrl_world() 共用四路轮速 PID，每个控制周期只调用其中一个控制接口。
 *       任一输入为 NaN 或无穷大时，重置四路 PID、清零目标转速和发送电流，
 *       并尝试发送零电流帧，返回该次发送状态。
 */
uint8_t mecanum_ctrl_body(float vx_body, float vy_body, float wz, float pitch);

/**
 * @brief 根据航向误差计算底盘目标角速度，仅计算目标值，不发送电流。
 * @param error_deg 目标航向相对底盘当前航向的角度，单位 °，俯视逆时针为正。
 * @return 限幅后的目标角速度，单位 rad/s，俯视逆时针为正。
 *         误差为 NaN、无穷大或绝对值不超过死区时返回 0。
 * @note 超出死区时，仅对超出部分进行比例控制。
 */
float mecanum_heading_ctrl(float error_deg);

/**
 * @brief 清零四路目标转速和电流、重置 PID，并尝试发送零电流帧。
 * @return 0 表示发送已接受，1 表示未初始化或发送失败。
 */
uint8_t mecanum_stop(void);

#endif // BNGU_CONTROL_SYSTEM_APP_ARMORED_MECANUM_C_H

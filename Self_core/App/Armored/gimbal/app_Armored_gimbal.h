#ifndef BNGU_CONTROL_SYSTEM_APP_ARMORED_GIMBAL_H
#define BNGU_CONTROL_SYSTEM_APP_ARMORED_GIMBAL_H

#include <stdbool.h>

#include "Drv/Drv_imu/drv_imu.h"

#include "Config/armored/armored_cfg.h"

/* UART1 JustFloat：1 为底层 Pitch 调试，0 由 g_ctrl 发送十通道。 */
#ifndef GIMBAL_PITCH_VOFA_ENABLE
#define GIMBAL_PITCH_VOFA_ENABLE 0
#endif

/* 最近一次 Pitch 控制周期的观测值，仅读取，不参与控制。 */
typedef struct {
    float target_deg, actual_deg, error_deg;
    float cmd_current, feedback_current;
    float p, i, d, gravity, assist;
} armored_pitch_debug_t;

extern armored_pitch_debug_t armored_pitch_debug;

/* 摄像头 Pitch 实测位置，抬头时编码器读数减小。 */
#define HERO_PITCH_TOP_COUNT     2211U
#define HERO_PITCH_CENTER_COUNT  3053U
#define HERO_PITCH_BOTTOM_COUNT  3513U

/** 云台实际运行状态 */
typedef struct {
    /* 反馈就绪状态 */
    bool yaw_ready;
    bool pitch_ready;
    bool imu_ready;

    /* 车体 ZYX 姿态，独立于电机和跟随控制的就绪判断。 */
    bool attitude_valid;
    float imu_yaw_deg;
    float imu_pitch_deg;
    float imu_roll_deg;

    /* Yaw 反馈 */
    float yaw_relative_deg;  // 相对底盘角度，°
    float yaw_world_deg;     // 对地角度，°
    float yaw_relative_dps;  // 相对底盘角速度，°/s
    float yaw_world_dps;     // 对地角速度，°/s

    /* Pitch 反馈 */
    float pitch_deg;         // 相对机械中心角度，低头为正，°
    float pitch_rate_dps;    // 相对角速度，低头为正，°/s

} gimbal_status_t;

/** 获取云台反馈快照 */
void gimbal_get_status(gimbal_status_t *out);

/** 在 CAN2 启动后、IMU 标定前将 Yaw 编码器归零。 */
void app_armored_gimbal_yaw_home(void);

/** CAN2 启动后绑定已初始化的 IMU，初始化两轴 PID 并注册反馈。 */
void app_armored_gimbal_init(drv_imu_t *imu);

/** 系统测试入口，每 1 ms 调用一次，保留 DBUS 相对 Yaw 和 Pitch 控制。 */
void app_armored_gimbal_ctrl_1khz(void);

/**
 * @brief 自定义输入源时用此函数替代 app_armored_gimbal_ctrl_1khz()，两者不可同时调度。
 * @note 每 1 ms 调用一次，更新 IMU 并在周期中点查询 Yaw。
 * @return 每 4 ms 返回一次 true，此时每轴各调用一次单轴控制或停止接口，或调用一次双轴接口。
 */
bool app_armored_gimbal_tick_1khz(void);

/**
 * 单轴接口只发送本轴电流。返回值仅表示提交状态，不能判断输入是否有效或电调是否收到。
 * Pitch 常规电流只保留最新值，在有效反馈回调后定时 100 μs 提交 CAN2，停止时立即提交零电流。
 * 角速度按 4 ms 积分为位置目标。首次使能、停止后或切换坐标系时从实测角起步，
 * 同坐标系下零速保持上次限位后的目标。未收到本轴首帧或输入非有限时只停本轴。
 */

/**
 * @brief 相对底盘的 Yaw 目标变化速率 (°/s)，编码器读数增大为正。
 * @return CAN2 电流帧提交成功返回 0，提交失败返回 1。
 */
uint8_t gimbal_yaw_ctrl_rate(float yaw_rate_dps);

/**
 * @brief 相对机械中心的 Yaw 目标角 (°)，编码器读数增大为正。
 * @return CAN2 电流帧提交成功返回 0，提交失败返回 1。
 */
uint8_t gimbal_yaw_ctrl_angle(float yaw_deg);

/**
 * @brief 对地 Yaw 目标变化速率 (°/s)，正方向与 IMU 航向一致。
 * @return CAN2 电流帧提交成功返回 0，提交失败返回 1。
 * @note 两个世界系接口均假定 IMU 固定在近水平的底盘上，机械中心朝向车头。
 *       以 IMU 航向为基准，使用车体 Z 轴角速度加电机相对角速度反馈。
 *       未完成首次 IMU 更新或反馈非有限时只停 Yaw。超出机械行程时限制目标。
 */
uint8_t gimbal_yaw_ctrl_world_rate(float yaw_rate_dps);

/**
 * @brief 对地 Yaw 目标角 (°)，零点和正方向与 IMU 航向一致，角差按最短方向计算。
 * @return CAN2 电流帧提交成功返回 0，提交失败返回 1。
 */
uint8_t gimbal_yaw_ctrl_world_angle(float yaw_deg);

/**
 * @brief Pitch 目标变化速率 (°/s)，低头为正。
 * @note 最大 3500 count/s，接近目标方向的机械限位时按剩余行程减速。
 * @return 电流缓存成功返回 0，停止时返回零电流提交状态。
 */
uint8_t gimbal_pitch_ctrl_rate(float pitch_rate_dps);

/**
 * @brief 相对机械中心的 Pitch 目标角 (°)，低头为正。
 * @return 电流缓存成功返回 0，停止时返回零电流提交状态。
 */
uint8_t gimbal_pitch_ctrl_angle(float pitch_deg);

/**
 * @brief 仅重置 Yaw 目标和双环 PID，发送 Yaw 零电流。
 * @return CAN2 零电流帧提交成功返回 0，提交失败返回 1。
 */
uint8_t gimbal_yaw_stop(void);

/**
 * @brief 仅重置 Pitch 目标、位置控制器和速度滤波器，发送 Pitch 零电流。
 * @return CAN2 零电流帧提交成功返回 0，提交失败返回 1。
 */
uint8_t gimbal_pitch_stop(void);

/**
 * @brief 将目标角速度按 4 ms 积分为目标位置，执行限位、Yaw 双环和 Pitch PD 加重力前馈，发送 CAN2 电流。
 * @param yaw_rate_dps Yaw 目标变化速率，编码器读数增大为正，单位 °/s。
 * @param pitch_rate_dps Pitch 目标变化速率，低头为正，单位 °/s。
 * @return 两轴均接受指令返回 0，任一提交失败返回 1，不代表输入有效或电调已收到。
 * @note 首次使能或停止后从实测位置起步。与角度接口共用目标和 PID，零速保持上次目标。
 *       两种控制接口均按轴等待初始化后的首帧，未就绪的轴发送零电流。
 *       任一参数或换算结果非有限时调用 gimbal_stop()，返回该次发送状态。
 */
uint8_t gimbal_ctrl_rate(float yaw_rate_dps, float pitch_rate_dps);

/**
 * @brief 直接指定相对机械中心的角度，执行限位、Yaw 双环和 Pitch PD 加重力前馈，发送 CAN2 电流。
 * @param yaw_deg Yaw 目标角度，编码器读数增大为正，单位 °。
 * @param pitch_deg Pitch 目标角度，低头为正，单位 °。
 * @return 两轴均接受指令返回 0，任一提交失败返回 1。
 * @note 首帧和异常输入处理同 gimbal_ctrl_rate()。
 *       (0, 0) 指令请求回到机械中心，不执行启动回中流程。
 */
uint8_t gimbal_ctrl_angle(float yaw_deg, float pitch_deg);

/**
 * @brief 清除目标初始化标志，重置两轴控制器并尝试向两轴发送零电流。
 * @return 两轴零电流帧均提交成功返回 0，任一提交失败返回 1。
 */
uint8_t gimbal_stop(void);

/**
 * @brief 读取最近一次计算的 Pitch 电流指令。
 * @return Pitch 软限位后的电流指令值，停止后为 0。
 */
float app_armored_gimbal_get_pitch_current(void);

#endif

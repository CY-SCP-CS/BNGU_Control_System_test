//
// Created by 33140 on 2026/11/29.
//

#ifndef BNGU_CONTROL_SYSTEM_APP_ARMORED_EXTENSION_CTRL_H
#define BNGU_CONTROL_SYSTEM_APP_ARMORED_EXTENSION_CTRL_H

#include <stdbool.h>
#include <stdint.h>

#define EXTENSION_CTRL_PERIOD_MS  4U
#define EXTENSION_MIN_COUNT       0
#define EXTENSION_MAX_COUNT       926100
#define EXTENSION_MAX_SPEED_RPM   1000.0f
#define LIFT_MAX_COUNT            153850  // 云端暂定行程，待实车标定

/**
 * @brief CAN2 启动后调用一次，初始化伸缩和升降四台电机的 PID、控制状态和反馈回调，不发送电流。
 * @note 每侧电机以启动后的首帧为相对零点，无机械寻零。停止和模式切换保留累计位置。
 */
void app_armored_extension_init(void);

/** 可选的 1 ms 分频入口。每 4 次返回一次 true，仅用于通知调用方执行控制。 */
bool app_armored_extension_tick_1khz(void);

/**
 * @brief 将伸缩和升降的四路缓存电流合并为一帧 CAN2 0x200。
 * @return 0 表示提交成功，1 表示提交失败。
 * @note 每 4 ms 分别调用一个伸缩和一个升降接口，再调用本函数一次。
 *       单轴控制和停止只更新缓存，漏调某轴会沿用旧电流。两轴停止也要发送。
 */
uint8_t gantry_frame_send_currents(void);

/**
 * @brief 将有符号转子转速积分为公共位置目标，执行同步纠偏、双环 PID。
 * @param speed_rpm 伸出为正，收回为负，限幅到 ±1000 RPM。零速保持上次参考位置。
 * @note 每 4 ms 仅调用速度、定位或停止接口之一。未收到双侧首帧或参数非法时，
 *       两种运动接口均执行 extension_stop() 。
 */
void extension_ctrl_rate(float speed_rpm);

/**
 * @brief 从当前参考位置按三次插值平滑移动至指定位置，控制周期同上。
 * @param target_count 伸出位置，单位为转子累计编码器计数，自动限制在 0～926100。
 * @param max_speed_rpm 正的轨迹速度上限，最高 1000 RPM，不直接限制速度环目标值。
 * @note 每周期持续调用。当前轨迹结束后才受理新目标，期间不缓存命令。
 *       切换到速度模式或停止可中断轨迹，模式切换保留当前参考位置。
 */
void extension_ctrl_position(int32_t target_count, float max_speed_rpm);

/** 中断轨迹，清除伸缩 PID 和同步滤波状态，清零伸缩电流缓存。 */
void extension_stop(void);

/**
 * @brief 每 4 ms 将有符号转子转速积分为升降位置，执行双环控制和同步纠偏。
 * @param speed_rpm 上升为正，下降为负，限幅到 ±1000 RPM。零速保持上次目标。
 * @note 每周期仅调用一个升降接口。转速非有限或两侧首帧未齐时执行 lift_stop()。
 */
void lift_ctrl_rate(float speed_rpm);

/**
 * @brief 每 4 ms 直接设定升降位置，无插值和轨迹速度限制。反馈未齐时执行 lift_stop()。
 * @param target_count 上升为正，转子累计编码器计数，限幅到 0～153850。
 */
void lift_ctrl_position(int32_t target_count);

/**
 * @brief 清除升降目标、双环 PID 和同步滤波状态，清零升降电流缓存，不保持负载。
 */
void lift_stop(void);

#endif // BNGU_CONTROL_SYSTEM_APP_ARMORED_EXTENSION_CTRL_H

#ifndef BNGU_CONTROL_SYSTEM_APP_ARMORED_GIMBAL_H
#define BNGU_CONTROL_SYSTEM_APP_ARMORED_GIMBAL_H

#include <stdbool.h>

#include "Drv/Drv_imu/drv_imu.h"

#define HERO_YAW_FEEDBACK_ID   0x141U
#define HERO_PITCH_FEEDBACK_ID 0x206U

/* 摄像头 Pitch 实测位置，抬头时编码器读数减小。 */
#define HERO_PITCH_TOP_COUNT     3486U
#define HERO_PITCH_CENTER_COUNT  4465U
#define HERO_PITCH_BOTTOM_COUNT  4940U
#define HERO_PITCH_POSITION_DEADBAND_COUNT  3.0f

/** 在 CAN2 启动后、IMU 标定前将 Yaw 编码器归零。 */
void app_armored_gimbal_yaw_home(void);

/** 绑定已初始化的 IMU，并初始化 Hero 云台两轴的 PID 状态。 */
void app_armored_gimbal_init(drv_imu_t *imu);

/** Hero 云台 1 kHz 调度入口。 */
void app_armored_gimbal_ctrl_1khz(void);

/** 读取最近一次计算的 Pitch 电流指令。 */
float app_armored_gimbal_get_pitch_current(void);

#endif

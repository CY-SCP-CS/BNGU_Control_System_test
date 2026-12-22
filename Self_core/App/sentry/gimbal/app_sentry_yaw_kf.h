/**
 * @file    app_sentry_yaw_kf.h
 * @brief   双 yaw 运动学卡尔曼滤波器，角度单位 rad，角速度单位 rad/s。
 */
#ifndef APP_SENTRY_YAW_KF_H
#define APP_SENTRY_YAW_KF_H

#include <stdint.h>

typedef struct {
    float angle, rate;
    float p00, p01, p11; // 对称协方差矩阵的上三角。
} app_sentry_yaw_axis_kf_t;

typedef struct {
    app_sentry_yaw_axis_kf_t sight, joint;
    uint8_t ready, fault;
} app_sentry_yaw_kf_t;

/** @brief 1 kHz 更新视线和小关节估计，异常时丢弃历史，下帧重新对齐。 */
uint8_t app_sentry_yaw_kf_update(app_sentry_yaw_kf_t *kf, float yaw, float rate,
                                 float joint, float joint_rate);

#endif

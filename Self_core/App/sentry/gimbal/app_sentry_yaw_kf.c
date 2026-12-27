/**
 * @file    app_sentry_yaw_kf.c
 * @brief   视线与小关节分别使用角度、速度两路观测，不依赖电机动力学或 ESO。
 */
#include "project_cfg.h"
#if SENTRY_YAW_KF_ENABLED
#include "app_sentry_yaw_kf.h"
#include "lib_math.h"
#include <math.h>

/** @brief 匀速预测，按独立的角度和速度观测依次校正。 */
static uint8_t axis_update(app_sentry_yaw_axis_kf_t *s, uint8_t ready, float angle,
                           float rate, float angle_var, float rate_var, float accel_var)
{
    const float dt = 0.001f;
    if (!isfinite(angle) || !isfinite(rate)) return 0U;
    if (!ready) {
        *s = (app_sentry_yaw_axis_kf_t){angle, rate, angle_var, 0.0f, rate_var};
        return 1U;
    }

    /* 离散加速度噪声沿 [dt²/2, dt] 注入。 */
    const float q = accel_var * dt * dt;
    float a = s->p00 + dt * (2.0f*s->p01 + dt*(s->p11 + 0.25f*q));
    float b = s->p01 + dt*(s->p11 + 0.5f*q);
    float c = s->p11 + q;
    float predicted = s->angle + dt*s->rate;
    float innovation = lib_get_shortest_path(angle, predicted);
    float inv = 1.0f / (a + angle_var);
    s->angle = predicted + a*inv*innovation;
    s->rate += b*inv*innovation;
    c -= b*b*inv;
    a *= angle_var*inv;
    b *= angle_var*inv;

    innovation = rate - s->rate;
    inv = 1.0f / (c + rate_var);
    s->angle = lib_rad_norm(s->angle + b*inv*innovation);
    s->rate += c*inv*innovation;
    s->p00 = a - b*b*inv;
    s->p01 = b*rate_var*inv;
    s->p11 = c*rate_var*inv;
    return isfinite(s->angle) && isfinite(s->rate) && isfinite(s->p01)
        && isfinite(s->p00) && isfinite(s->p11) && s->p00 >= 0.0f && s->p11 >= 0.0f;
}

uint8_t app_sentry_yaw_kf_update(app_sentry_yaw_kf_t *kf, float yaw, float rate,
                                 float joint, float joint_rate)
{
    /* 试用方差依次为角度、速度、加速度，需用实机噪声和动态数据复核。 */
    if (!axis_update(&kf->sight, kf->ready, yaw, rate, 1e-6f, 4e-4f, 400.0f)
        || !axis_update(&kf->joint, kf->ready, joint, joint_rate, 2.5e-7f, 2.5e-3f, 2500.0f)) {
        *kf = (app_sentry_yaw_kf_t){.fault = 1U};
        return 0U;
    }
    kf->ready = 1U;
    kf->fault = 0U;
    return 1U;
}
#endif

/* 原辨识流程占位；当前 LQR/LQI 试用默认包含 app_sentry_yaw_lq_trial_config.h。
 * 可用 tools/design_yaw_lq.py 生成的同名文件替换。
 * Q/R=0 不是有效最优控制权重，gains_ready=0 时选择 LQR/LQI 仍回退 PID。
 * 只在 app_sentry_gimbal.c 中包含。 */
#ifndef APP_SENTRY_YAW_LQ_CONFIG_H
#define APP_SENTRY_YAW_LQ_CONFIG_H
static const app_sentry_yaw_lq_config_t s_yaw_lq_config = {
    .q_lqr = {{0}},
    .q_lqi = {{0}},
    .r = {{0}},
    .k_lqr = {{0}},
    .k_lqi = {{0}},
    .integral_limit = {0.3f, 0.3f},
    .gains_ready = 0U,
};
#endif

/**
 * @file    app_sentry_yaw_mpc.h
 * @brief   双 yaw 外层参考规划接口，求解器不访问电机和 CAN。
 */
#ifndef APP_SENTRY_YAW_MPC_H
#define APP_SENTRY_YAW_MPC_H

#include "app_sentry_yaw_lq.h"

typedef struct {
    float offset[2];       // 视线和小关节参考修正，rad。
    uint32_t elapsed_us;   // 从采样到求解结束的时间，含中断抢占。
    uint32_t peak_us;
    uint32_t solved, failed, expired;
    uint8_t iterations;
    uint8_t valid, applied, model_mismatch;
} app_sentry_yaw_mpc_debug_t;

/** @brief 清除参考和待处理请求，使复位前的计算结果失效。 */
void app_sentry_yaw_mpc_reset(void);

/** @brief 1 kHz 内环提交误差状态，接收可用的参考修正。 */
void app_sentry_yaw_mpc_update(const app_sentry_yaw_lq_config_t *cfg, float error[4],
                               float target, float rate, uint32_t now_us);

/** @brief 主循环每次至多执行一次 ADMM 迭代。 */
void app_sentry_yaw_mpc_process(void);

/** @brief 在控制中断中读取规划统计。 */
app_sentry_yaw_mpc_debug_t app_sentry_yaw_mpc_debug(void);

#endif

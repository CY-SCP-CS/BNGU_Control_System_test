/** 双 yaw 的离线 LQR/LQI 参数与调试状态；无需在 1 kHz 中求 Riccati 方程。 */
#ifndef APP_SENTRY_YAW_LQ_H
#define APP_SENTRY_YAW_LQ_H
#include <stdint.h>

/* x=[wrap(yaw-reference), small_joint_angle, large_ground_rate-rate_feedforward*reference_rate,
 *    small_joint_rate]; u=[large,small]，均为统一机械正方向的 CAN 指令单位。
 * z=integral([x0,x1])，LQI 使用 [x,z]，u=-K[x,z]。 */
typedef struct {
    float q_lqr[4][4];
    float q_lqi[6][6];
    float r[2][2];
    float k_lqr[2][4];
    float k_lqi[2][6];
    float integral_limit[2]; // rad*s；正值。
    float integral_output_limit[2]; // CAN units; 0 disables this additional bound.
    float rate_feedforward; // 0=PID-like measured-rate damping, 1=full rate-error feedback.
    uint8_t gains_ready; // 辨识、离散设计、校验 K 后才能置 1；否则回退 PID。
} app_sentry_yaw_lq_config_t;

typedef struct {
    float x[4];
    float integral[2];
    float raw[2];
    float applied[2]; // 限幅/软限位后，尚未乘电机方向。
    uint8_t active_algorithm;
    uint8_t configured;
    uint8_t saturated;
    uint8_t fault; // 非有限状态/运算；本周期双 yaw 零输出。
} app_sentry_yaw_lq_state_t;
#endif

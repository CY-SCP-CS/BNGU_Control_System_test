/**
 * @file    app_sentry_yaw_mpc_solver.h
 * @brief   TinyMPC 盒约束求解内核，固定四状态、两输入，单精度静态工作区。
 * @note    使用 TinyMPC 1.0.0 生成的稳态 Riccati 缓存，固定 rho=1。
 *          仅由外层规划器包含，不依赖 HAL、时钟或电机接口。
 */
#ifndef APP_SENTRY_YAW_MPC_SOLVER_H
#define APP_SENTRY_YAW_MPC_SOLVER_H

#include <math.h>
#include <stdint.h>
#include <string.h>
#include "app_sentry_yaw_mpc_cache.h"

#define YAW_MPC_STEPS (SENTRY_YAW_TINYMPC_HZ / 10)
#define YAW_MPC_TOL   0.001f // 原始残差和对偶残差的无穷范数阈值。

typedef struct {
    float value, dual; // 盒约束投影值和缩放对偶变量。
} yaw_mpc_box_t;

typedef struct {
    yaw_mpc_box_t state[YAW_MPC_STEPS + 1][4];
    yaw_mpc_box_t input[YAW_MPC_STEPS][2];
    float d[YAW_MPC_STEPS][2]; // 反向递推得到的前馈项。
    float x0[4], rate;
    uint8_t iterations;
} yaw_mpc_solver_t;

/** @brief 独立冷启动，速度坐标与离线设计一致，避免复用旧目标的对偶量。 */
static inline void yaw_mpc_start(yaw_mpc_solver_t *s, const float error[4], float rate)
{
    memset(s, 0, sizeof(*s));
    s->x0[0] = error[0];
    s->x0[1] = error[1];
    s->x0[2] = 0.1f * error[2];
    s->x0[3] = 0.1f * error[3];
    s->rate = rate;
}

/** @brief 反向递推线性项，p 只保留下一节点的值。 */
static inline void yaw_mpc_backward(yaw_mpc_solver_t *s)
{
    float p[4];
    for (unsigned j = 0; j < 4; ++j) {
        const yaw_mpc_box_t *box = &s->state[YAW_MPC_STEPS][j];
        p[j] = box->dual - box->value;
    }
    for (int i = YAW_MPC_STEPS - 1; i >= 0; --i) {
        float r[2], h[2], prev[4];
        for (unsigned j = 0; j < 2; ++j) {
            r[j] = s->input[i][j].dual - s->input[i][j].value;
            h[j] = r[j] + s_mpc_bpf[j]*s->rate;
            for (unsigned k = 0; k < 4; ++k) h[j] += s_mpc_b[k][j]*p[k];
        }
        for (unsigned j = 0; j < 2; ++j)
            s->d[i][j] = s_mpc_inv[j][0]*h[0] + s_mpc_inv[j][1]*h[1];
        if (i == 0) break;
        for (unsigned j = 0; j < 4; ++j) {
            prev[j] = s->state[i][j].dual - s->state[i][j].value + s_mpc_apf[j]*s->rate
                    - s_mpc_k[0][j]*r[0] - s_mpc_k[1][j]*r[1];
            for (unsigned k = 0; k < 4; ++k) prev[j] += s_mpc_loop_t[j][k]*p[k];
        }
        memcpy(p, prev, sizeof(p));
    }
}

/** @brief 投影到对称区间，并合并原始残差和对偶残差。 */
static inline float yaw_mpc_project(yaw_mpc_box_t *box, float x, float bound)
{
    float old = box->value;
    float v = x + box->dual;
    if (!isfinite(v)) return INFINITY;
    box->value = fmaxf(-bound, fminf(bound, v));
    box->dual = v - box->value;
    return fmaxf(fabsf(x - box->value), fabsf(old - box->value));
}

/** @brief 一次 ADMM 迭代。返回 1 表示收敛，0 表示继续，-1 表示数值异常。 */
static inline int yaw_mpc_iterate(yaw_mpc_solver_t *s, float joint_limit)
{
    /* 规划变量是视线和小关节的参考偏移，单位 rad，不是电流。 */
    static const float bound[2] = {0.12f, 0.10f};
    float x[4], residual = 0.0f;
    memcpy(x, s->x0, sizeof(x));
    yaw_mpc_backward(s);
    ++s->iterations;
    for (unsigned i = 0; i <= YAW_MPC_STEPS; ++i) {
        for (unsigned j = 0; j < 4; ++j) {
            float limit = j == 1 ? joint_limit : 1e6f;
            residual = fmaxf(residual, yaw_mpc_project(&s->state[i][j], x[j], limit));
        }
        if (i == YAW_MPC_STEPS) break;
        float u[2], next[4];
        for (unsigned j = 0; j < 2; ++j) {
            u[j] = -s->d[i][j];
            for (unsigned k = 0; k < 4; ++k) u[j] -= s_mpc_k[j][k]*x[k];
            residual = fmaxf(residual, yaw_mpc_project(&s->input[i][j], u[j], bound[j]));
        }
        for (unsigned j = 0; j < 4; ++j) {
            next[j] = s_mpc_b[j][0]*u[0] + s_mpc_b[j][1]*u[1] + s_mpc_f[j]*s->rate;
            for (unsigned k = 0; k < 4; ++k) next[j] += s_mpc_a[j][k]*x[k];
        }
        memcpy(x, next, sizeof(x));
    }
    if (!isfinite(residual)) return -1;
    return residual < YAW_MPC_TOL;
}
#endif

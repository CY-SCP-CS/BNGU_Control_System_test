/**
 * @file    app_sentry_yaw_mpc.c
 * @brief   双 yaw 外环调度，主循环求解，1 kHz 控制中断只提交状态和读取参考。
 * @note    请求按周期覆盖，过期或未收敛时直接使用原 LQR 目标。
 */
#include "project_cfg.h"
#if SENTRY_YAW_MPC_ENABLED
#include "app_sentry_yaw_mpc.h"
#include "app_sentry_yaw_mpc_solver.h"
#include "app_sentry_common.h"
#include "bsp_tim.h"

#define YAW_MPC_PERIOD_US (1000000U / SENTRY_YAW_TINYMPC_HZ)
#define YAW_MPC_JOINT_MAX (SENTRY_GIMBAL_S_YAW_LIMIT - 0.5f*SENTRY_GIMBAL_S_YAW_SOFT_ZONE)

typedef struct {
    float error[4], target, rate;
    uint32_t sample_us;
} yaw_mpc_request_t;

/* 中断写入最新请求，主循环在短临界区内复制和发布。复位不触碰正在计算的工作区。 */
static volatile yaw_mpc_request_t s_request;
static volatile uint32_t s_generation;
static volatile uint8_t s_pending;
static volatile app_sentry_yaw_mpc_debug_t s_debug;
static volatile uint32_t s_result_us;
static volatile float s_result_target, s_result_rate;
static uint8_t s_started;
static uint8_t s_ticks;
static uint32_t s_last_tick_us;

void app_sentry_yaw_mpc_reset(void)
{
    ++s_generation;
    s_started = 0U;
    s_pending = 0U;
    s_debug.valid = s_debug.applied = 0U;
    s_debug.offset[0] = s_debug.offset[1] = 0.0f;
}

app_sentry_yaw_mpc_debug_t app_sentry_yaw_mpc_debug(void)
{
    return s_debug;
}

/** @brief 检查目标是否仍沿原轨迹运动，跨 ±π 时按最短角差判断。 */
static uint8_t target_changed(float target, float rate, float old_target, float old_rate,
                              uint32_t age_us)
{
    float predicted = old_target + old_rate*(1e-6f*age_us);
    return fabsf(rate - old_rate) > 0.25f
        || fabsf(lib_get_shortest_path(target, predicted)) > 0.05f;
}

void app_sentry_yaw_mpc_update(const app_sentry_yaw_lq_config_t *cfg, float error[4],
                               float target, float rate, uint32_t now_us)
{
    s_debug.applied = 0U;
    if (!s_started) {
        /* 自定义 LQR 更换增益后必须重算外环缓存。 */
        s_debug.model_mismatch = !cfg->gains_ready || cfg->rate_feedforward != s_mpc_ff
            || memcmp(cfg->k_lqr, s_mpc_inner_k, sizeof(s_mpc_inner_k)) != 0;
        if (s_debug.model_mismatch) return;
    } else if (now_us == s_last_tick_us) {
        /* TIM2 未运行时不能判断解的新鲜度。 */
        app_sentry_yaw_mpc_reset();
        return;
    }
    s_last_tick_us = now_us;
    if (!isfinite(target) || !isfinite(rate) || !isfinite(error[0]) || !isfinite(error[1])
        || !isfinite(error[2]) || !isfinite(error[3]) || fabsf(error[1]) >= YAW_MPC_JOINT_MAX) {
        app_sentry_yaw_mpc_reset();
        return;
    }
    uint32_t age = now_us - s_request.sample_us;
    if (s_started && target_changed(target, rate, s_request.target, s_request.rate, age))
        app_sentry_yaw_mpc_reset();

    /* 以 TIM14 分频发布，避免采样位置抖动几微秒就多等一个控制周期。 */
    if (!s_started || ++s_ticks >= 1000U / SENTRY_YAW_TINYMPC_HZ || age >= YAW_MPC_PERIOD_US) {
        if (s_pending) {
            ++s_debug.expired;
            s_debug.valid = 0U;
        }
        ++s_generation;
        s_ticks = 0U;
        s_request = (yaw_mpc_request_t){{error[0], error[1], error[2], error[3]},
                                         target, rate, now_us};
        s_started = s_pending = 1U;
    }

    /* 上一有效解最多保持到下一次规划截止，目标突变立即撤销。 */
    age = now_us - s_result_us;
    if (s_debug.valid && (age >= 2U*YAW_MPC_PERIOD_US
        || target_changed(target, rate, s_result_target, s_result_rate, age)))
        s_debug.valid = 0U;
#if SENTRY_YAW_TINYMPC_MODE == SENTRY_YAW_APPLY
    if (s_debug.valid) {
        error[0] -= s_debug.offset[0];
        error[1] -= s_debug.offset[1];
        s_debug.applied = 1U;
    }
#endif
}

void app_sentry_yaw_mpc_process(void)
{
    static yaw_mpc_solver_t solver;
    static uint32_t generation;
    static yaw_mpc_request_t job;
    if (!s_pending) return;

    uint32_t irq = __get_PRIMASK();
    __disable_irq();
    if (!s_pending) {
        __set_PRIMASK(irq);
        return;
    }
    uint8_t start = generation != s_generation;
    if (start) {
        job = s_request;
        generation = s_generation;
    }
    __set_PRIMASK(irq);

    if (start) yaw_mpc_start(&solver, job.error, job.rate);
    int status = 0;
    if ((uint32_t)(bsp_tim_get_tick_us() - job.sample_us) < YAW_MPC_PERIOD_US)
        status = yaw_mpc_iterate(&solver, YAW_MPC_JOINT_MAX);

    irq = __get_PRIMASK();
    __disable_irq();
    /* 迭代期间可能发生急停、切换命令源、CAN 拒发或下一次采样。 */
    if (generation == s_generation && s_pending) {
        uint32_t elapsed = bsp_tim_get_tick_us() - job.sample_us;
        if (elapsed >= YAW_MPC_PERIOD_US || status || solver.iterations >= SENTRY_YAW_TINYMPC_MAX_ITER) {
            s_pending = 0U;
            s_debug.elapsed_us = elapsed;
            if (elapsed > s_debug.peak_us) s_debug.peak_us = elapsed;
            s_debug.iterations = solver.iterations;
            s_debug.valid = 0U;
            if (elapsed >= YAW_MPC_PERIOD_US) {
                ++s_debug.expired;
            } else if (status != 1) {
                ++s_debug.failed;
            } else {
                ++s_debug.solved;
                s_result_us = job.sample_us;
                s_result_target = job.target;
                s_result_rate = job.rate;
                s_debug.offset[0] = solver.input[0][0].value;
                s_debug.offset[1] = solver.input[0][1].value;
                s_debug.valid = 1U;
            }
        }
    }
    __set_PRIMASK(irq);
}
#endif

/**
 * @file    test_runtime.c
 * @brief   验证双 yaw 的时间回绕、超时、取消、观测隔离与滤波异常恢复。
 */
#include "project_cfg.h"
#include "app_sentry_yaw_mpc.h"
#include "app_sentry_yaw_lq_trial_config.h"
#include "app_sentry_yaw_kf.h"
#include "app_sentry_yaw_eso.h"
#include "app_sentry_yaw_eso_config.h"
#include "lib_math.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CHECK(x) do { if (!(x)) { fprintf(stderr, "Line %d: %s\n", __LINE__, #x); abort(); } } while (0)

uint32_t test_irq;
static uint32_t now;
static uint8_t cancel;

uint32_t bsp_tim_get_tick_us(void)
{
    if (cancel && !test_irq) {
        cancel = 0;
        app_sentry_yaw_mpc_reset();
    }
    return now;
}

static void run_solver(void)
{
    for (int i = 0; i < 20; ++i) {
        app_sentry_yaw_mpc_process();
        CHECK(!test_irq);
    }
}

static void test_planner(void)
{
    const unsigned period = 1000000U / SENTRY_YAW_TINYMPC_HZ;
    float e[4] = {-0.08f, 0.02f, 0.1f, -0.2f};
    now = UINT32_MAX-200U;
    app_sentry_yaw_mpc_reset();
    app_sentry_yaw_lq_config_t bad = s_yaw_lq_config;
    bad.k_lqr[0][0] += 1.0f;
    app_sentry_yaw_mpc_update(&bad, e, 0, 0, now);
    CHECK(app_sentry_yaw_mpc_debug().model_mismatch);
    app_sentry_yaw_mpc_update(&s_yaw_lq_config, e, 0, 0, now);
    now += 300;
    run_solver();
    app_sentry_yaw_mpc_debug_t d = app_sentry_yaw_mpc_debug();
    CHECK(d.valid && d.solved == 1 && d.elapsed_us == 300 && fabsf(d.offset[0]) > 0.001f);
    app_sentry_yaw_mpc_update(&s_yaw_lq_config, e, 0, 0, now);
#if SENTRY_YAW_TINYMPC_MODE == SENTRY_YAW_APPLY
    CHECK(app_sentry_yaw_mpc_debug().applied && fabsf(e[0]+0.08f+d.offset[0]) < 1e-6f);
#else
    CHECK(!app_sentry_yaw_mpc_debug().applied && e[0] == -0.08f);
#endif
    now += 1000;
    app_sentry_yaw_mpc_update(&s_yaw_lq_config, e, 1, 0, now);
    CHECK(!app_sentry_yaw_mpc_debug().valid);
    now += period;
    run_solver();
    CHECK(app_sentry_yaw_mpc_debug().expired == 1 && !app_sentry_yaw_mpc_debug().valid);
    app_sentry_yaw_mpc_update(&s_yaw_lq_config, e, 1, 0, now);
    cancel = 1;
    run_solver();
    CHECK(!app_sentry_yaw_mpc_debug().valid && app_sentry_yaw_mpc_debug().solved == 1);
    e[1] = 0.75f;
    app_sentry_yaw_mpc_update(&s_yaw_lq_config, e, 1, 0, now);
    run_solver();
    CHECK(!app_sentry_yaw_mpc_debug().valid);
    e[1] = 0;
    e[0] = NAN;
    app_sentry_yaw_mpc_update(&s_yaw_lq_config, e, 1, 0, now);
    run_solver();
    CHECK(!app_sentry_yaw_mpc_debug().valid);

    /* 高速冲向边界，下一预测节点已不可行，禁止使用未收敛的投影值。 */
    float outward[4] = {0, 0.69f, 0, 5.0f};
    now += 1000;
    app_sentry_yaw_mpc_update(&s_yaw_lq_config, outward, 0, 0, now);
    run_solver();
    d = app_sentry_yaw_mpc_debug();
    CHECK(d.failed == 1 && !d.valid && !d.applied && d.iterations == 20);

    /* TIM2 停止时，即使后台还能计算也不允许继续沿用参考。 */
    app_sentry_yaw_mpc_reset();
    float stationary[4] = {0};
    app_sentry_yaw_mpc_update(&s_yaw_lq_config, stationary, 0, 0, now);
    run_solver();
    CHECK(app_sentry_yaw_mpc_debug().valid);
    app_sentry_yaw_mpc_update(&s_yaw_lq_config, stationary, 0, 0, now);
    CHECK(!app_sentry_yaw_mpc_debug().valid && !app_sentry_yaw_mpc_debug().applied);
}

/** @brief 每毫秒计算 LQR 后推进名义模型，外环在下一拍起才可能影响反馈。 */
static void test_tracking(void)
{
    app_sentry_yaw_mpc_reset();
    app_sentry_yaw_mpc_debug_t before = app_sentry_yaw_mpc_debug();
    app_sentry_yaw_kf_t kf = {0};
    float x[4] = {-0.15f, 0, 0, 0};
    unsigned applied = 0;
    for (unsigned ms = 0; ms < 2000; ++ms) {
        now = 1000U*ms + ms%3U;
        float e[4];
        memcpy(e, x, sizeof(e));
        CHECK(app_sentry_yaw_kf_update(&kf, x[0], x[2]+x[3], x[1], x[3]));
#if SENTRY_YAW_KF_MODE == SENTRY_YAW_APPLY
        e[0] = kf.sight.angle;
        e[1] = kf.joint.angle;
        e[2] = kf.sight.rate - kf.joint.rate;
        e[3] = kf.joint.rate;
#endif
        app_sentry_yaw_mpc_update(&s_yaw_lq_config, e, 0, 0, now);
        applied += app_sentry_yaw_mpc_debug().applied;
        float u[2] = {0}, next[4] = {0};
        for (unsigned i = 0; i < 2; ++i) {
            for (unsigned j = 0; j < 4; ++j) u[i] -= s_yaw_lq_config.k_lqr[i][j]*e[j];
            CHECK(fabsf(u[i]) < 16384.0f);
        }
        for (unsigned i = 0; i < 4; ++i) {
            for (unsigned j = 0; j < 4; ++j) next[i] += s_yaw_eso_config.a[i][j]*x[j];
            for (unsigned j = 0; j < 2; ++j) next[i] += s_yaw_eso_config.b[i][j]*u[j];
        }
        memcpy(x, next, sizeof(x));
        run_solver();
    }
    app_sentry_yaw_mpc_debug_t after = app_sentry_yaw_mpc_debug();
    CHECK(after.solved-before.solved + after.failed-before.failed == 2*SENTRY_YAW_TINYMPC_HZ);
    CHECK(after.expired == before.expired && after.solved > before.solved);
    CHECK((applied > 0) == (SENTRY_YAW_TINYMPC_MODE == SENTRY_YAW_APPLY));
    CHECK(fabsf(x[0]) < 0.01f && fabsf(x[1]) < 0.01f);
}

int main(void)
{
    app_sentry_yaw_kf_t kf = {0};
    CHECK(app_sentry_yaw_kf_update(&kf, LIB_PI-.001f, 2, 0, 0));
    CHECK(app_sentry_yaw_kf_update(&kf, -LIB_PI+.001f, 2, 0, 0));
    CHECK(fabsf(kf.sight.angle) > 3.13f && fabsf(kf.sight.rate-2) < 0.01f);
    for (int i=0; i<10000; ++i)
        CHECK(app_sentry_yaw_kf_update(&kf, 0.3f, 0, 0.1f, 0));
    CHECK(fabsf(kf.sight.angle-0.3f)<1e-4f && fabsf(kf.joint.angle-0.1f)<1e-4f);
    CHECK(!app_sentry_yaw_kf_update(&kf, NAN, 0, 0, 0) && kf.fault && !kf.ready);
    CHECK(app_sentry_yaw_kf_update(&kf, 1, 0, 0, 0) && kf.sight.angle==1);
    test_planner();
    test_tracking();
    return 0;
}

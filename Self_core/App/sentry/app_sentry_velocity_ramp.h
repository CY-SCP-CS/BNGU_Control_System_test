/* 平移斜坡只在云台输入参考系中执行，再做云台->底盘坐标变换。
 * 底盘接收的 vx/vy 已完成规划，不能再次按车体系分量限速。
 */
#ifndef APP_SENTRY_VELOCITY_RAMP_H
#define APP_SENTRY_VELOCITY_RAMP_H
#include "app_sentry_common.h"
#include <math.h>
typedef struct {
    float x, y;
    float rotation_speed; /* 仅用于模式判断，与底盘旋转斜坡使用相同变化率。 */
    uint8_t spin_bypass;
} app_sentry_velocity_ramp_t;
static inline void app_sentry_velocity_ramp_update(app_sentry_velocity_ramp_t *state,
                                                   float x, float y, float dt)
{
#if SENTRY_CHASSIS_RAMP_ENABLE
    float dx = x - state->x, dy = y - state->y;
    float distance = sqrtf(dx*dx + dy*dy);
    float step = (dx*state->x+dy*state->y<0 ? SENTRY_CHASSIS_LINEAR_DECEL_MM_S2 : SENTRY_CHASSIS_LINEAR_ACCEL_MM_S2)*dt;
    if (distance > step) {
        state->x += dx * (step / distance);
        state->y += dy * (step / distance);
    } else {
        state->x = x; state->y = y;
    }
#else
    (void)dt;
    state->x = x; state->y = y;
#endif
}

/* 普通直行保留平移斜坡，小陀螺时实时通过平移指令。
 * 旁路时同步保存输出，重新启用斜坡时从当前输出接管。
 */
static inline void app_sentry_velocity_ramp_update_for_motion(
    app_sentry_velocity_ramp_t *state, float x, float y, float omega, float dt)
{
#if SENTRY_CHASSIS_RAMP_ENABLE && SENTRY_CHASSIS_SPIN_BYPASS_ENABLE
    omega = lib_clamp(omega, -SENTRY_CHASSIS_VW_TAR_SPEED_MAX, SENTRY_CHASSIS_VW_TAR_SPEED_MAX);
    float delta=omega-state->rotation_speed;
    float angular_step = (delta*state->rotation_speed<0 ? SENTRY_CHASSIS_ANGULAR_DECEL_RAD_S2 : SENTRY_CHASSIS_ANGULAR_ACCEL_RAD_S2)*dt;
    state->rotation_speed += lib_clamp(omega - state->rotation_speed,
                                       -angular_step, angular_step);
    /* 松开旋转指令后，仍在旋转减速阶段时继续旁路。 */
    float activity = fmaxf(fabsf(omega), fabsf(state->rotation_speed));
    if (activity >= SENTRY_CHASSIS_SPIN_ENTER_RAD_S) state->spin_bypass = 1U;
    else if (activity <= SENTRY_CHASSIS_SPIN_EXIT_RAD_S) state->spin_bypass = 0U;
    if (state->spin_bypass) {
        state->x = x; state->y = y;
        return;
    }
#else
    (void)omega;
#endif
    app_sentry_velocity_ramp_update(state, x, y, dt);
}
#endif

/* TEMP_CHASSIS_VOFA: remove this header and the marked chassis call sites together. */
#ifndef APP_SENTRY_CHASSIS_VOFA_DEBUG_H
#define APP_SENTRY_CHASSIS_VOFA_DEBUG_H

#ifndef SENTRY_CHASSIS_VOFA_DEBUG_ENABLE
#define SENTRY_CHASSIS_VOFA_DEBUG_ENABLE 1
#endif

#if SENTRY_CHASSIS_VOFA_DEBUG_ENABLE
#include "drv_vofa.h"

enum { CHASSIS_POWER_VOFA_CHANNELS = 15, CHASSIS_POWER_VOFA_PERIOD_MS = 20 };
static uint32_t s_chassis_vofa_elapsed_ms;
static volatile uint32_t s_chassis_vofa_meter_frames;
static uint32_t s_chassis_vofa_meter_snapshot;
static uint8_t s_chassis_vofa_divider;

static inline void chassis_vofa_debug_reset(void)
{
    s_chassis_vofa_elapsed_ms = 0U;
    s_chassis_vofa_meter_frames = 0U;
    s_chassis_vofa_meter_snapshot = 0U;
    s_chassis_vofa_divider = 0U;
}

static inline void chassis_vofa_debug_meter_received(void)
{
    ++s_chassis_vofa_meter_frames;
}

/* Call with interrupts masked, together with the meter payload copy. */
static inline void chassis_vofa_debug_meter_snapshot(void)
{
    s_chassis_vofa_meter_snapshot = s_chassis_vofa_meter_frames;
}

static inline void chassis_vofa_debug_send(void)
{
    ++s_chassis_vofa_elapsed_ms;
    if (++s_chassis_vofa_divider < CHASSIS_POWER_VOFA_PERIOD_MS) {
        return;
    }
    s_chassis_vofa_divider = 0U;

    const app_sentry_power_model_result_t *model = &s_power_state.model;
    float data[CHASSIS_POWER_VOFA_CHANNELS] = {
        (float)s_motor_state.feedback[M_DRIVE_R].current,
        (float)s_motor_state.feedback[M_DRIVE_L].current,
        (float)s_motor_state.feedback[M_STEER_L].current,
        (float)s_motor_state.feedback[M_STEER_R].current,
        (float)s_motor_state.feedback[M_DRIVE_R].speed,
        (float)s_motor_state.feedback[M_DRIVE_L].speed,
        (float)s_motor_state.feedback[M_STEER_L].speed,
        (float)s_motor_state.feedback[M_STEER_R].speed,
        model->measured_raw_w,
        model->total_w,
        model->drive_w,
        model->steer_w,
        (float)s_chassis_vofa_elapsed_ms * 0.001f,
        (float)s_chassis_vofa_meter_snapshot,
        (float)model->inputs_seen
    };
    (void)drv_vofa_port_send_n(data, CHASSIS_POWER_VOFA_CHANNELS);
}
#else
static inline void chassis_vofa_debug_reset(void) {}
static inline void chassis_vofa_debug_meter_received(void) {}
static inline void chassis_vofa_debug_meter_snapshot(void) {}
static inline void chassis_vofa_debug_send(void) {}
#endif
#endif

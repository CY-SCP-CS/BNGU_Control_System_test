/* TEMP_CHASSIS_VOFA: remove this header and the marked chassis call sites together. */
#ifndef APP_SENTRY_CHASSIS_VOFA_DEBUG_H
#define APP_SENTRY_CHASSIS_VOFA_DEBUG_H

#ifndef SENTRY_CHASSIS_VOFA_DEBUG_ENABLE
#define SENTRY_CHASSIS_VOFA_DEBUG_ENABLE 1
#endif

#if SENTRY_CHASSIS_VOFA_DEBUG_ENABLE
#include "drv_vofa.h"

/* I15: gyro Z in rad/s. Only this diagnostic path consumes chassis IMU samples. */
#include "drv_imu.h"
extern drv_imu_t app_chassis_imu;
volatile uint32_t chassis_cmd_age_ms;
#define MOTION_GYRO_INVALID (-99.0f)
static float s_motion_gyro_z = MOTION_GYRO_INVALID;

static void motion_gyro_sample(void)
{
    if (drv_imu_port_snapshot_update(&app_chassis_imu)) {
        drv_imu_data_convert(&app_chassis_imu);
        drv_imu_real_t gyro;
        drv_imu_get_body_gyro(&app_chassis_imu, &gyro);
        s_motion_gyro_z = gyro.z;
    }
    if (!drv_imu_port_is_online(5U)) {
        s_motion_gyro_z = MOTION_GYRO_INVALID;
    }
    (void)drv_imu_port_async_start();
}

enum { CHASSIS_POWER_VOFA_CHANNELS = 15, CHASSIS_POWER_VOFA_PERIOD_MS = 20 };
static uint32_t s_chassis_vofa_elapsed_ms;
static volatile uint32_t s_chassis_vofa_meter_frames;
static uint32_t s_chassis_vofa_meter_snapshot;
static uint8_t s_chassis_vofa_divider;

/* Keil Watch: 0 power, 1 live motion, 2 replay frozen samples, 3 rearm.
 * Only the control loop writes the ring. Replay never feeds the control path. */
enum { MOTION_DEPTH = 1024, MOTION_CHANNELS = 16, MOTION_PERIOD_MS = 10 };
volatile uint32_t chassis_vofa_mode;
volatile uint32_t chassis_log_frozen;
volatile uint32_t chassis_log_remaining;
static float s_motion_log[MOTION_DEPTH][MOTION_CHANNELS];
static uint32_t s_motion_next, s_motion_count;

static void motion_log_reset(void)
{
    s_motion_next = 0U;
    s_motion_count = 0U;
    chassis_log_frozen = 0U;
    chassis_log_remaining = 0U;
}

static void motion_vofa_send(const app_chassis_comm_rx_t *rx, uint8_t stopped)
{
    uint32_t mode = chassis_vofa_mode;
    if (mode == 2U && !chassis_log_frozen) {
        chassis_vofa_mode = mode = 1U;
    }
    if (mode == 3U) {
        motion_log_reset();
        chassis_vofa_mode = mode = 1U;
    }
    if (stopped && s_motion_count > 0U) {
        chassis_log_frozen = 1U;
    }
    if (mode != 2U || !chassis_log_frozen) {
        chassis_log_remaining = 0U;
    } else {
        if (chassis_log_remaining == 0U || chassis_log_remaining > s_motion_count) {
            chassis_log_remaining = s_motion_count;
        }
        if (s_chassis_vofa_elapsed_ms % MOTION_PERIOD_MS == 0U) {
            uint32_t index = (s_motion_next + MOTION_DEPTH - chassis_log_remaining) % MOTION_DEPTH;
            if (drv_vofa_port_send_n(s_motion_log[index], MOTION_CHANNELS) == DRV_VOFA_OK) {
                if (--chassis_log_remaining == 0U) {
                    chassis_vofa_mode = 1U;
                }
            }
        }
        return;
    }

    const float sample[MOTION_CHANNELS] = {
        (float)s_chassis_vofa_elapsed_ms,
        (float)rx->speed.vx, (float)rx->speed.vy,
        (float)rx->speed.vz * APP_CHASSIS_OMEGA_RAD_S_PER_LSB,
        s_motion_state.tar_speed.vx_speed, s_motion_state.tar_speed.vy_speed,
        s_motion_state.tar_speed.vw_speed, s_motion_state.cur_speed.vw_speed,
        stopped ? 0.0f : s_motion_state.wheel_tar[0].drive_speed,
        stopped ? 0.0f : s_motion_state.wheel_tar[1].drive_speed,
        stopped ? 0.0f : s_motion_state.wheel_cur[0].drive_speed,
        stopped ? 0.0f : s_motion_state.wheel_cur[1].drive_speed,
        (float)s_motor_state.current[M_DRIVE_L], (float)s_motor_state.current[M_DRIVE_R],
        stopped ? -1.0f : (float)s_motion_state.planar_ramp.spin_bypass,
        s_motion_gyro_z
    };
    if (!stopped && !chassis_log_frozen) {
        memcpy(s_motion_log[s_motion_next], sample, sizeof(sample));
        s_motion_next = (s_motion_next + 1U) % MOTION_DEPTH;
        if (s_motion_count < MOTION_DEPTH) {
            ++s_motion_count;
        }
    }
    if (s_chassis_vofa_elapsed_ms % MOTION_PERIOD_MS == 0U) {
        (void)drv_vofa_port_send_n(sample, MOTION_CHANNELS);
    }
}


static inline void chassis_vofa_debug_reset(void)
{
    motion_log_reset();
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

static inline void chassis_vofa_debug_send(const app_chassis_comm_rx_t *rx, uint8_t stopped)
{
    ++s_chassis_vofa_elapsed_ms;
    chassis_cmd_age_ms = rx->speed_is_valid ? bsp_tim_get_tick_ms() - rx->speed_rx_tick_ms : UINT32_MAX;
    if (chassis_vofa_mode != 0U) {
        motion_gyro_sample();
        motion_vofa_send(rx, stopped);
        return;
    }
    if (!chassis_log_frozen) {
        s_motion_count = 0U;
    }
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
static inline void chassis_vofa_debug_send(const app_chassis_comm_rx_t *rx, uint8_t stopped) { (void)rx; (void)stopped; }
#endif
#endif

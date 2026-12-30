/* TEMP_CHASSIS_VOFA: remove this header and the marked chassis call sites together. */
#ifndef APP_SENTRY_CHASSIS_VOFA_DEBUG_H
#define APP_SENTRY_CHASSIS_VOFA_DEBUG_H

#ifndef SENTRY_CHASSIS_VOFA_DEBUG_ENABLE
#define SENTRY_CHASSIS_VOFA_DEBUG_ENABLE 1
#endif

#if SENTRY_CHASSIS_VOFA_DEBUG_ENABLE
#include "drv_vofa.h"

/* Gyro Z (rad/s): I7 in steering mode, I9 in compact motion and replay, I2 in drive. */
volatile uint32_t chassis_vofa_busy_count, chassis_vofa_error_count;
volatile uint32_t chassis_cmd_age_ms;
enum { CHASSIS_POWER_VOFA_CHANNELS = 10, CHASSIS_POWER_VOFA_PERIOD_MS = 20 };
static uint32_t s_chassis_vofa_elapsed_ms;
static volatile uint32_t s_chassis_vofa_meter_frames;
static uint32_t s_chassis_vofa_meter_snapshot;
static uint8_t s_chassis_vofa_divider;

/* Keil Watch: 0 power, 1 live motion, 2 replay frozen samples, 3 rearm, 4 steering, 5 preview, 6 yaw feedback, 7 power detail, 8 drive diagnosis, 9 spin tracking, 10 power fit, 11 CAN inventory, 12 power fit with TX counts.
 * Only the control loop writes the ring. Replay never feeds the control path. */
enum { MOTION_DEPTH = 1024, MOTION_CHANNELS = 16, MOTION_PERIOD_MS = 10 };
volatile uint32_t chassis_vofa_mode = 12U;
volatile uint32_t chassis_log_frozen;
volatile uint32_t chassis_log_remaining;
static float s_motion_log[MOTION_DEPTH][MOTION_CHANNELS];
static uint32_t s_motion_next, s_motion_count;

/* Mode 8 only. Anchor to the last planned direction before braking.
 * Keep the reference fixed in the room by subtracting body yaw at 1 kHz.
 * This estimates orientation, not the direction of ground slip. */
#define DRIVE_ANGLE_INVALID (-180.0f)
static struct {
    float x, y, yaw, previous_sq;
    unsigned rest_ms, valid;
} drive_ref;

static void drive_ref_reset(void)
{
    memset(&drive_ref, 0, sizeof(drive_ref));
}

static void drive_ref_step(float x, float y, float gyro, int released)
{
    float sq = x*x + y*y;
    int decel = sq < drive_ref.previous_sq;
    drive_ref.previous_sq = sq;
    if (!isfinite(sq) || !isfinite(gyro) || fabsf(gyro) > 15.0f) {
        drive_ref.valid = 0U;
        return;
    }
    if (!released && !decel && sq >= 120.0f*120.0f) {
        drive_ref.x = x;
        drive_ref.y = y;
        drive_ref.yaw = 0.0f;
        drive_ref.valid = 1U;
        drive_ref.rest_ms = 0U;
    } else if (drive_ref.valid) {
        drive_ref.yaw = lib_rad_norm(drive_ref.yaw + gyro*0.001f);
        if (sq > 1.0f) drive_ref.rest_ms = 0U;
        else if (++drive_ref.rest_ms >= 2000U) drive_ref.valid = 0U;
    }
}

static float drive_ref_deg(void)
{
    if (!drive_ref.valid) return DRIVE_ANGLE_INVALID;
    float x = drive_ref.x, y = drive_ref.y;
    float angle = atan2f(y*SENTRY_WHEEL_HALF_BASE - x*SENTRY_WHEEL_HALF_TRACK,
                         x*SENTRY_WHEEL_HALF_BASE + y*SENTRY_WHEEL_HALF_TRACK);
    angle = lib_rad_norm(angle - drive_ref.yaw);
    if (angle > LIB_PI*0.5f) angle -= LIB_PI;
    if (angle < -LIB_PI*0.5f) angle += LIB_PI;
    return angle*(180.0f/LIB_PI);
}

static void motion_log_reset(void)
{
    s_motion_next = 0U;
    s_motion_count = 0U;
    chassis_log_frozen = 0U;
    chassis_log_remaining = 0U;
}

/* Retain 16 fields in RAM, limit both live output and replay to 10. */
static drv_vofa_status_t send_motion_compact(const float *s)
{
    const float frame[10] = {s[0],s[1],s[2],s[3],s[4],s[5],s[6],s[7],s[14],s[15]};
    return drv_vofa_port_send_n(frame,10U);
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
            if (send_motion_compact(s_motion_log[index]) == DRV_VOFA_OK) {
                if (--chassis_log_remaining == 0U) {
                    chassis_vofa_mode = 1U;
                }
            }
        }
        return;
    }

    float sample[MOTION_CHANNELS] = {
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
        drv_vofa_status_t result;
        if (mode == 9U) {
            /* Spin: ms, received body vx/vy (mm/s), requested and measured yaw
             * (rad/s), wheel-derived body vx/vy, L/R steering errors (deg),
             * planar bypass (1 direct, 0 ramp, -1 stopped). */
            const float deg = 180.0f / LIB_PI;
            float spin[10] = {
                sample[0], stopped ? 0.0f : sample[1], stopped ? 0.0f : sample[2],
                stopped ? 0.0f : sample[3], sample[15],
                stopped ? 0.0f : s_motion_state.cur_speed.vx_speed,
                stopped ? 0.0f : s_motion_state.cur_speed.vy_speed,
                0.0f, 0.0f, sample[14]
            };
            if (!stopped) {
                for (unsigned i=0; i<2U; ++i) {
                    spin[7+i] = deg * lib_get_shortest_path(
                        s_motion_state.wheel_tar[i].steer_angle,
                        s_motion_state.wheel_cur[i].steer_angle);
                }
            }
            result = drv_vofa_port_send_n(spin, 10U);
        } else if (mode == 8U) {
            /* ms, signed reference angle (deg, -180 invalid), IMU and wheel yaw (rad/s),
             * signed logical L target/actual, R target/actual (mm/s), then
             * raw CAN commands L/R (left motor sign opposes logical speed). */
            const float drive[10] = {
                sample[0], stopped ? DRIVE_ANGLE_INVALID : drive_ref_deg(),
                sample[15], stopped ? 0.0f : sample[7],
                sample[8], sample[10], sample[9], sample[11], sample[12], sample[13]
            };
            result = drv_vofa_port_send_n(drive, 10U);
        } else if (mode == 6U) {
            /* ms, planned mm/s, measured and injected rad/s, body acceleration
             * in m/s^2 including gravity, wheel yaw and gyro X/Y in rad/s. */
            int ok = s_motion_gyro_z != MOTION_GYRO_INVALID;
            const float live[10] = {sample[0],sample[4],sample[5],s_motion_gyro_z,s_yaw_applied,
                ok ? s_body_acc.x*9.80665f : -99.0f, ok ? s_body_acc.y*9.80665f : -99.0f,
                sample[7],ok ? s_body_rate.x : -99.0f,ok ? s_body_rate.y : -99.0f};
            result = drv_vofa_port_send_n(live, 10U);
        } else if (mode == 5U) {
            /* I0 ms, I1/2 planned vx/vy, I3 gyro, I4 hypothetical correction,
             * I5/6 signed drive deltas (mm/s), I7 largest steer change (deg). */
            const float preview[8] = {
                sample[0], sample[4], sample[5], s_motion_gyro_z, s_preview.omega,
                s_preview.drive[0]-s_nominal_drive[0], s_preview.drive[1]-s_nominal_drive[1],
                fmaxf(fabsf(s_preview.angle_delta[0]),fabsf(s_preview.angle_delta[1])) * (180.0f/LIB_PI)
            };
            result = drv_vofa_port_send_n(preview, 8U);
        } else if (mode == 4U) {
            /* I0 ms, I1/2 measured deg, I3/4 shortest errors deg,
             * I5/6 signed wheel mm/s, I7 gyro rad/s. L then R.
             * The 1 kHz motion ring and its replay retain all 16 fields. */
            const float deg = 180.0f / LIB_PI;
            float steer[8];
            steer[0] = sample[0];
            for (unsigned i = 0; i < 2U; ++i) {
                float target = s_motion_state.wheel_tar[i].steer_angle;
                float actual = s_motion_state.wheel_cur[i].steer_angle;
                steer[1+i] = actual * deg;
                steer[3+i] = lib_get_shortest_path(target, actual) * deg;
                steer[5+i] = sample[10+i];
            }
            steer[7] = s_motion_gyro_z;
            result = drv_vofa_port_send_n(steer, 8U);
        } else {
            result = send_motion_compact(sample);
        }
        if (result == DRV_VOFA_ERR_BUSY) ++chassis_vofa_busy_count;
        else if (result != DRV_VOFA_OK) ++chassis_vofa_error_count;
    }
}

/* Mode 11: receive-only inventory. One slot per (bus, format, ID).
 * The ISR only updates counters and the latest payload. */
enum { CAN_SCAN_SLOTS = 16 };
typedef struct {
    uint32_t id, count;
    uint8_t extended, len, data[8];
} can_scan_entry_t;
typedef struct {
    can_scan_entry_t entries[CAN_SCAN_SLOTS];
    unsigned used, overflow;
} can_scan_bus_t;
static volatile can_scan_bus_t s_scan[2];
static unsigned s_scan_bus, s_scan_next[2];

/* Modes 11/12: one motor command pair per three normal control ticks. Only the normal control path calls
 * this gate. ESTOP and command loss always send both zero frames immediately. */
static struct {
    unsigned ticks, skipped, drive_accepted, steer_accepted;
} s_scan_tx;

static int chassis_scan_skip_motor_tx(void)
{
    if ((chassis_vofa_mode != 11U && chassis_vofa_mode != 12U) ||
        s_chassis_vofa_elapsed_ms % 3U == 0U) return 0;
    ++s_scan_tx.skipped;
    return 1;
}

static void chassis_scan_receive(CAN_HandleTypeDef *bus, uint32_t id, uint8_t extended,
                                 const uint8_t *data, uint8_t len)
{
    if (chassis_vofa_mode != 11U) return;
    volatile can_scan_bus_t *scan = &s_scan[bus == &hcan2];
    unsigned index = 0;
    while (index < scan->used) {
        if (scan->entries[index].id == id && scan->entries[index].extended == extended) break;
        ++index;
    }
    if (index == CAN_SCAN_SLOTS) {
        ++scan->overflow;
        return;
    }
    volatile can_scan_entry_t *entry = &scan->entries[index];
    if (index == scan->used) {
        entry->id = id;
        entry->extended = extended;
        ++scan->used;
    }
    ++entry->count;
    entry->len = len;
    for (unsigned i = 0; i < len; ++i) entry->data[i] = data[i];
}

/* I0 ms, I1 hardware CAN number, I2 low 16 ID bits (-1 empty, -2 overflow),
 * I3 high ID bits (-1 standard), I4 DLC, I5 count, I6..9 little-endian words. */
static void chassis_scan_send(void)
{
    /* One diagnostic row per 1000 control cycles. Bus 0 is local telemetry:
     * I2 marker, I3/I4 mailbox accepts (drive/steer), I5 valid meter count,
     * I6 intentionally skipped pairs. Mailbox acceptance does not imply ACK. */
    if (s_scan_tx.ticks >= 1000U) {
        const float stats[10] = {
            (float)bsp_tim_get_tick_ms(), 0, -333,
            (float)s_scan_tx.drive_accepted, (float)s_scan_tx.steer_accepted,
            (float)s_chassis_vofa_meter_snapshot, (float)s_scan_tx.skipped
        };
        memset(&s_scan_tx, 0, sizeof(s_scan_tx));
        drv_vofa_status_t status = drv_vofa_port_send_n(stats, 10U);
        if (status == DRV_VOFA_ERR_BUSY) ++chassis_vofa_busy_count;
        else if (status != DRV_VOFA_OK) ++chassis_vofa_error_count;
        return;
    }
    const unsigned bus = s_scan_bus;
    const unsigned index = s_scan_next[bus];
    const volatile can_scan_bus_t *scan = &s_scan[bus];
    can_scan_entry_t entry = {0};
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    unsigned used = scan->used;
    unsigned overflow = scan->overflow;
    if (index < used) entry = scan->entries[index];
    __set_PRIMASK(mask);

    float frame[10] = {(float)bsp_tim_get_tick_ms(), (float)(bus + 1U), -1.0f, -1.0f};
    if (index < used) {
        frame[2] = (float)(entry.id & 0xffffU);
        if (entry.extended) frame[3] = (float)(entry.id >> 16);
        frame[4] = (float)entry.len;
        frame[5] = (float)entry.count;
        for (unsigned i = 0; i < entry.len; ++i) {
            frame[6 + i/2] += (float)((unsigned)entry.data[i] << (8 * (i % 2)));
        }
    } else if (overflow) {
        frame[2] = -2.0f;
        frame[5] = (float)overflow;
    }
    drv_vofa_status_t result = drv_vofa_port_send_n(frame, 10U);
    if (result == DRV_VOFA_OK) {
        s_scan_next[bus] = index + 1U < used + (overflow != 0U) ? index + 1U : 0U;
        s_scan_bus ^= 1U;
    } else if (result == DRV_VOFA_ERR_BUSY) {
        ++chassis_vofa_busy_count;
    } else {
        ++chassis_vofa_error_count;
    }
}

/* Mode 10: average nonlinear features over ten control ticks. Keep the
 * latest unfiltered meter sample and its sequence for offline time alignment.
 * I0 ms, I1 meter frame, I2 W, I3..5 drive, I6/7 raw 0x212/0x321 counts,
 * I8 latest plausible 0x321 watts (-1 if unavailable), I9 0x212 age/status.
 * Mode 12 substitutes drive/steer mailbox accepts per 10 ms for I7/I8. */
enum { POWER_FIT_TICKS = 10 };
static volatile uint32_t s_meter_rx_ms;
static uint32_t s_meter_snapshot_ms;
static struct {
    float sum[3];
    unsigned ticks;
    int status;
} s_fit_window;

/* Passive protocol probe. Never supply the alternate reading to the limiter. */
typedef struct {
    uint32_t frames_212, frames_321;
    float alternate_w;
} meter_probe_t;
static volatile meter_probe_t s_probe_rx;
static meter_probe_t s_probe;

static void probe_xtqz_meter(uint32_t id, uint8_t *data, uint8_t len)
{
    if (id != DRV_POWER_CAN_ID_XTQZ) return;
    ++s_probe_rx.frames_321;
    s_probe_rx.alternate_w = -1.0f;
    if (!data || len != 8U) return;
    xtqz_powermeter_data_t meter;
    drv_xtqz_power_solve(data, &meter);
    if (meter.voltage >= 5.0f && meter.voltage <= 60.0f) {
        s_probe_rx.alternate_w = meter.power;
    }
}

static void power_fit_sample(uint8_t stopped, const uint32_t motor_ms[MOTOR_COUNT])
{
    const app_sentry_power_model_result_t *model = &s_power_state.model;
    const uint32_t now = bsp_tim_get_tick_ms();
    if (stopped) s_fit_window.status = -1;
    if (!model->inputs_seen || !model->calculation_ok) s_fit_window.status = -2;
    for (unsigned i = 0; i < MOTOR_COUNT; ++i) {
        if (now - motor_ms[i] > 10U) s_fit_window.status = -2;
    }
    if (!model->meter_seen) s_fit_window.status = -3;

    for (unsigned term = 0; term < 3; ++term) {
        s_fit_window.sum[term] += model->features[0][term];
    }
    if (++s_fit_window.ticks < POWER_FIT_TICKS) return;

    float frame[10] = {
        (float)now, (float)s_chassis_vofa_meter_snapshot, model->measured_raw_w
    };
    for (unsigned term = 0; term < 3; ++term) {
        frame[3 + term] = s_fit_window.sum[term] / POWER_FIT_TICKS;
    }
    frame[6] = (float)s_probe.frames_212;
    if (chassis_vofa_mode == 12U) {
        frame[7] = (float)s_scan_tx.drive_accepted;
        frame[8] = (float)s_scan_tx.steer_accepted;
        memset(&s_scan_tx, 0, sizeof(s_scan_tx));
    } else {
        frame[7] = (float)s_probe.frames_321;
        frame[8] = s_probe.alternate_w;
    }
    frame[9] = s_fit_window.status ? (float)s_fit_window.status : (float)(now - s_meter_snapshot_ms);
    memset(&s_fit_window, 0, sizeof(s_fit_window));
    drv_vofa_status_t result = drv_vofa_port_send_n(frame, 10U);
    if (result == DRV_VOFA_ERR_BUSY) ++chassis_vofa_busy_count;
    else if (result != DRV_VOFA_OK) ++chassis_vofa_error_count;
}

/* A Watch mode change must not mix two reporting windows. */
static inline void chassis_vofa_begin_tick(void)
{
    static uint32_t previous_mode;
    const uint32_t mode = chassis_vofa_mode;
    if (previous_mode == mode) return;
    previous_mode = mode;
    memset(&s_fit_window, 0, sizeof(s_fit_window));
    memset(&s_scan_tx, 0, sizeof(s_scan_tx));
}

static inline void chassis_vofa_debug_reset(void)
{
    motion_log_reset();
    memset(&s_fit_window, 0, sizeof(s_fit_window));
    s_probe = (meter_probe_t){0U, 0U, -1.0f};
    s_probe_rx = s_probe;
    bsp_can_set_observer(NULL);
    memset(&s_scan_tx, 0, sizeof(s_scan_tx));
    s_scan_bus = s_scan_next[0] = s_scan_next[1] = 0U;
    for (unsigned bus = 0; bus < 2; ++bus) s_scan[bus] = (can_scan_bus_t){ .used = 0U, .overflow = 0U };
    bsp_can_set_observer(chassis_scan_receive);
    s_meter_rx_ms = s_meter_snapshot_ms = 0U;
    drive_ref_reset();
    s_chassis_vofa_elapsed_ms = 0U;
    s_chassis_vofa_meter_frames = 0U;
    s_chassis_vofa_meter_snapshot = 0U;
    s_chassis_vofa_divider = 0U;
}

static inline void chassis_vofa_debug_meter_received(void)
{
    s_meter_rx_ms = bsp_tim_get_tick_ms();
    ++s_chassis_vofa_meter_frames;
}

/* Call with interrupts masked, together with the meter payload copy. */
static inline void chassis_vofa_debug_meter_snapshot(void)
{
    s_chassis_vofa_meter_snapshot = s_chassis_vofa_meter_frames;
    s_probe = s_probe_rx;
    s_meter_snapshot_ms = s_meter_rx_ms;
}

static inline void chassis_vofa_debug_send(const app_chassis_comm_rx_t *rx, uint8_t stopped, const uint32_t motor_ms[MOTOR_COUNT])
{
    ++s_chassis_vofa_elapsed_ms;
    chassis_cmd_age_ms = rx->speed_is_valid ? bsp_tim_get_tick_ms() - rx->speed_rx_tick_ms : UINT32_MAX;
    if (chassis_vofa_mode != 8U || stopped) {
        drive_ref_reset();
    } else {
        drive_ref_step(s_motion_state.tar_speed.vx_speed, s_motion_state.tar_speed.vy_speed,
                       s_motion_gyro_z, s_motion_state.cmd_speed.vx_speed == 0.0f &&
                       s_motion_state.cmd_speed.vy_speed == 0.0f);
    }
    if (chassis_vofa_mode == 11U || chassis_vofa_mode == 12U) {
        ++s_scan_tx.ticks;
    }
    if (chassis_vofa_mode == 10U || chassis_vofa_mode == 12U) {
        power_fit_sample(stopped, motor_ms);
        return;
    }
    if (chassis_vofa_mode == 11U) {
        if (s_chassis_vofa_elapsed_ms % MOTION_PERIOD_MS == 0U) chassis_scan_send();
        return;
    }
    if (chassis_vofa_mode != 0U && chassis_vofa_mode != 7U) {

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
        model->total_w
    };
    if (chassis_vofa_mode == 7U) {
        data[0] = (float)s_chassis_vofa_elapsed_ms * 0.001f;
        data[1] = (float)s_chassis_vofa_meter_snapshot;
        data[2] = (float)model->inputs_seen;
        data[3] = model->drive_w;
        data[4] = model->steer_w;
        data[5] = s_power_state.scale;
    }
    (void)drv_vofa_port_send_n(data, CHASSIS_POWER_VOFA_CHANNELS);
}
#else
static inline void chassis_vofa_begin_tick(void) {}
static inline void chassis_vofa_debug_reset(void) {}
static inline void chassis_vofa_debug_meter_received(void) {}
static inline void chassis_vofa_debug_meter_snapshot(void) {}
static inline void chassis_vofa_debug_send(const app_chassis_comm_rx_t *rx, uint8_t stopped, const uint32_t motor_ms[MOTOR_COUNT]) { (void)motor_ms; (void)rx; (void)stopped; }
#endif
#endif

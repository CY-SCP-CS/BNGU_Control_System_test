/**
 * @file    app_sentry_chassis.c
 * @brief   哨兵双舵轮底盘控制实现
 * @note    控制流程：底盘指令 → 直行平移斜坡/自转旁路 + 旋转斜坡 → 逆运动学 → 正运动学 → 车体 PID →
 *          力/力矩分配 → 驱动前馈与轮级 PID → 功率缩放 → CAN2 电流输出。
 */
#include "app_sentry_chassis.h"
#include "app_sentry_velocity_ramp.h"
#include "app_sentry_power_model.h"

#include "lib_filter.h"
#include "lib_math.h"

#include "bsp_can.h"
#include "bsp_tim.h"

#include "drv_motor.h"
#include "drv_power_measure.h"
#include "drv_referee.h"

#include "app_chassis_comm.h"

#include <math.h>
#include <string.h>

/* 0x111 的 vz 每计数 0.001 rad/s。所有来源共用 ±0.200 rad/s 回中死区。 */
#define CHASSIS_OMEGA_DEADBAND_LSB 200

volatile app_sentry_chassis_debug_t app_sentry_chassis_debug;

static app_sentry_chassis_motor_state_t s_motor_state;
static app_sentry_chassis_motion_state_t s_motion_state;
static uint8_t s_reversal_braking;
static float s_turn_cap_mm_s; /* zero means no turn limit */
static float s_reversal_boost; /* fraction above direction-based braking, 0..0.15 */
static float s_launch_min_accel; /* mm/s^2, zero when no launch is active */
static app_sentry_chassis_power_state_t s_power_state = {
    .model_config = APP_SENTRY_POWER_MODEL_DEFAULT_CONFIG,
    .tar_power = SENTRY_CHASSIS_TAR_POWER,
    .scale = 1.0f,
};
static app_sentry_chassis_control_state_t s_control_state;
static app_sentry_chassis_state_t s_chassis_state;
static drv_super_cap_t s_super_cap;
static drv_super_cap_control_t s_super_cap_control;
static uint32_t s_super_cap_tx_tick_ms;
static uint32_t s_referee_update_count;
static uint32_t s_referee_rx_tick_ms;
static uint8_t s_referee_is_valid;
static uint8_t s_super_cap_is_online;

/* 仅单向发布副本；控制、通信及中断均只访问上面的独立状态。 */
static void chassis_debug_publish(void)
{
    uint32_t irq_state = __get_PRIMASK();

    /* 避免复制接收缓冲时被 CAN 中断打断。 */
    __disable_irq();
    app_sentry_chassis_debug.motor = s_motor_state;
    app_sentry_chassis_debug.power = s_power_state;
    app_sentry_chassis_debug.super_cap = s_super_cap;
    __set_PRIMASK(irq_state);

    app_sentry_chassis_debug.motion = s_motion_state;
    app_sentry_chassis_debug.pid = s_control_state;
    app_sentry_chassis_debug.state = s_chassis_state;
    app_sentry_chassis_debug.super_cap_control = s_super_cap_control;
    app_sentry_chassis_debug.super_cap_is_online = s_super_cap_is_online;
}

static const app_sentry_chassis_config_t s_config = {
    .omega_cutoff_hz = 20.0f,
    .power_cutoff_hz = 35.0f,
    .command_timeout_ms = 100U,
    .super_cap_tx_interval_ms = 100U,
    .super_cap_timeout_ms = 300U,
    .referee_timeout_ms = 1000U,
};

#ifndef SENTRY_HOST_NO_IMU
#include "app_sentry_yaw_shadow.h"
#include "drv_imu.h"
extern drv_imu_t app_chassis_imu;
#define MOTION_GYRO_INVALID (-99.0f)
static float s_motion_gyro_z = MOTION_GYRO_INVALID;
static yaw_shadow_t s_preview;
static unsigned s_preview_phase;
static float s_nominal_drive[2];
static float s_yaw_applied;
static drv_imu_real_t s_body_acc, s_body_rate;
/* Watch override independent of telemetry. Zero disables yaw injection. */
volatile uint32_t chassis_yaw_enable = 1U;

/* Mode 9 logs: received vector phase rate follows body gyro Z. Advance
 * in that command frame only; never feed the rotated vector into the ramp. */
volatile uint32_t chassis_spin_lead_enable = 1U;
static float s_spin_lead_rad;
static void spin_lead_apply(app_sentry_chassis_speed_t *v, unsigned fresh)
{
    const float cap = LIB_PI / 12.0f;
    const float slew = 0.003f; /* rad per 1 ms */
    const float w = s_motion_gyro_z;
    if (chassis_spin_lead_enable != 1U || !fresh ||
        !s_motion_state.planar_ramp.spin_bypass ||
        !isfinite(w) || fabsf(w) > 15.0f ||
        (v->vx_speed == 0.0f && v->vy_speed == 0.0f)) {
        s_spin_lead_rad = 0.0f;
        return;
    }
    /* Fade with planned spin on coast-down, including direction reversal. */
    float demand = 0.0f;
    if (w*v->vw_speed > 0.0f && w*s_motion_state.cmd_speed.vw_speed > 0.0f) {
        float active = fmaxf(0.0f, fabsf(v->vw_speed)-SENTRY_CHASSIS_SPIN_EXIT_RAD_S);
        demand = copysignf(fminf(cap,0.030f*fminf(fabsf(w),active*2.0f)),w);
    }
    if (s_spin_lead_rad*w < 0.0f) s_spin_lead_rad = 0.0f;
    s_spin_lead_rad += lib_clamp(demand-s_spin_lead_rad,-slew,slew);
    if (s_spin_lead_rad == 0.0f) return;
    float c = cosf(s_spin_lead_rad), s = sinf(s_spin_lead_rad);
    float x = c*v->vx_speed - s*v->vy_speed;
    float y = s*v->vx_speed + c*v->vy_speed;
    /* Preserve direction even when a rotated component reaches its axis limit. */
    float scale = fmaxf(1.0f, fmaxf(fabsf(x)/SENTRY_CHASSIS_VX_TAR_SPEED_MAX,
                                    fabsf(y)/SENTRY_CHASSIS_VY_TAR_SPEED_MAX));
    v->vx_speed = x/scale;
    v->vy_speed = y/scale;
}

static void motion_gyro_sample(void)
{
    if (drv_imu_port_snapshot_update(&app_chassis_imu)) {
        drv_imu_data_convert(&app_chassis_imu);
        drv_imu_real_t gyro;
        drv_imu_get_body_gyro(&app_chassis_imu, &gyro);
        s_body_rate = gyro;
        drv_imu_get_body_acc(&app_chassis_imu, &s_body_acc);
        s_motion_gyro_z = isfinite(gyro.z) && fabsf(gyro.z) <= 15.0f ? gyro.z : MOTION_GYRO_INVALID;
    }
    if (!drv_imu_port_is_online(5U)) {
        s_motion_gyro_z = MOTION_GYRO_INVALID;
    }
    (void)drv_imu_port_async_start();
}

#if SENTRY_CHASSIS_RAMP_ENABLE
/* Independent Watch switch. Use the current chassis gyro, not wheel-derived yaw.
 * First reversal tick uses normal braking. Rise over 30 ms at 1 kHz, withdraw
 * immediately on yaw or invalid feedback. No boost outside the braking phase. */
volatile uint32_t chassis_reversal_boost_enable = 1U;
static void reversal_boost_update(float gyro_z, unsigned fresh)
{
    const float full_rad_s = 0.15f, off_rad_s = 0.50f;
    const float rate = fabsf(gyro_z);
    if (!s_reversal_braking || !fresh || chassis_reversal_boost_enable != 1U ||
        !isfinite(rate) || rate >= off_rad_s) {
        s_reversal_boost = 0.0f;
        return;
    }
    float weight = fminf(1.0f, (off_rad_s - rate) / (off_rad_s - full_rad_s));
    s_reversal_boost = fminf(0.15f * weight, s_reversal_boost + 0.005f);
}
#endif
/* Keep the original ramp state and flip decision intact. Only the two
 * wheel targets get the bounded velocity correction, before wheel PID. */
static void chassis_yaw_update(unsigned stopped, unsigned fresh)
{

    const app_sentry_chassis_speed_t *v = &s_motion_state.tar_speed;
    app_sentry_swerve_wheel_t *t = s_motion_state.wheel_tar;
    int blocked = stopped || s_motion_state.planar_ramp.spin_bypass ||
        s_motion_state.cmd_speed.vw_speed != 0.0f || v->vw_speed != 0.0f ||
        s_motion_gyro_z == MOTION_GYRO_INVALID;
    for (int i=0;i<2;++i) s_nominal_drive[i] = stopped ? 0.0f : t[i].drive_speed;
    float el = lib_get_shortest_path(t[0].steer_angle,s_motion_state.wheel_cur[0].steer_angle);
    float er = lib_get_shortest_path(t[1].steer_angle,s_motion_state.wheel_cur[1].steer_angle);
    if (blocked || v->vx_speed*v->vx_speed + v->vy_speed*v->vy_speed <= 14400.0f)
        s_preview = (yaw_shadow_t){0};
    if (++s_preview_phase >= 10U) {
        s_preview_phase = 0;
        s_preview = yaw_preview(s_preview.omega,v->vx_speed,v->vy_speed,s_motion_gyro_z,
            s_nominal_drive[0],s_nominal_drive[1],el,er,blocked,SENTRY_WHEEL_HALF_TRACK,SENTRY_WHEEL_HALF_BASE);
    }
    if (blocked || !fresh || chassis_yaw_enable != 1U ||
        fabsf(v->vx_speed)>SENTRY_CHASSIS_VX_TAR_SPEED_MAX ||
        fabsf(v->vy_speed)>SENTRY_CHASSIS_VY_TAR_SPEED_MAX) {
        s_yaw_applied = 0.0f;
        return;
    }
    yaw_shadow_t correction = yaw_candidate(s_yaw_applied,v->vx_speed,v->vy_speed,
        s_motion_gyro_z,t[0].drive_speed,t[1].drive_speed,el,er,0,
        SENTRY_WHEEL_HALF_TRACK,SENTRY_WHEEL_HALF_BASE,1);
    s_yaw_applied = correction.omega;
    if (s_yaw_applied != 0.0f) {
        for (int i=0;i<2;++i) {
            t[i].drive_speed = correction.drive[i];
            t[i].steer_angle = lib_rad_norm(t[i].steer_angle + correction.angle_delta[i]);
        }
    }
}
#else
static void chassis_yaw_update(unsigned stopped, unsigned fresh) { (void)stopped; (void)fresh; }
#endif
#if SENTRY_CHASSIS_RAMP_ENABLE && !defined(SENTRY_HOST_NO_IMU)
/* 1 kHz. Watch state: 0 normal, 1 limiting, 2 braking / waiting for neutral.
 * No new yaw request: only reduce the planar target through the existing ramp. */
volatile uint32_t chassis_spin_guard_enable = 1U;
volatile uint32_t chassis_spin_guard_state;
static struct {
    unsigned high_ms, severe_ms, calm_ms, coast_ms;
    unsigned latched;
} s_spin_guard;

static void spin_guard_reset(void)
{
    memset(&s_spin_guard, 0, sizeof(s_spin_guard));
    chassis_spin_guard_state = 0U;
}

/* Called before the reversal/turn logic. Always keep the raw command intact.
 * On IMU loss, never start a new intervention or release a latched stop. */
static float spin_guard_update(int translating, float cmd_sq, float planned_sq)
{
    const float rate = fabsf(s_motion_gyro_z);
    const int valid = isfinite(rate) && rate <= 15.0f;
    if (chassis_spin_guard_enable != 1U) {
        spin_guard_reset();
        return 1.0f;
    }
    if (s_spin_guard.latched) {
        if (valid && rate < 0.30f && translating && cmd_sq == 0.0f && planned_sq == 0.0f) {
            if (++s_spin_guard.calm_ms >= 100U) {
                spin_guard_reset();
                return 1.0f;
            }
        } else {
            s_spin_guard.calm_ms = 0U;
        }
        return 0.0f;
    }
    chassis_spin_guard_state = 0U;
    if (!translating) {
        s_spin_guard.high_ms = s_spin_guard.severe_ms = 0U;
        s_spin_guard.coast_ms = 150U;
        return 1.0f;
    }
    if (s_spin_guard.coast_ms) {
        --s_spin_guard.coast_ms;
        return 1.0f;
    }
    /* Short transients near 2 rad/s occur during full-speed reversals.
     * Keep limiting there, but require persistence or a more severe spin. */
    s_spin_guard.high_ms = valid && rate >= 1.5f ? s_spin_guard.high_ms + 1U : 0U;
    s_spin_guard.severe_ms = valid && rate >= 2.5f ? s_spin_guard.severe_ms + 1U : 0U;
    if (s_spin_guard.high_ms >= 300U || s_spin_guard.severe_ms >= 30U) {
        s_spin_guard.latched = 1U;
        chassis_spin_guard_state = 2U;
        return 0.0f;
    }
    if (!valid || rate <= 0.5f) return 1.0f;

    /* Taper the target speed ceiling from full at 0.5 rad/s to 1500 mm/s
     * at 1.0 and 600 at 1.5. Never rescale the planned velocity in place. */
    const float full = sqrtf(SENTRY_CHASSIS_VX_TAR_SPEED_MAX * SENTRY_CHASSIS_VX_TAR_SPEED_MAX +
                             SENTRY_CHASSIS_VY_TAR_SPEED_MAX * SENTRY_CHASSIS_VY_TAR_SPEED_MAX);
    float cap = rate < 1.0f ? full - (full - 1500.0f) * (rate - 0.5f) * 2.0f
                            : fmaxf(600.0f, 1500.0f - (rate - 1.0f) * 1800.0f);
    if (cmd_sq <= cap*cap) return 1.0f;
    chassis_spin_guard_state = 1U;
    return cap / sqrtf(cmd_sq);
}
#endif
/* TEMP_CHASSIS_VOFA_BEGIN 01_INCLUDE */
#include "app_sentry_chassis_vofa_debug.h"
/* TEMP_CHASSIS_VOFA_END 01_INCLUDE */

static uint8_t s_can1_tx_divider;
static volatile uint8_t s_model_motor_seen_mask, s_model_meter_seen;
static uint8_t s_model_motor_seen_snapshot, s_model_meter_seen_snapshot;

static const uint8_t s_drive_index[2] = { M_DRIVE_L, M_DRIVE_R };
static const float s_drive_direction[2] = { -1.0f, 1.0f };
static const float s_steer_direction[2] = {
    SENTRY_STEER_L_DIRECTION, SENTRY_STEER_R_DIRECTION,
};

/* 在正常停车或保护停车末段同步释放两轮积分。保留速度比例制动和本周期的误差更新。
 * 1 kHz 下每周期最多释放 1 mm 的累积速度误差，当前 Ki 对应 40 个电流指令单位。 */
static void drive_integral_release(uint32_t now, const uint32_t rx_ms[MOTOR_COUNT])
{
    int stopping = s_motion_state.cmd_speed.vx_speed == 0.0f &&
        s_motion_state.cmd_speed.vy_speed == 0.0f &&
        s_motion_state.cmd_speed.vw_speed == 0.0f;
#if SENTRY_CHASSIS_RAMP_ENABLE && !defined(SENTRY_HOST_NO_IMU)
    stopping = stopping || s_spin_guard.latched;
#endif
    if (!stopping) return;

    for (int i = 0; i < 2; ++i) {
        uint8_t motor = s_drive_index[i];
        if (!(s_model_motor_seen_snapshot & (1U << motor)) ||
            now - rx_ms[motor] > 10U ||
            s_motion_state.wheel_tar[i].drive_speed != 0.0f ||
            fabsf(s_motion_state.wheel_cur[i].drive_speed) > 80.0f) return;
    }
    for (int i = 0; i < 2; ++i) {
        lib_pid_t *pid = &s_control_state.drive[i];
        pid->integral -= lib_clamp(pid->integral, -1.0f, 1.0f);
    }
}

static void pid_init_all(void)
{

    lib_pid_init(&s_control_state.x, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f,
                 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
    lib_pid_init(&s_control_state.y, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f,
                 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
    lib_pid_init(&s_control_state.w, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f,
                 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
    lib_pid_init(&s_control_state.steer[0], 25000.0f, 20.0f, 10.0f, 0.0f, 0.0f,
                 0.0f, 0.0f, DRV_MOTOR_GM6020_CURRENT_MIN, DRV_MOTOR_GM6020_CURRENT_MAX, 1000.0f);
    lib_pid_init(&s_control_state.steer[1], 25000.0f, 20.0f, 10.0f, 0.0f, 0.0f,
                 0.0f, 0.0f, DRV_MOTOR_GM6020_CURRENT_MIN, DRV_MOTOR_GM6020_CURRENT_MAX, 1000.0f);
    lib_pid_init(&s_control_state.drive[0], 20.0f, 40.0f, 0.0f, 1.0f, 0.0f,
                 DRV_MOTOR_M3508_CURRENT_MAX, 0.0f,
                 DRV_MOTOR_M3508_CURRENT_MIN, DRV_MOTOR_M3508_CURRENT_MAX, 4000.0f);
    lib_pid_init(&s_control_state.drive[1], 20.0f, 40.0f, 0.0f, 1.0f, 0.0f,
                 DRV_MOTOR_M3508_CURRENT_MAX, 0.0f,
                 DRV_MOTOR_M3508_CURRENT_MIN, DRV_MOTOR_M3508_CURRENT_MAX, 4000.0f);
    lib_pid_init(&s_control_state.power, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f,
                 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
}
static void chassis_reset(void);
static void chassis_ramp_update(float dt);
static void inverse_kinematics(const app_sentry_chassis_speed_t *tar_speed);
static void forward_kinematics(void);
static void chassis_pid(void);
static void chassis_wrench_allocate(float fx, float fy, float torque);
static void wheel_control(void);
static void power_update(void);
static void power_measure_read_snapshot(drv_power_data_t *power);
static void power_apply_limit(void);
static void power_publish(void);
static void chassis_can2_tx(void);
static void chassis_can1_tx(void);
static void on_motor_feedback(uint32_t std_id, uint8_t *data, uint8_t len);
static void on_power_measure_feedback(uint32_t std_id, uint8_t *data, uint8_t len);
/** 解析 CAN2 超电反馈，接收时间用于在线判断。 */
static void on_super_cap_feedback(uint32_t std_id, uint8_t *data, uint8_t len);
/** 按裁判功率许可与急停状态周期发送超电控制帧。 */
static void super_cap_update(uint8_t is_emergency_stop);
/* Watch: edit both requests, then set apply=1. No deferred writes.
 * status: 0 idle, 1 applied, 2 unsafe, 3 invalid. RAM only. */
volatile float chassis_steer_zero_trim_l_deg, chassis_steer_zero_trim_r_deg;
volatile uint32_t chassis_trim_apply, chassis_trim_ready, chassis_trim_status;
volatile float chassis_trim_active_l_deg, chassis_trim_active_r_deg;
/* Trial: signed left-minus-right feedback correction, split symmetrically. */
#define STEER_BOOT_RELATIVE_TRIM_DEG (-3.70f)
static float s_trim_rad[2];
static volatile uint32_t s_motor_rx_ms[MOTOR_COUNT];
static uint16_t s_trim_quiet_ticks;

static void steering_trim_update(uint8_t explicit_stop, const uint32_t rx_ms[MOTOR_COUNT])
{
    uint8_t quiet = 0U;
    if (explicit_stop && s_model_motor_seen_snapshot == ((1U << MOTOR_COUNT) - 1U)) {
        quiet = 1U;
        uint32_t now = bsp_tim_get_tick_ms();
        for (unsigned i = 0; i < MOTOR_COUNT; ++i) {
            int rpm = s_motor_state.feedback[i].speed;
            int limit = i < M_STEER_L ? 15 : 1;
            if (now - rx_ms[i] > 10U || rpm < -limit || rpm > limit) {
                quiet = 0U;
                break;
            }
        }
    }
    if (quiet) {
        if (s_trim_quiet_ticks < 300U) ++s_trim_quiet_ticks;
    } else {
        s_trim_quiet_ticks = 0U;
    }
    chassis_trim_ready = (s_trim_quiet_ticks == 300U);
    uint32_t request = chassis_trim_apply;
    if (!request) return;
    float l = chassis_steer_zero_trim_l_deg, r = chassis_steer_zero_trim_r_deg;
    if (s_trim_quiet_ticks != 300U) {
        chassis_trim_status = 2U;
    } else if (request != 1U || !isfinite(l) || !isfinite(r) ||
               fabsf(l) > 2.0f || fabsf(r) > 2.0f) {
        chassis_trim_status = 3U;
    } else {
        s_trim_rad[0] = l * (LIB_PI / 180.0f);
        s_trim_rad[1] = r * (LIB_PI / 180.0f);
        chassis_trim_active_l_deg = l;
        chassis_trim_active_r_deg = r;
        chassis_trim_status = 1U;
    }
    chassis_trim_apply = 0U;
}

void app_sentry_chassis_init(void)
{
    memset(&s_motion_state.cmd_speed, 0, sizeof(s_motion_state.cmd_speed));
    memset(&s_motion_state.tar_speed, 0, sizeof(s_motion_state.tar_speed));
    s_turn_cap_mm_s = 0.0f;
    s_reversal_braking = 0U;
#if SENTRY_CHASSIS_RAMP_ENABLE && !defined(SENTRY_HOST_NO_IMU)
    spin_guard_reset();
#endif
    s_reversal_boost = 0.0f;
    s_launch_min_accel = 0.0f;
    memset(&s_motion_state.planar_ramp,0,sizeof(s_motion_state.planar_ramp));
    lib_lpf_init(&s_power_state.measure_lpf, s_config.power_cutoff_hz);
    lib_lpf_init(&s_motion_state.omega_tx_lpf, s_config.omega_cutoff_hz);
    pid_init_all();
    s_model_motor_seen_mask = s_model_motor_seen_snapshot = 0U;
    s_trim_quiet_ticks = 0U;
    chassis_trim_ready = chassis_trim_status = chassis_trim_apply = 0U;
    const float half_trim = 0.5f * STEER_BOOT_RELATIVE_TRIM_DEG;
    s_trim_rad[0] = half_trim * (LIB_PI / 180.0f);
    s_trim_rad[1] = -s_trim_rad[0];
    chassis_trim_active_l_deg = half_trim;
    chassis_trim_active_r_deg = -half_trim;
    chassis_steer_zero_trim_l_deg = half_trim;
    chassis_steer_zero_trim_r_deg = -half_trim;
    s_model_meter_seen = s_model_meter_seen_snapshot = 0U;
    memset(&s_power_state.model, 0, sizeof(s_power_state.model));
    s_can1_tx_divider = 0U;
    /* TEMP_CHASSIS_VOFA_BEGIN 02_INIT */
    chassis_vofa_debug_reset();
#ifndef SENTRY_HOST_NO_IMU
    s_spin_lead_rad = 0.0f;
    s_preview = (yaw_shadow_t){0};
    s_preview_phase = 0U;
    s_motion_gyro_z = MOTION_GYRO_INVALID;
    s_yaw_applied = 0.0f;
#endif
    /* TEMP_CHASSIS_VOFA_END 02_INIT */
    drv_super_cap_init(&s_super_cap);
    memset(&s_super_cap_control, 0, sizeof(s_super_cap_control));
    s_super_cap_tx_tick_ms = bsp_tim_get_tick_ms() - s_config.super_cap_tx_interval_ms;
    s_referee_update_count = 0U;
    s_referee_rx_tick_ms = 0U;
    s_referee_is_valid = 0U;
    s_super_cap_is_online = 0U;

    bsp_can_rx_reg(&hcan2, SENTRY_CAN_CHASSIS_DRIVE_R, on_motor_feedback);
    bsp_can_rx_reg(&hcan2, SENTRY_CAN_CHASSIS_DRIVE_L, on_motor_feedback);
    bsp_can_rx_reg(&hcan2, SENTRY_CAN_CHASSIS_STEER_L, on_motor_feedback);
    bsp_can_rx_reg(&hcan2, SENTRY_CAN_CHASSIS_STEER_R, on_motor_feedback);
    bsp_can_rx_reg(&hcan2, SENTRY_CAN_CHASSIS_POWER, on_power_measure_feedback);
#if SENTRY_CHASSIS_VOFA_DEBUG_ENABLE
    bsp_can_rx_reg(&hcan2, DRV_POWER_CAN_ID_XTQZ, probe_xtqz_meter);
#endif
    drv_super_cap_port_can_init(&hcan2, on_super_cap_feedback);
    chassis_debug_publish();
}
void app_sentry_chassis_ctrl(void)
{
    chassis_vofa_begin_tick();
    app_chassis_comm_rx_t comm_rx;
    app_chassis_speed_cmd_t can_cmd;
    uint32_t irq_state = __get_PRIMASK();

    /* 复制 CAN 中断写入的反馈，确保本周期使用一致的数据。 */
    __disable_irq();
    memcpy(s_motor_state.feedback, s_motor_state.rx, sizeof(s_motor_state.feedback));
    s_model_motor_seen_snapshot = s_model_motor_seen_mask;
    uint32_t rx_ms[MOTOR_COUNT];
    for (unsigned i = 0; i < MOTOR_COUNT; ++i) rx_ms[i] = s_motor_rx_ms[i];
    __set_PRIMASK(irq_state);

    (void)app_chassis_comm_read_rx(&comm_rx);
    can_cmd = comm_rx.speed;
    /* 未收到速度指令或指令超时时立即停止，恢复通信后从零重新规划。 */
    uint8_t is_emergency_stop = !comm_rx.speed_is_valid
        || (uint32_t)(bsp_tim_get_tick_ms() - comm_rx.speed_rx_tick_ms)
            >= s_config.command_timeout_ms
        || can_cmd.vx == SENTRY_CHASSIS_ESTOP;
    steering_trim_update(comm_rx.speed_is_valid && can_cmd.vx == SENTRY_CHASSIS_ESTOP
        && (uint32_t)(bsp_tim_get_tick_ms() - comm_rx.speed_rx_tick_ms) < s_config.command_timeout_ms, rx_ms);
    super_cap_update(is_emergency_stop);
    power_update();

    /* 1 kHz 控制循环中每 5 次发送一次 CAN1 状态帧，即 200 Hz。 */
    uint8_t is_can1_tx_due = ++s_can1_tx_divider >= 5U;
    if (is_can1_tx_due) {
        s_can1_tx_divider = 0U;
    }

    if (is_emergency_stop) {
        chassis_reset();
        power_publish();
        chassis_can2_tx();
        if (is_can1_tx_due) {
            chassis_can1_tx();
        }
#ifndef SENTRY_HOST_NO_IMU
        s_spin_lead_rad = 0.0f;
        motion_gyro_sample();
#endif
        chassis_yaw_update(1U,0U);
        /* TEMP_CHASSIS_VOFA_BEGIN 04_ESTOP_SEND */
        chassis_vofa_debug_send(&comm_rx, is_emergency_stop, rx_ms);
        /* TEMP_CHASSIS_VOFA_END 04_ESTOP_SEND */
        chassis_debug_publish();
        return;
    }

    /* 将 0x111 命令解码为车体坐标系目标速度并限幅。 */
    s_motion_state.cmd_speed.vx_speed = lib_clamp((float)can_cmd.vx,
        -SENTRY_CHASSIS_VX_TAR_SPEED_MAX, SENTRY_CHASSIS_VX_TAR_SPEED_MAX);
    s_motion_state.cmd_speed.vy_speed = lib_clamp((float)can_cmd.vy,
        -SENTRY_CHASSIS_VY_TAR_SPEED_MAX, SENTRY_CHASSIS_VY_TAR_SPEED_MAX);
    /* 仅处理本周期副本，VOFA I3 仍然记录原始指令。 */
    if (can_cmd.vz >= -CHASSIS_OMEGA_DEADBAND_LSB && can_cmd.vz <= CHASSIS_OMEGA_DEADBAND_LSB) {
        can_cmd.vz = 0;
    }
    s_motion_state.cmd_speed.vw_speed = lib_clamp(
        (float)can_cmd.vz * APP_CHASSIS_OMEGA_RAD_S_PER_LSB,
        -SENTRY_CHASSIS_VW_TAR_SPEED_MAX, SENTRY_CHASSIS_VW_TAR_SPEED_MAX);
    /* 根据转向编码器和驱动转速更新两个舵轮当前状态。 */
    s_motion_state.wheel_cur[0].steer_angle = lib_rad_norm(
        SENTRY_SWERVE_L_CAL_ANGLE + s_trim_rad[0] + SENTRY_STEER_L_DIRECTION
        * lib_enc13_relative_rad(s_motor_state.feedback[M_STEER_L].angle,
                                 SENTRY_SWERVE_0_OFFSET));
    s_motion_state.wheel_cur[1].steer_angle = lib_rad_norm(
        SENTRY_SWERVE_R_CAL_ANGLE + s_trim_rad[1] + SENTRY_STEER_R_DIRECTION
        * lib_enc13_relative_rad(s_motor_state.feedback[M_STEER_R].angle,
                                 SENTRY_SWERVE_1_OFFSET));
    s_motion_state.wheel_cur[0].drive_speed = -lib_motor_rpm_to_mm_s(
        (float)s_motor_state.feedback[M_DRIVE_L].speed, SENTRY_WHEEL_RADIUS,
        DRV_MOTOR_M3508_REDUCTION);
    s_motion_state.wheel_cur[1].drive_speed = lib_motor_rpm_to_mm_s(
        (float)s_motor_state.feedback[M_DRIVE_R].speed, SENTRY_WHEEL_RADIUS,
        DRV_MOTOR_M3508_REDUCTION);
    s_motion_state.wheel_cur[0].drive_reversed = 0U;
    s_motion_state.wheel_cur[1].drive_reversed = 0U;

    forward_kinematics();
    /* 回中时舍弃尚未实现的规划速度，避免减速阶段继续追赶旧目标。 */
    if (s_motion_state.cmd_speed.vx_speed == 0.0f
        && s_motion_state.cmd_speed.vy_speed == 0.0f) {
        float vx = s_motion_state.tar_speed.vx_speed;
        float vy = s_motion_state.tar_speed.vy_speed;
        float speed_squared = vx * vx + vy * vy;
        if (speed_squared > 0.0f) {
            float scale = lib_clamp((vx * s_motion_state.cur_speed.vx_speed
                + vy * s_motion_state.cur_speed.vy_speed) / speed_squared, 0.0f, 1.0f);
            s_motion_state.tar_speed.vx_speed *= scale;
            s_motion_state.tar_speed.vy_speed *= scale;
        }
    }
    if (s_motion_state.cmd_speed.vw_speed == 0.0f
        && s_motion_state.tar_speed.vw_speed != 0.0f) {
        s_motion_state.tar_speed.vw_speed *= lib_clamp(
            s_motion_state.cur_speed.vw_speed / s_motion_state.tar_speed.vw_speed,
            0.0f, 1.0f);
    }
    uint32_t now = bsp_tim_get_tick_ms();
    unsigned fresh = s_model_motor_seen_snapshot == ((1U << MOTOR_COUNT)-1U);
    for (unsigned i=0; i<MOTOR_COUNT; ++i)
        if (now-rx_ms[i] > 10U) fresh = 0U;
#ifndef SENTRY_HOST_NO_IMU
    motion_gyro_sample();
#if SENTRY_CHASSIS_RAMP_ENABLE
    reversal_boost_update(s_motion_gyro_z, fresh);
#endif
#endif
    chassis_ramp_update(0.001f);
    app_sentry_chassis_speed_t wheel_input = s_motion_state.tar_speed;
#ifndef SENTRY_HOST_NO_IMU
    spin_lead_apply(&wheel_input, fresh);
#endif
    inverse_kinematics(&wheel_input);
    chassis_yaw_update(0U,fresh);
    (void)lib_lpf_update(&s_motion_state.omega_tx_lpf,
                         s_motion_state.cur_speed.vw_speed, 0.001f);
    chassis_pid();
    drive_integral_release(now, rx_ms);
    wheel_control();
    power_apply_limit();

#if SENTRY_CHASSIS_VOFA_DEBUG_ENABLE
    if (!chassis_scan_skip_motor_tx())
#endif
    {
        chassis_can2_tx();
    }
    if (is_can1_tx_due) {
        chassis_can1_tx();
    }

    memcpy(s_chassis_state.wheel_cur, s_motion_state.wheel_cur,
           sizeof(s_motion_state.wheel_cur));
    s_chassis_state.cur_speed = s_motion_state.cur_speed;
    power_publish();

    /* TEMP_CHASSIS_VOFA_BEGIN 03_SEND */
    chassis_vofa_debug_send(&comm_rx, is_emergency_stop, rx_ms);
    /* TEMP_CHASSIS_VOFA_END 03_SEND */
    chassis_debug_publish();
}
static void on_motor_feedback(uint32_t std_id, uint8_t *data,
                                       uint8_t len)
{
    if (!data || len != 8U) {
        return;
    }
    int motor_index = -1;
    switch (std_id) {
    case SENTRY_CAN_CHASSIS_DRIVE_R:   motor_index = M_DRIVE_R;   break;
    case SENTRY_CAN_CHASSIS_DRIVE_L:   motor_index = M_DRIVE_L;   break;
    case SENTRY_CAN_CHASSIS_STEER_L:   motor_index = M_STEER_L;   break;
    case SENTRY_CAN_CHASSIS_STEER_R:   motor_index = M_STEER_R;   break;
    default: return;
    }
    if (motor_index >= 0 && motor_index < MOTOR_COUNT) {
        drv_motor_data_t decoded = {0};
        drv_motor_solve_dji(data, &decoded);
        s_motor_rx_ms[motor_index] = bsp_tim_get_tick_ms();
        s_motor_state.rx[motor_index].angle = decoded.angle;
        s_motor_state.rx[motor_index].speed = decoded.speed;
        s_motor_state.rx[motor_index].current = decoded.current;
        s_model_motor_seen_mask |= (uint8_t)(1U << motor_index);
    }
}

static void on_power_measure_feedback(uint32_t std_id, uint8_t *data, uint8_t len)
{
    drv_power_data_t measured_power;

#if SENTRY_CHASSIS_VOFA_DEBUG_ENABLE
    ++s_probe_rx.frames_212;
#endif
    if (std_id != SENTRY_CAN_CHASSIS_POWER || !data || len != 8U) {
        return;
    }
    drv_power_solve(data, &measured_power);
    if (measured_power.bat_v < 500U || measured_power.bat_v > 6000U
        || !isfinite(measured_power.power)) {
        return;
    }

    s_power_state.rx = measured_power;
    s_model_meter_seen = 1U;
    /* TEMP_CHASSIS_VOFA_BEGIN 05_METER_COUNT */
    chassis_vofa_debug_meter_received();
    /* TEMP_CHASSIS_VOFA_END 05_METER_COUNT */
}

static void on_super_cap_feedback(uint32_t std_id, uint8_t *data, uint8_t len)
{
    (void)drv_super_cap_solve(&s_super_cap, std_id, data, len, bsp_tim_get_tick_ms());
}

static void super_cap_update(uint8_t is_emergency_stop)
{
    drv_referee_robot_status_t robot_status;
    uint32_t update_count;
    uint32_t now = bsp_tim_get_tick_ms();
    uint32_t irq_state = __get_PRIMASK();

    __disable_irq();
    const drv_referee_global_t *referee = drv_referee_get_data();
    robot_status = referee->robot_status;
    update_count = referee->robot_status_update_count;
    s_super_cap_is_online = drv_super_cap_is_online(
        &s_super_cap, now, s_config.super_cap_timeout_ms);
    __set_PRIMASK(irq_state);

    if (update_count != s_referee_update_count) {
        s_referee_update_count = update_count;
        s_referee_rx_tick_ms = now;
        s_referee_is_valid = 1U;
    }
    uint8_t referee_is_fresh = s_referee_is_valid
        && (uint32_t)(now - s_referee_rx_tick_ms) < s_config.referee_timeout_ms;
    drv_super_cap_control_t control = {
        .power_limit = referee_is_fresh
            ? lib_clamp((float)robot_status.chassis_power_limit, 0.0f, 655.35f) : 0.0f,
        .discharge_strategy = 255U,
        .enabled = referee_is_fresh && !is_emergency_stop
            && robot_status.power_management_chassis_output
            && robot_status.chassis_power_limit > 0U,
    };

    if ((uint32_t)(now - s_super_cap_tx_tick_ms) >= s_config.super_cap_tx_interval_ms) {
        /* CAN2 邮箱暂满时下周期重试；成功后再计发送间隔。 */
        if (drv_super_cap_port_can_tx(&hcan2, &control)) {
            s_super_cap_control = control;
            s_super_cap_tx_tick_ms = now;
        }
    }
}

const app_sentry_chassis_state_t *app_chassis_get_state(void)
{
    return &s_chassis_state;
}

static void chassis_reset(void)
{
    memset(s_motor_state.current, 0, sizeof(s_motor_state.current));
    memset(&s_motion_state.cmd_speed, 0, sizeof(s_motion_state.cmd_speed));
    memset(&s_motion_state.tar_speed, 0, sizeof(s_motion_state.tar_speed));
    s_turn_cap_mm_s = 0.0f;
    s_reversal_braking = 0U;
#if SENTRY_CHASSIS_RAMP_ENABLE && !defined(SENTRY_HOST_NO_IMU)
    /* A CAN timeout or ESTOP is not proof of stick neutral. Clear pending
     * timers but retain an existing lock until valid commands resume. */
    if (s_spin_guard.latched) s_spin_guard.calm_ms = 0U;
    else spin_guard_reset();
#endif
    s_reversal_boost = 0.0f;
    s_launch_min_accel = 0.0f;
    memset(&s_motion_state.planar_ramp, 0, sizeof(s_motion_state.planar_ramp));
    memset(&s_motion_state.cur_speed, 0, sizeof(s_motion_state.cur_speed));
    lib_lpf_init(&s_motion_state.omega_tx_lpf, s_config.omega_cutoff_hz);
    memset(&s_chassis_state, 0, sizeof(s_chassis_state));
    s_power_state.scale = 0.0f;
    pid_init_all();
}

#if SENTRY_CHASSIS_RAMP_ENABLE
/* 底盘平移减速、松杆及反打共用的基础减速度。用规划向量与两舵轮连线的锐角，正反向共用曲线。
 * 试验值按 0..90 度每 15 度插值，单位 mm/s^2。与 VOFA、IMU 无关。 */
static float release_decel(float x, float y)
{
    static const float limits[] = {
        SENTRY_CHASSIS_LINEAR_DECEL_MM_S2, 4500.0f, 4000.0f, 3500.0f,
        3200.0f, 3600.0f, SENTRY_CHASSIS_LINEAR_DECEL_MM_S2
    };
    float cross = y*SENTRY_WHEEL_HALF_BASE - x*SENTRY_WHEEL_HALF_TRACK;
    float dot = x*SENTRY_WHEEL_HALF_BASE + y*SENTRY_WHEEL_HALF_TRACK;
    float bin = atan2f(fabsf(cross), fabsf(dot)) * (12.0f / LIB_PI);
    if (!(bin >= 0.0f && bin < 6.0f)) return SENTRY_CHASSIS_LINEAR_DECEL_MM_S2;
    unsigned i = (unsigned)bin;
    return fminf(SENTRY_CHASSIS_LINEAR_DECEL_MM_S2,
                 limits[i] + (bin - (float)i) * (limits[i+1] - limits[i]));
}

/* Nonzero command relative to the module line: sin(2 theta) = 2 sin(theta) cos(theta). */
static float translation_accel(float x, float y)
{
    float cross = y*SENTRY_WHEEL_HALF_BASE - x*SENTRY_WHEEL_HALF_TRACK;
    float dot = x*SENTRY_WHEEL_HALF_BASE + y*SENTRY_WHEEL_HALF_TRACK;
    float sin2 = 2.0f*cross*dot / (cross*cross + dot*dot);
    return SENTRY_CHASSIS_LINEAR_ACCEL_MM_S2 * (1.0f - 0.5f*sin2*sin2);
}

/* Ignore stick direction jitter below 300 mm/s. As the chassis yaws, the
 * instantaneous limit can rise even with the stick held still. Allow a small
 * recovery, then blend back to the normal curve over 1800..2400 mm/s. */
static float launch_accel(float x, float y, float planned_sq)
{
    const float nominal = translation_accel(x, y);
    if (planned_sq >= 2400.0f*2400.0f) {
        s_launch_min_accel = 0.0f;
        return nominal;
    }
    if (planned_sq < 300.0f*300.0f || s_launch_min_accel == 0.0f)
        s_launch_min_accel = nominal;
    else
        s_launch_min_accel = fminf(s_launch_min_accel, nominal);

    float limit = s_launch_min_accel + 250.0f;
    if (planned_sq > 1800.0f*1800.0f) {
        float blend = (sqrtf(planned_sq) - 1800.0f) / 600.0f;
        limit += blend * (SENTRY_CHASSIS_LINEAR_ACCEL_MM_S2 - s_launch_min_accel);
    }
    return fminf(nominal, limit);
}

/* Limit the requested magnitude, never the current vector. The existing
 * 2-D ramp still bounds every output step. Keep raw commands for the
 * reversal decision, yaw control and telemetry. */
volatile uint32_t chassis_turn_limit_enable = 1U;
static float turn_target_scale(float cmd_sq, float planned_sq, float dot, float dt)
{
    const float corner = 2000.0f; /* mm/s */
    const float recovery = 1500.0f; /* mm/s^2 */
    const float cos15 = 0.96592583f, cos30 = 0.86602540f;
    const float full = sqrtf(SENTRY_CHASSIS_VX_TAR_SPEED_MAX * SENTRY_CHASSIS_VX_TAR_SPEED_MAX +
                             SENTRY_CHASSIS_VY_TAR_SPEED_MAX * SENTRY_CHASSIS_VY_TAR_SPEED_MAX);
    float cap = full;
    if (cmd_sq > corner*corner && planned_sq > 1000.0f*1000.0f) {
        float speed = sqrtf(planned_sq);
        float cosine = dot / (speed * sqrtf(cmd_sq));
        float turn = lib_clamp((cos15 - cosine) / (cos15 - cos30), 0.0f, 1.0f);
        float blend = fminf(1.0f, (speed - 1000.0f) / 400.0f);
        cap -= (full - corner) * turn * blend;
    }
    /* A fleeting alignment between two turns must not restore full speed. */
    if (s_turn_cap_mm_s > 0.0f)
        cap = fminf(cap, s_turn_cap_mm_s + recovery*dt);
    s_turn_cap_mm_s = cap < full ? cap : 0.0f;
    return s_turn_cap_mm_s > 0.0f && cmd_sq > cap*cap ? cap / sqrtf(cmd_sq) : 1.0f;
}
#endif

static void chassis_ramp_update(float dt)
{
#if SENTRY_CHASSIS_RAMP_ENABLE
    /* 仅凭现有 0x111 指令工作，不要求云台新增斜坡或角度报文。
     * 有明显自转指令时旁路平移限速，保持原本实测正常的方向变换。
     */
    s_motion_state.planar_ramp.x=s_motion_state.tar_speed.vx_speed;
    s_motion_state.planar_ramp.y=s_motion_state.tar_speed.vy_speed;
    app_sentry_velocity_ramp_t *ramp = &s_motion_state.planar_ramp;
    /* 云台逐步回中时，第一帧低于当前规划速度的同向指令即按夹角减速。
     * 按二维增量限幅，不能按比例缩放旧速度，否则会忽略新指令的方向。 */
    float x = s_motion_state.cmd_speed.vx_speed;
    float y = s_motion_state.cmd_speed.vy_speed;
    float cmd_sq = x*x + y*y;
    const float planned_sq = ramp->x*ramp->x + ramp->y*ramp->y;
    float omega = s_motion_state.cmd_speed.vw_speed;
    int translating = omega == 0.0f && s_motion_state.tar_speed.vw_speed == 0.0f &&
        ramp->rotation_speed == 0.0f && !ramp->spin_bypass;
#ifndef SENTRY_HOST_NO_IMU
    float guard_scale = spin_guard_update(translating, cmd_sq, planned_sq);
    if (s_spin_guard.latched) {
        /* A new stick or wheel command cannot bypass the neutral interlock. */
        omega = 0.0f;
        translating = 1;
    }
    if (guard_scale < 1.0f) {
        x *= guard_scale;
        y *= guard_scale;
        cmd_sq = x*x + y*y;
    }
#endif
    const float dot = x*ramp->x + y*ramp->y;
    /* Enter at >=135 degrees. Keep braking through direction jitter until
     * planned rest, a lateral/forward command, or a rotation request.
     * Never queue the reverse command: re-read the latest input each tick. */
    s_reversal_braking = translating && dot < 0.0f &&
        (s_reversal_braking || 2.0f*dot*dot >= cmd_sq*planned_sq);
    if (!s_reversal_braking) s_reversal_boost = 0.0f;
    /* Detect stick release or guard braking before the turn cap. A turn cap must not
     * invoke the slower release curve during a constant-speed turn. */
    const int slowing = s_reversal_braking ||
        (cmd_sq < planned_sq && (cmd_sq == 0.0f || dot > 0.0f));
    if (translating && !s_reversal_braking && cmd_sq > 0.0f && planned_sq > 0.0f &&
        chassis_turn_limit_enable == 1U) {
        float scale = turn_target_scale(cmd_sq, planned_sq, dot, dt);
        x *= scale;
        y *= scale;
        cmd_sq = x*x + y*y;
    } else {
        s_turn_cap_mm_s = 0.0f;
    }
    const int accelerating = cmd_sq > planned_sq &&
        (x-ramp->x)*ramp->x + (y-ramp->y)*ramp->y >= 0.0f;
    if (translating && (slowing || accelerating)) {
        const float target_x = s_reversal_braking ? 0.0f : x;
        const float target_y = s_reversal_braking ? 0.0f : y;
        float dx = target_x - ramp->x, dy = target_y - ramp->y;
        float distance = sqrtf(dx*dx + dy*dy);
        if (slowing) s_launch_min_accel = 0.0f;
        float limit = slowing ? release_decel(ramp->x, ramp->y)
                              : launch_accel(x, y, planned_sq);
        if (s_reversal_braking)
            limit = fminf(SENTRY_CHASSIS_LINEAR_DECEL_MM_S2, limit * (1.0f + s_reversal_boost));
        float step = limit * dt;
        if (distance > step) {
            float fraction = step / distance;
            ramp->x += dx * fraction;
            ramp->y += dy * fraction;
        } else {
            s_launch_min_accel = 0.0f;
            s_reversal_braking = 0U;
            s_reversal_boost = 0.0f;
            ramp->x = target_x;
            ramp->y = target_y;
        }
    } else {
        s_launch_min_accel = 0.0f;
        app_sentry_velocity_ramp_update_for_motion(ramp,
            x, y,
            omega, dt);
    }
    s_motion_state.tar_speed.vx_speed = s_motion_state.planar_ramp.x;
    s_motion_state.tar_speed.vy_speed = s_motion_state.planar_ramp.y;
    float dw = omega - s_motion_state.tar_speed.vw_speed;
    float max_angular_step = (dw * s_motion_state.tar_speed.vw_speed < 0.0f
        ? SENTRY_CHASSIS_ANGULAR_DECEL_RAD_S2
        : SENTRY_CHASSIS_ANGULAR_ACCEL_RAD_S2) * dt;
    s_motion_state.tar_speed.vw_speed += lib_clamp(dw, -max_angular_step, max_angular_step);
#else
    (void)dt;
    s_motion_state.tar_speed = s_motion_state.cmd_speed;
#endif
}

static void inverse_kinematics(const app_sentry_chassis_speed_t *tar_speed)
{
    float vx_tar_speed = lib_clamp(tar_speed->vx_speed, -SENTRY_CHASSIS_VX_TAR_SPEED_MAX, SENTRY_CHASSIS_VX_TAR_SPEED_MAX);
    float vy_tar_speed = lib_clamp(tar_speed->vy_speed, -SENTRY_CHASSIS_VY_TAR_SPEED_MAX, SENTRY_CHASSIS_VY_TAR_SPEED_MAX);
    float vw_tar_speed = lib_clamp(tar_speed->vw_speed, -SENTRY_CHASSIS_VW_TAR_SPEED_MAX, SENTRY_CHASSIS_VW_TAR_SPEED_MAX);

    for (int i = 0; i < 2; i++) {
        float sign = (i == 0) ? 1.0f : -1.0f;
        float wheel_vx_tar_speed = vx_tar_speed - sign * vw_tar_speed * SENTRY_WHEEL_HALF_TRACK;
        float wheel_vy_tar_speed = vy_tar_speed + sign * vw_tar_speed * SENTRY_WHEEL_HALF_BASE;

        float wheel_tar_speed = sqrtf(wheel_vx_tar_speed * wheel_vx_tar_speed + wheel_vy_tar_speed * wheel_vy_tar_speed);
        if (wheel_tar_speed < 1.0f) {
            s_motion_state.wheel_tar[i].steer_angle = s_motion_state.wheel_cur[i].steer_angle;
            s_motion_state.wheel_tar[i].drive_speed = 0.0f;
            s_motion_state.wheel_tar[i].drive_reversed = 0U;
            continue;
        }
        float wheel_tar_angle = atan2f(wheel_vy_tar_speed, wheel_vx_tar_speed);

        float steer_angle_error = lib_get_shortest_path(wheel_tar_angle, s_motion_state.wheel_cur[i].steer_angle);

        if (fabsf(steer_angle_error) > LIB_PI * 0.5f) {
            s_motion_state.wheel_tar[i].drive_reversed = 1U;
            s_motion_state.wheel_tar[i].steer_angle = lib_rad_norm(
                wheel_tar_angle + (steer_angle_error > 0.0f ? -LIB_PI : LIB_PI));
        } else {
            s_motion_state.wheel_tar[i].drive_reversed = 0U;
            s_motion_state.wheel_tar[i].steer_angle = wheel_tar_angle;
        }
        s_motion_state.wheel_tar[i].drive_speed = (s_motion_state.wheel_tar[i].drive_reversed ? -wheel_tar_speed : wheel_tar_speed);
    }
}

static void forward_kinematics(void)
{
    float wheel_vx_cur_speed[2], wheel_vy_cur_speed[2];
    for (int i = 0; i < 2; i++) {
        float wheel_cur_speed = lib_motor_rpm_to_mm_s(
            (float)s_motor_state.feedback[s_drive_index[i]].speed, SENTRY_WHEEL_RADIUS,
            DRV_MOTOR_M3508_REDUCTION) * s_drive_direction[i];
        float wheel_cur_angle = s_motion_state.wheel_cur[i].steer_angle;
        wheel_vx_cur_speed[i] = wheel_cur_speed * cosf(wheel_cur_angle);
        wheel_vy_cur_speed[i] = wheel_cur_speed * sinf(wheel_cur_angle);
    }
    float half_track = SENTRY_WHEEL_HALF_TRACK;
    float half_base = SENTRY_WHEEL_HALF_BASE;
    s_motion_state.cur_speed.vx_speed = (wheel_vx_cur_speed[0] + wheel_vx_cur_speed[1]) * 0.5f;
    s_motion_state.cur_speed.vy_speed = (wheel_vy_cur_speed[0] + wheel_vy_cur_speed[1]) * 0.5f;
    s_motion_state.cur_speed.vw_speed = (half_track * (wheel_vx_cur_speed[1] - wheel_vx_cur_speed[0])
                     + half_base * (wheel_vy_cur_speed[0] - wheel_vy_cur_speed[1]))
                    / (2.0f * (half_track * half_track + half_base * half_base));
}

static void chassis_pid(void)
{
    float fx = lib_pid_calc(&s_control_state.x, s_motion_state.tar_speed.vx_speed, s_motion_state.cur_speed.vx_speed, 0.001f);
    float fy = lib_pid_calc(&s_control_state.y, s_motion_state.tar_speed.vy_speed, s_motion_state.cur_speed.vy_speed, 0.001f);
    float torque = lib_pid_calc(&s_control_state.w, s_motion_state.tar_speed.vw_speed, s_motion_state.cur_speed.vw_speed, 0.001f);
    chassis_wrench_allocate(fx, fy, torque);
}

static void chassis_wrench_allocate(float fx, float fy, float torque)
{
    float half_track = SENTRY_WHEEL_HALF_TRACK;
    float half_base = SENTRY_WHEEL_HALF_BASE;
    float lever_squared = half_track * half_track + half_base * half_base;

    int i;
    for (i = 0; i < 2; i++) {
        float sign = (i == 0) ? 1.0f : -1.0f;
        float fix = fx * 0.5f - sign * torque * half_track / (2.0f * lever_squared);
        float fiy = fy * 0.5f + sign * torque * half_base / (2.0f * lever_squared);
        float wheel_cur_angle = s_motion_state.wheel_cur[i].steer_angle;

        float current_ff = (fix * cosf(wheel_cur_angle) + fiy * sinf(wheel_cur_angle))
                         * SENTRY_WHEEL_RADIUS / DRV_MOTOR_M3508_REDUCTION;
        s_motor_state.drive_current_ff[i] = (int16_t)lib_clamp(current_ff,
            DRV_MOTOR_M3508_CURRENT_MIN, DRV_MOTOR_M3508_CURRENT_MAX);
    }
}

static void wheel_control(void)
{
    int i;
    for (i = 0; i < 2; i++) {
        uint8_t drive_index = s_drive_index[i];
        float drive_tar_speed = s_motion_state.wheel_tar[i].drive_speed * s_drive_direction[i];
        float drive_cur_speed = lib_motor_rpm_to_mm_s((float)s_motor_state.feedback[drive_index].speed,
        SENTRY_WHEEL_RADIUS,DRV_MOTOR_M3508_REDUCTION);
        float drive_current_ff = (float)s_motor_state.drive_current_ff[i]
                               * s_drive_direction[i];
        float drive_current = lib_pid_ff_calc(&s_control_state.drive[i], drive_tar_speed,
                                               drive_cur_speed, drive_current_ff, 0.0f, 0.001f);
        drive_current = lib_clamp(drive_current, DRV_MOTOR_M3508_CURRENT_MIN, DRV_MOTOR_M3508_CURRENT_MAX);
        s_motor_state.current[drive_index] = (int16_t)drive_current;

        float steer_measure = s_motion_state.wheel_cur[i].steer_angle;
        /* 将目标展开到反馈附近，让 PID 的 target - measure 始终取最短角差。 */
        float steer_target = steer_measure + lib_get_shortest_path(
            s_motion_state.wheel_tar[i].steer_angle, steer_measure);
        float steer_speed = (float)s_motor_state.feedback[M_STEER_L + i].speed;

        float steer_current = lib_pid_pos_calc(
            &s_control_state.steer[i], steer_target, steer_measure,
            0.0f, 0.0f, steer_speed, 0.001f);
        steer_current *= s_steer_direction[i];
        steer_current = lib_clamp(steer_current, DRV_MOTOR_GM6020_CURRENT_MIN, DRV_MOTOR_GM6020_CURRENT_MAX);
        s_motor_state.current[M_STEER_L + i] = (int16_t)steer_current;
    }
}

static void power_update(void)
{
    drv_power_data_t measured_power;

    power_measure_read_snapshot(&measured_power);
    (void)lib_lpf_update(
        &s_power_state.measure_lpf, measured_power.power, 0.001f);
    s_power_state.measured_power = fmaxf(s_power_state.measure_lpf.out, 0.0f);
    s_chassis_state.battery_voltage = measured_power.bat_v / 100.0f;
    s_chassis_state.battery_current = measured_power.bat_i / 100.0f;
    /* Feedback-only estimate; raw torque current and rotor RPM share the motor's sign. */
    int16_t current_raw[MOTOR_COUNT], rotor_rpm[MOTOR_COUNT];
    for (unsigned i = 0U; i < MOTOR_COUNT; ++i) {
        current_raw[i] = s_motor_state.feedback[i].current;
        rotor_rpm[i] = s_motor_state.feedback[i].speed;
    }
    app_sentry_power_model_evaluate(&s_power_state.model_config, current_raw, rotor_rpm,
        s_model_motor_seen_snapshot, measured_power.power, s_model_meter_seen_snapshot,
        s_power_state.tar_power, &s_power_state.model);
}

static void power_measure_read_snapshot(drv_power_data_t *power)
{
    uint32_t irq_state = __get_PRIMASK();

    __disable_irq();
    *power = s_power_state.rx;
    s_model_meter_seen_snapshot = s_model_meter_seen;
    /* TEMP_CHASSIS_VOFA_BEGIN 06_METER_SNAPSHOT */
    chassis_vofa_debug_meter_snapshot();
    /* TEMP_CHASSIS_VOFA_END 06_METER_SNAPSHOT */
    __set_PRIMASK(irq_state);
}

static void power_apply_limit(void)
{
    if (s_power_state.tar_power <= 0.0f) {
        lib_pid_reset(&s_control_state.power);
        s_power_state.scale = 0.0f;
    } else {
        float correction = lib_pid_calc(&s_control_state.power,
                                        s_power_state.tar_power,
                                        s_power_state.measured_power, 0.001f);
        s_power_state.scale = lib_clamp(1.0f + correction, 0.0f, 1.0f);
    }

    for (int i = 0; i < MOTOR_COUNT; i++) {
        s_motor_state.current[i] = (int16_t)(s_motor_state.current[i]
                                            * s_power_state.scale);
    }
}

static void power_publish(void)
{
    s_chassis_state.cur_power = s_power_state.measured_power;
    s_chassis_state.tar_power = s_power_state.tar_power;
    s_chassis_state.power_scale = s_power_state.scale;
}

static void chassis_can2_tx(void)
{
    uint8_t frame[8];

    /* 0x200：[右驱动、左驱动]电流帧。 */
    memset(frame, 0, sizeof(frame));
    frame[0] = LIB_HI_BYTE(s_motor_state.current[M_DRIVE_R]);
    frame[1] = LIB_LO_BYTE(s_motor_state.current[M_DRIVE_R]);
    frame[2] = LIB_HI_BYTE(s_motor_state.current[M_DRIVE_L]);
    frame[3] = LIB_LO_BYTE(s_motor_state.current[M_DRIVE_L]);
    uint8_t drive_status = bsp_can_tx(&hcan2, SENTRY_CAN_CHASSIS_TX_DRIVE, frame);
#if SENTRY_CHASSIS_VOFA_DEBUG_ENABLE
    if ((chassis_vofa_mode == 11U || chassis_vofa_mode == 12U) && drive_status == 0U) ++s_scan_tx.drive_accepted;
#else
    (void)drive_status;
#endif
/* 0x1FF：[左转向、右转向]电流帧。 */
    memset(frame, 0, sizeof(frame));
    frame[0] = LIB_HI_BYTE(s_motor_state.current[M_STEER_L]);
    frame[1] = LIB_LO_BYTE(s_motor_state.current[M_STEER_L]);
    frame[2] = LIB_HI_BYTE(s_motor_state.current[M_STEER_R]);
    frame[3] = LIB_LO_BYTE(s_motor_state.current[M_STEER_R]);
    uint8_t steer_status = bsp_can_tx(&hcan2, SENTRY_CAN_CHASSIS_TX_STEER, frame);
#if SENTRY_CHASSIS_VOFA_DEBUG_ENABLE
    if ((chassis_vofa_mode == 11U || chassis_vofa_mode == 12U) && steer_status == 0U) ++s_scan_tx.steer_accepted;
#else
    (void)steer_status;
#endif
}

static void chassis_can1_tx(void)
{

    int16_t power_x100 = (int16_t)lib_clamp(
        s_power_state.measured_power * 100.0f, -32768.0f, 32767.0f);

    (void)app_chassis_comm_power_tx(power_x100);
    (void)app_chassis_comm_omega_tx(s_motion_state.omega_tx_lpf.out);
}

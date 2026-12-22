//
// Created by 33140 on 2026/11/29.
//

#include "App/Armored/gimbal/app_Armored_extension_ctrl.h"
#include "Config/armored/armored_cfg.h"
#include "Bsp/bsp_can.h"
#include "Drv/Drv_motor/drv_motor.h"
#include "Lib/Lib_math/lib_math.h"
#include "Lib/Lib_pid/lib_pid.h"

#include <math.h>

#define M3508_COUNTS_PER_REV 8192
#define EXTENSION_CTRL_DT (EXTENSION_CTRL_PERIOD_MS * 0.001f)
#define EXTENSION_MAX_ACCEL_RPM_S 2200.0f

typedef struct {
    drv_motor_data_t motor_data;
    int32_t position_count;
    bool encoder_initialized;
    lib_pid_t speed_loop;
    lib_pid_t position_loop;
    float tar_omega_speed;
    int16_t send_current;
} app_extension_motor_t;

/* 快照中的位置已统一为伸出为正，速度保留电机反馈方向。 */
typedef struct {
    int32_t left_count;
    int32_t right_count;
    int16_t left_rpm;
    int16_t right_rpm;
} extension_feedback_t;

typedef enum {
    EXTENSION_STOPPED,
    EXTENSION_RATE,
    EXTENSION_POSITION
} extension_mode_t;

typedef struct {
    extension_mode_t mode;
    float reference_count;  // 限位后的公共目标，速度模式保留不足一个计数的增量。
    float filtered_speed_diff_rad_s;
    int32_t start_count;
    int32_t goal_count;
    double elapsed;
    double duration;
} extension_ctrl_t;

static app_extension_motor_t motor_left;
static app_extension_motor_t motor_right;
static app_extension_motor_t motor_high_l;
static app_extension_motor_t motor_high_r;
static extension_ctrl_t s_extension;
static extension_ctrl_t s_lift;

/* 固定的轴配置与可重置的控制状态分开，停止一轴不会影响另一轴。 */
typedef struct {
    app_extension_motor_t *left;
    app_extension_motor_t *right;
    extension_ctrl_t *ctrl;
    int32_t max_count;
    uint8_t left_slot;
    uint8_t right_slot;
} gantry_axis_t;

#define GANTRY_ID_IN_GROUP(id) ((id) >= 0x201U && (id) <= 0x204U)
#if !GANTRY_ID_IN_GROUP(EXTENSION_MOTOR_L_FEEDBACK_ID) || !GANTRY_ID_IN_GROUP(EXTENSION_MOTOR_R_FEEDBACK_ID) || \
    !GANTRY_ID_IN_GROUP(EXTENSION_MOTOR_HIGH_L_FEEDBACK_ID) || !GANTRY_ID_IN_GROUP(EXTENSION_MOTOR_HIGH_R_FEEDBACK_ID)
#error "Gantry motor ID outside the M3508 0x200 current group"
#endif

static const gantry_axis_t s_flat_axis = {
    &motor_left, &motor_right, &s_extension, EXTENSION_MAX_COUNT,
    EXTENSION_MOTOR_L_FEEDBACK_ID - 0x201U, EXTENSION_MOTOR_R_FEEDBACK_ID - 0x201U
};
static const gantry_axis_t s_high_axis = {
    &motor_high_l, &motor_high_r, &s_lift, LIFT_MAX_COUNT,
    EXTENSION_MOTOR_HIGH_L_FEEDBACK_ID - 0x201U, EXTENSION_MOTOR_HIGH_R_FEEDBACK_ID - 0x201U
};

static uint8_t s_ticks;
static volatile uint32_t s_can_tx_failures;  // Watch 记录 CAN2 提交失败的帧数。

static void gantry_frame_pid_flat_init(app_extension_motor_t *motor)
{
    lib_pid_init(&motor->speed_loop, 0.5f, 0.001f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f,
                 DRV_MOTOR_M3508_CURRENT_MIN, DRV_MOTOR_M3508_CURRENT_MAX, 216.0f);
    lib_pid_init(&motor->position_loop, 0.5f, 0.01f, 0.1f, 0.0f, 0.0f, 0.0f, 0.0f,
                 -1638, 1638, 0.0f);
}

/** 用升降架专用的 PID 参数初始化单台电机，左右电机各自保存位置环和速度环状态。 */
static void gantry_frame_pid_lift_init(app_extension_motor_t *motor)
{
    lib_pid_init(&motor->speed_loop, 3.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f,
                 DRV_MOTOR_M3508_CURRENT_MIN, DRV_MOTOR_M3508_CURRENT_MAX, 216.0f);
    lib_pid_init(&motor->position_loop, 1.0f, 0.0f, 0.011f, 0.0f, 0.0f, 0.0f, 0.0f,
                 -1638, 1638, 0.0f);
}

static void gantry_frame_accumulate_encoder(app_extension_motor_t *motor,
                                            uint16_t new_angle)
{
    int32_t delta = (int32_t)new_angle - (int32_t)motor->motor_data.angle;
    // 8191 → 0 算 +1，0 → 8191 算 -1。
    if (delta > M3508_COUNTS_PER_REV / 2) {
        delta -= M3508_COUNTS_PER_REV;
    } else if (delta < -(M3508_COUNTS_PER_REV / 2)) {
        delta += M3508_COUNTS_PER_REV;
    }
    motor->position_count += delta;
    // 伸出位置最小为零。左侧伸出时原始计数减小，右侧则增大。
    if ((motor == &motor_left && motor->position_count > 0) ||
        (motor == &motor_right && motor->position_count < 0)) {
        motor->position_count = 0;
    }
}

static void gantry_pack_axis(uint8_t frame[8], const gantry_axis_t *axis)
{
    drv_motor_set_dji(frame, axis->left_slot, axis->left->send_current);
    drv_motor_set_dji(frame, axis->right_slot, axis->right->send_current);
}

uint8_t gantry_frame_send_currents(void)
{
    uint8_t frame[8] = {0};
    gantry_pack_axis(frame, &s_flat_axis);
    gantry_pack_axis(frame, &s_high_axis);
    const uint8_t status = bsp_can_tx(&hcan2, 0x200U, frame);
    s_can_tx_failures += status;
    return status;
}

/**
 * 根据左右位置差和滤波后的实际速度差做同步纠偏。
 * 只减慢沿指令方向领先的一侧，目标转速最低减到零。
 * 修正后的目标转速写入 tar_omega_speed，供速度环使用。
 */
static void gantry_frame_update_synchronized_speed(const gantry_axis_t *axis,
                                                   int32_t reference_count,
                                                   const extension_feedback_t *feedback,
                                                   float left_actual_rad_s,
                                                   float right_actual_rad_s,
                                                   float dt)
{
    const float sync_kp_rad_s_per_count = 0.02f;//位置纠偏
    const float sync_velocity_gain = 1;//速度纠偏
    const float speed_diff_filter_time_s = 0.012f;
    const float nominal_speed_rad_s = lib_rpm_to_rad_s(EXTENSION_MAX_SPEED_RPM);
    const float max_correction_rad_s = 0.20f * nominal_speed_rad_s;

    // 与传入的实际转速一致，位置和目标转速也以伸出或上升为正。
    const float left_count = (float)feedback->left_count;
    const float right_count = (float)feedback->right_count;
    float left_speed_rad_s = -lib_pid_calc(
        &axis->left->position_loop,
        -(float)reference_count,
        -left_count,
        dt);
    float right_speed_rad_s = lib_pid_calc(
        &axis->right->position_loop,
        (float)reference_count,
        right_count,
        dt);

    const float skew_count = left_count - right_count;
    const float speed_diff_rad_s = left_actual_rad_s - right_actual_rad_s;
    const float filter_weight = dt / (speed_diff_filter_time_s + dt);
    axis->ctrl->filtered_speed_diff_rad_s +=
        filter_weight * (speed_diff_rad_s - axis->ctrl->filtered_speed_diff_rad_s);
    // 起步时用实际速度差提前纠偏，位置差继续用于修正累计偏差。
    const float correction_rad_s = lib_clamp(skew_count * sync_kp_rad_s_per_count +
                                             axis->ctrl->filtered_speed_diff_rad_s * sync_velocity_gain,
                                             -max_correction_rad_s, max_correction_rad_s);
    // 当位置环要求的转速超出轨迹额定转速时，按该侧指令幅度放大纠偏。
    const float left_correction_rad_s = correction_rad_s *
        fmaxf(1.0f, fabsf(left_speed_rad_s) / nominal_speed_rad_s);
    const float right_correction_rad_s = correction_rad_s *
        fmaxf(1.0f, fabsf(right_speed_rad_s) / nominal_speed_rad_s);
    // 只降低沿指令方向领先一侧的转速，最低减到零。
    if (correction_rad_s > 0.0f) {
        left_speed_rad_s -= lib_clamp(left_speed_rad_s, 0.0f, left_correction_rad_s);
        right_speed_rad_s -= lib_clamp(right_speed_rad_s, -right_correction_rad_s, 0.0f);
    } else {
        left_speed_rad_s -= lib_clamp(left_speed_rad_s, left_correction_rad_s, 0.0f);
        right_speed_rad_s -= lib_clamp(right_speed_rad_s, 0.0f, -right_correction_rad_s);
    }
    axis->left->tar_omega_speed = -left_speed_rad_s;
    axis->right->tar_omega_speed = right_speed_rad_s;
}

static void gantry_frame_apply_speed_loop(app_extension_motor_t *motor,
                                        float measured_speed_rad_s, float dt)
{
    const float current = lib_pid_calc(&motor->speed_loop, motor->tar_omega_speed,
                                       measured_speed_rad_s, dt);
    motor->send_current = (int16_t)lib_clamp(current, DRV_MOTOR_M3508_CURRENT_MIN,
                                           DRV_MOTOR_M3508_CURRENT_MAX);
}

static void gantry_apply_target(const gantry_axis_t *axis, float target_count,
                                   const extension_feedback_t *feedback)
{
    axis->ctrl->reference_count = lib_clamp(target_count, EXTENSION_MIN_COUNT, axis->max_count);
    const int32_t reference = (int32_t)lroundf(axis->ctrl->reference_count);
    const float left_rad_s = lib_rpm_to_rad_s(feedback->left_rpm);
    const float right_rad_s = lib_rpm_to_rad_s(feedback->right_rpm);
    gantry_frame_update_synchronized_speed(axis, reference, feedback, -left_rad_s, right_rad_s, EXTENSION_CTRL_DT);
    gantry_frame_apply_speed_loop(axis->left, left_rad_s, EXTENSION_CTRL_DT);
    gantry_frame_apply_speed_loop(axis->right, right_rad_s, EXTENSION_CTRL_DT);
}

static void gantry_frame_feedback(uint32_t std_id, uint8_t *data, uint8_t len)
{
    if (len != 8U || data == NULL || data[0] >= 0x20U) {
        return;
    }
    app_extension_motor_t *motor;
    switch (std_id) {
    case EXTENSION_MOTOR_L_FEEDBACK_ID:
        motor = &motor_left;
        break;
    case EXTENSION_MOTOR_R_FEEDBACK_ID:
        motor = &motor_right;
        break;
    case EXTENSION_MOTOR_HIGH_L_FEEDBACK_ID:
        motor = &motor_high_l;
        break;
    case EXTENSION_MOTOR_HIGH_R_FEEDBACK_ID:
        motor = &motor_high_r;
        break;
    default:
        return;
    }
    drv_motor_data_t feedback = motor->motor_data;
    drv_motor_solve_dji(data, &feedback);
    /* 各电机的第一帧建立零点，后续帧用上一次保存的角度计算增量。 */

    if (motor->encoder_initialized) {
        gantry_frame_accumulate_encoder(motor, feedback.angle);
    }
    motor->motor_data = feedback;
    motor->encoder_initialized = 1U;
}

void app_armored_extension_init(void)
{
    gantry_frame_pid_flat_init(&motor_left);
    gantry_frame_pid_flat_init(&motor_right);
    gantry_frame_pid_lift_init(&motor_high_l);
    gantry_frame_pid_lift_init(&motor_high_r);
    s_lift = (extension_ctrl_t){0};
    motor_high_l.tar_omega_speed = motor_high_r.tar_omega_speed = 0.0f;
    motor_high_l.send_current = motor_high_r.send_current = 0;
    s_extension = (extension_ctrl_t){0};
    s_ticks = 0U;
    s_can_tx_failures = 0U;
    motor_left.tar_omega_speed = motor_right.tar_omega_speed = 0.0f;
    motor_left.send_current = motor_right.send_current = 0;
    bsp_can_rx_reg(&hcan2, EXTENSION_MOTOR_HIGH_L_FEEDBACK_ID, gantry_frame_feedback);
    bsp_can_rx_reg(&hcan2, EXTENSION_MOTOR_HIGH_R_FEEDBACK_ID, gantry_frame_feedback);
    bsp_can_rx_reg(&hcan2, EXTENSION_MOTOR_L_FEEDBACK_ID, gantry_frame_feedback);
    bsp_can_rx_reg(&hcan2, EXTENSION_MOTOR_R_FEEDBACK_ID, gantry_frame_feedback);
}

bool app_armored_extension_tick_1khz(void)
{
    if (++s_ticks < EXTENSION_CTRL_PERIOD_MS) {
        return false;
    }
    s_ticks = 0U;
    return true;
}

static void gantry_zero_current(const gantry_axis_t *axis)
{
    /* 保留编码器零点、累计位置和分频相位，下一次使能从实测位置起步。 */
    *axis->ctrl = (extension_ctrl_t){0};
    lib_pid_reset(&axis->left->position_loop);
    lib_pid_reset(&axis->left->speed_loop);
    lib_pid_reset(&axis->right->position_loop);
    lib_pid_reset(&axis->right->speed_loop);
    axis->left->tar_omega_speed = axis->right->tar_omega_speed = 0.0f;
    axis->left->send_current = axis->right->send_current = 0;
}

static bool gantry_begin_cycle(const gantry_axis_t *axis, extension_feedback_t *feedback)
{
    /* 每周期只取一次反馈，避免 CAN 中断在限位判断和 PID 之间改变数据。 */
    const uint32_t irq_state = __get_PRIMASK();
    __disable_irq();
    const bool ready = axis->left->encoder_initialized && axis->right->encoder_initialized;
    feedback->left_count = -axis->left->position_count;
    feedback->right_count = axis->right->position_count;
    feedback->left_rpm = axis->left->motor_data.speed;
    feedback->right_rpm = axis->right->motor_data.speed;
    __set_PRIMASK(irq_state);

    if (ready && axis->ctrl->mode == EXTENSION_STOPPED) {
        const float mean_count = 0.5f * ((float)feedback->left_count + (float)feedback->right_count);
        axis->ctrl->reference_count = lib_clamp(mean_count, EXTENSION_MIN_COUNT, axis->max_count);
    }
    return ready;
}

static void gantry_ctrl_rate(const gantry_axis_t *axis, float speed_rpm)
{
    extension_feedback_t feedback;
    if (!isfinite(speed_rpm) || !gantry_begin_cycle(axis, &feedback)) {
        gantry_zero_current(axis);
        return;
    }

    /* 从位置模式切入时延续当前插值点，松开摇杆不会跳到旧目标或轨迹终点。 */
    axis->ctrl->mode = EXTENSION_RATE;
    const bool can_extend = feedback.left_count < axis->max_count &&
                            feedback.right_count < axis->max_count;
    const bool can_retract = feedback.left_count > EXTENSION_MIN_COUNT &&
                             feedback.right_count > EXTENSION_MIN_COUNT;
    float target_count = axis->ctrl->reference_count;
    if ((speed_rpm > 0.0f && can_extend) || (speed_rpm < 0.0f && can_retract)) {
        const float rpm = lib_clamp(speed_rpm, -EXTENSION_MAX_SPEED_RPM, EXTENSION_MAX_SPEED_RPM);
        target_count += rpm * (M3508_COUNTS_PER_REV / 60.0f) * EXTENSION_CTRL_DT;
    }
    gantry_apply_target(axis, target_count, &feedback);
}

void extension_stop(void)
{
    gantry_zero_current(&s_flat_axis);
}

void extension_ctrl_rate(float speed_rpm)
{
    gantry_ctrl_rate(&s_flat_axis, speed_rpm);
}

void lift_stop(void)
{
    gantry_zero_current(&s_high_axis);
}

void lift_ctrl_rate(float speed_rpm)
{
    gantry_ctrl_rate(&s_high_axis, speed_rpm);
}

void lift_ctrl_position(int32_t target_count)
{
    extension_feedback_t feedback;
    if (!gantry_begin_cycle(&s_high_axis, &feedback)) {
        gantry_zero_current(&s_high_axis);
        return;
    }
    /* 与云端一致，限幅后直接进入位置环，不经过伸缩的三次插值。 */
    s_lift.mode = EXTENSION_POSITION;
    gantry_apply_target(&s_high_axis, (float)target_count, &feedback);
}

static void extension_start_trajectory(int32_t goal_count, float max_speed_rpm)
{
    /* 从上一周期交给位置环的参考点重新规划，丢弃中断前的旧轨迹。 */
    s_extension.start_count = (int32_t)lroundf(s_extension.reference_count);
    s_extension.goal_count = goal_count;
    s_extension.elapsed = 0.0;
    const double distance = fabs((double)goal_count - s_extension.start_count);
    const double counts_per_rpm = M3508_COUNTS_PER_REV / 60.0;
    const double max_speed = fminf(max_speed_rpm, EXTENSION_MAX_SPEED_RPM) * counts_per_rpm;
    const double max_accel = EXTENSION_MAX_ACCEL_RPM_S * counts_per_rpm;
    /* 三次插值的峰值速度为 1.5d/T，峰值加速度为 6d/T²。 */
    s_extension.duration = fmax(1.5 * distance / max_speed, sqrt(6.0 * distance / max_accel));
}

void extension_ctrl_position(int32_t target_count, float max_speed_rpm)
{
    extension_feedback_t feedback;
    if (!isfinite(max_speed_rpm) || max_speed_rpm <= 0.0f || !gantry_begin_cycle(&s_flat_axis, &feedback)) {
        extension_stop();
        return;
    }

    const int32_t goal = (int32_t)lib_clamp((float)target_count, EXTENSION_MIN_COUNT, EXTENSION_MAX_COUNT);
    /* 切入时立即规划。连续定位时沿用原策略，走完当前段才接收新目标。 */
    if (s_extension.mode != EXTENSION_POSITION ||
        (s_extension.elapsed >= s_extension.duration && goal != s_extension.goal_count)) {
        extension_start_trajectory(goal, max_speed_rpm);
    }
    s_extension.mode = EXTENSION_POSITION;

    s_extension.elapsed = fmin(s_extension.elapsed + EXTENSION_CTRL_DT, s_extension.duration);
    int32_t reference = s_extension.goal_count;
    if (s_extension.elapsed < s_extension.duration) {
        const double u = s_extension.elapsed / s_extension.duration;
        const double progress = u * u * (3.0 - 2.0 * u);
        const double distance = (double)s_extension.goal_count - s_extension.start_count;
        reference = (int32_t)lround(s_extension.start_count + distance * progress);
    }
    gantry_apply_target(&s_flat_axis, (float)reference, &feedback);
}

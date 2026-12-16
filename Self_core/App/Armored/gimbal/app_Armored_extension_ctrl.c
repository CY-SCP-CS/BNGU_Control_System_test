//
// Created by 33140 on 2026/11/29.
//

#include "App/Armored/gimbal/app_Armored_extension_ctrl.h"
#include "App/Armored/Armored_cfg.h"
#include "Bsp/bsp_can.h"
#include "Drv/Drv_dbus/drv_dbus.h"
#include "Lib/Lib_math/lib_math.h"
#include "Drv/Drv_servo/drv_servo_port.h"

#include <math.h>

app_extension_motor_t motor_left = {.feedback_id = EXTENSION_MOTOR_L_FEEDBACK_ID};
app_extension_motor_t motor_right = {.feedback_id = EXTENSION_MOTOR_R_FEEDBACK_ID};
#define M3508_COUNTS_PER_REV 8192

static const float max_speed_rpm = 1700;              // 电机转子转速上限，RPM
static const float max_acceleration_rpm_per_s = 2200; // 电机转子加减速上限，RPM/s
static bool s_gantry_dbus_target_initialized;
static float s_gantry_dbus_target_count;

static void gantry_frame_pid_init(void)
{
    lib_pid_init(&motor_left.speed_loop, 0.5, 0.001, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f,
                 DRV_MOTOR_M3508_CURRENT_MIN, DRV_MOTOR_M3508_CURRENT_MAX, 216.0f);
    lib_pid_init(&motor_left.position_loop, 0.5f, 0.01f, 0.1f, 0.0f, 0.0f, 0.0f, 0.0f,
                 -1638, 1638, 0.0f);

    lib_pid_init(&motor_right.speed_loop, 0.5, 0.001, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f,
                 DRV_MOTOR_M3508_CURRENT_MIN, DRV_MOTOR_M3508_CURRENT_MAX, 216.0f);
    lib_pid_init(&motor_right.position_loop, 0.5f, 0.01f, 0.1f, 0.0f, 0.0f, 0.0f, 0.0f,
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
static void gantry_frame_send_current_group(uint32_t command_id, uint32_t first_feedback_id)
{
    const uint32_t left_slot = EXTENSION_MOTOR_L_FEEDBACK_ID - first_feedback_id;
    const uint32_t right_slot = EXTENSION_MOTOR_R_FEEDBACK_ID - first_feedback_id;
    uint8_t frame[8] = {0};
    if (left_slot < DRV_MOTOR_DJI_FRAME_MAX) {
        drv_motor_set_dji(frame, (uint8_t)left_slot, motor_left.send_current);
    }
    if (right_slot < DRV_MOTOR_DJI_FRAME_MAX) {
        drv_motor_set_dji(frame, (uint8_t)right_slot, motor_right.send_current);
    }
    bsp_can_tx(&hcan2, command_id, frame);
}

/**
 * 根据左右位置差和滤波后的实际速度差做同步纠偏。
 * 只减慢沿指令方向领先的一侧，目标转速最低减到零。
 * 修正后的目标转速写入 tar_omega_speed，供速度环使用。
 */
static void gantry_frame_update_synchronized_speed(int32_t left_target_count,
                                                   int32_t right_target_count,
                                                   float left_actual_rad_s,
                                                   float right_actual_rad_s,
                                                   float dt)
{
    const float sync_kp_rad_s_per_count = 0.02f;//位置纠偏
    const float sync_velocity_gain = 1;//速度纠偏
    const float speed_diff_filter_time_s = 0.012f;
    const float nominal_speed_rad_s = lib_rpm_to_rad_s((float)max_speed_rpm);
    const float max_correction_rad_s = 0.20f * nominal_speed_rad_s;
    static float filtered_speed_diff_rad_s;

    // 与传入的实际转速一致，位置和目标转速也以伸出方向为正。
    const float left_count = -(float)motor_left.position_count;
    const float right_count = (float)motor_right.position_count;
    float left_speed_rad_s = -lib_pid_calc(
        &motor_left.position_loop,
        (float)left_target_count,
        (float)motor_left.position_count,
        dt);
    float right_speed_rad_s = lib_pid_calc(
        &motor_right.position_loop,
        (float)right_target_count,
        (float)motor_right.position_count,
        dt);

    const float skew_count = left_count - right_count;
    const float speed_diff_rad_s = left_actual_rad_s - right_actual_rad_s;
    const float filter_weight = dt / (speed_diff_filter_time_s + dt);
    filtered_speed_diff_rad_s += filter_weight * (speed_diff_rad_s - filtered_speed_diff_rad_s);
    // 起步时用实际速度差提前纠偏，位置差继续用于修正累计偏差。
    const float correction_rad_s = lib_clamp(skew_count * sync_kp_rad_s_per_count +
                                             filtered_speed_diff_rad_s * sync_velocity_gain,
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
    motor_left.tar_omega_speed = -left_speed_rad_s;
    motor_right.tar_omega_speed = right_speed_rad_s;
}

static void gantry_frame_apply_speed_loop(app_extension_motor_t *motor,
                                        float measured_speed_rad_s, float dt)
{
    const float current = lib_pid_calc(&motor->speed_loop, motor->tar_omega_speed,
                                       measured_speed_rad_s, dt);
    motor->send_current = (int16_t)lib_clamp(current, DRV_MOTOR_M3508_CURRENT_MIN,
                                           DRV_MOTOR_M3508_CURRENT_MAX);
}

static void gantry_frame_set3508_current_flat(int32_t left_target_count,
                                             int32_t right_target_count, float dt)
{
    // 同步纠偏和速度环使用同一份转速反馈。
    const float left_actual_rad_s = -lib_rpm_to_rad_s(motor_left.motor_data.speed);
    const float right_actual_rad_s = lib_rpm_to_rad_s(motor_right.motor_data.speed);
    gantry_frame_update_synchronized_speed(left_target_count, right_target_count,
                                          left_actual_rad_s, right_actual_rad_s, dt);

    gantry_frame_apply_speed_loop(&motor_left, -left_actual_rad_s, dt);
    gantry_frame_apply_speed_loop(&motor_right, right_actual_rad_s, dt);
}
static void gantry_frame_feedback(uint32_t std_id, uint8_t *data, uint8_t len)
{
    app_extension_motor_t *motor;
    switch (std_id) {
    case EXTENSION_MOTOR_L_FEEDBACK_ID:
        motor = &motor_left;
        break;
    case EXTENSION_MOTOR_R_FEEDBACK_ID:
        motor = &motor_right;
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
    gantry_frame_pid_init();
    bsp_can_rx_reg(&hcan2, EXTENSION_MOTOR_L_FEEDBACK_ID, gantry_frame_feedback);
    bsp_can_rx_reg(&hcan2, EXTENSION_MOTOR_R_FEEDBACK_ID, gantry_frame_feedback);
}

static void gantry_frame_update_reference(int32_t target_count, float move_max_speed_rpm,
                                          float dt, int32_t *reference_count)
{
    static int32_t start_count;
    static int32_t goal_count;
    static double elapsed;
    static double duration;

    // 上一段轨迹走完后，才受理新目标。
    if (elapsed >= duration && target_count != goal_count) {
        start_count = goal_count;
        goal_count = target_count;
        elapsed = 0.0;
        const double distance = fabs((double)goal_count - start_count);
        const double counts_per_rpm = M3508_COUNTS_PER_REV / 60.0;
        const double max_speed_counts_per_s = move_max_speed_rpm * counts_per_rpm;
        const double max_acceleration_counts_per_s2 = max_acceleration_rpm_per_s * counts_per_rpm;
        // 三次插值的峰值速度为 1.5d/T，峰值加速度为 6d/T²。
        duration = fmax(1.5 * distance / max_speed_counts_per_s,
                        sqrt(6.0 * distance / max_acceleration_counts_per_s2));
    }

    if (elapsed < duration) {
        elapsed = fmin(elapsed + fmax(dt, 0.0), duration);
    }
    *reference_count = goal_count;
    if (elapsed < duration) {
        const double u = elapsed / duration;
        const double progress = u * u * (3.0 - 2.0 * u);
        const double distance = (double)goal_count - start_count;
        *reference_count = (int32_t)lround(start_count + distance * progress);
    }
}
// 对遥控通道积分，得到伸出方向为正的公共位置目标。
static void gantry_frame_update_dbus_target(uint16_t channel_value,
                                           float move_max_speed_rpm, float dt,
                                           int32_t *target_count)
{
    const float dead_zone = 5.0f;
    // 相对上电零点的遥控行程，单位为累计编码器计数。
    const float min_count = 0.0f;
    const float max_count = 926100.0f;

    const float left_count = -(float)motor_left.position_count;
    const float right_count = (float)motor_right.position_count;
    if (!s_gantry_dbus_target_initialized) {
        s_gantry_dbus_target_count = lib_clamp(
            0.5f * (left_count + right_count), min_count, max_count);
        s_gantry_dbus_target_initialized = true;
    }
    const float centered = (float)channel_value - DRV_DBUS_CHANNEL_CENTER;
    const float magnitude = lib_clamp((fabsf(centered) - dead_zone) /
                                      (DRV_DBUS_CHANNEL_RANGE - dead_zone), 0.0f, 1.0f);
    const float stick = copysignf(magnitude, centered);
    const bool can_extend = left_count < max_count && right_count < max_count;
    const bool can_retract = left_count > min_count && right_count > min_count;
    if ((stick > 0.0f && can_extend) || (stick < 0.0f && can_retract)) {
        const float counts_per_s = stick * move_max_speed_rpm * (M3508_COUNTS_PER_REV / 60.0f);
        s_gantry_dbus_target_count = lib_clamp(
            s_gantry_dbus_target_count + counts_per_s * dt, min_count, max_count);
    }
    *target_count = (int32_t)lroundf(s_gantry_dbus_target_count);
}

/** 根据位置目标运行左右电机的位置环、同步纠偏和速度环。 */
static void gantry_frame_update_current_flat(int32_t position_target_count, float dt, float max_speed)
{
    const drv_dbus_data_t *dbus = drv_dbus_port_get_data();
    if (!motor_left.encoder_initialized || !motor_right.encoder_initialized || dbus == NULL) {
        motor_left.send_current = 0;
        motor_right.send_current = 0;
        return;
    }
    int32_t ref_count;
    if (dbus->rc.s1 == DRV_DBUS_SWITCH_UP) {
        gantry_frame_update_dbus_target(dbus->rc.ch[0], max_speed, dt, &ref_count);
    } else {
        gantry_frame_update_reference(position_target_count, max_speed, dt, &ref_count);
    }
    gantry_frame_set3508_current_flat(-ref_count, ref_count, dt);
}

void app_armored_extension_1khz(int32_t target_count)
{
    static uint8_t ticks;
    if (++ticks < 4U) {
        return;
    }
    ticks = 0U;

    gantry_frame_update_current_flat(target_count, 0.004f, max_speed_rpm);
    //gantry_frame_send_current_group(0x200U, 0x201U);
    //gantry_frame_send_current_group(M3508_SEND_ID, 0x205U);
    drv_servo_port_start();
}

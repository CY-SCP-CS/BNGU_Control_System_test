//
// Created by 33140 on 2026/11/29.
//

#include "App/Armored/gimbal/app_Armored_extension_ctrl.h"
#include "Config/armored/armored_cfg.h"
#include "Bsp/bsp_can.h"
#include "App/common/input/app_input.h"
#include "Lib/Lib_math/lib_math.h"
#include <math.h>

app_extension_motor_t motor_left = {.feedback_id = EXTENSION_MOTOR_L_FEEDBACK_ID};
app_extension_motor_t motor_right = {.feedback_id = EXTENSION_MOTOR_R_FEEDBACK_ID};
app_extension_motor_t motor_high_l = {.feedback_id = EXTENSION_MOTOR_HIGH_L_FEEDBACK_ID};
app_extension_motor_t motor_high_r = {.feedback_id = EXTENSION_MOTOR_HIGH_R_FEEDBACK_ID};
#define M3508_COUNTS_PER_REV 8192
#define GANTRY_FEEDBACK_TIMEOUT_MS 20U
static const float max_speed_rpm = 1000;              // 电机转子转速上限，RPM
static const float max_acceleration_rpm_per_s = 2200; // 电机转子加减速上限，RPM/s

typedef struct {
    app_extension_motor_t *left;
    app_extension_motor_t *right;
    app_remote_source_t source;
    float dbus_target_count;  // 保留每周期积分的小数部分
    float filtered_speed_diff_rad_s;  // 每组电机独立的同步纠偏滤波状态
} gantry_axis_t;

static gantry_axis_t s_flat_axis = {.left = &motor_left, .right = &motor_right};
static gantry_axis_t s_high_axis = {.left = &motor_high_l, .right = &motor_high_r};
static const int32_t flat_max_count = 926100;
static const int32_t high_max_count = 153850;  // 待标定，0 表示不产生升降位移目标
static volatile int32_t s_high_target_count;  // 外部设置，1 kHz 调度读取

/** 初始化单台伸缩架电机的位置环和速度环 PID，分别设置目标角速度和电流指令的限幅。 */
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
    lib_pid_init(&motor->speed_loop,3 , 0, 0.0f, 0, 0.0f, 0.0f, 0.0f,
                 DRV_MOTOR_M3508_CURRENT_MIN, DRV_MOTOR_M3508_CURRENT_MAX, 216.0f);
    lib_pid_init(&motor->position_loop, 1 , 0.0f, 0.011f, 0.0f, 0.0f, 0.0f, 0.0f,
                 -1638, 1638, 0.0f);
}

/**
 * 将本帧单圈编码器读数 new_angle（0～8191）与上一帧比较，修正跨零点的跳变后累加到 position_count。
 * 仅对伸缩架限制回缩零点，升降架保留双向累计计数。
 */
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

/** 将升降架左右电机的电流指令按反馈 ID 填入对应槽位，通过 CAN2 发送 0x1FF 帧。 */
static void gantry_frame_send_lift_current(void)
{
    uint8_t lift_frame[8] = {0};

    // M3508 的 0x207 固定使用 0x1FF 的第 3 槽（字节 4、5）。
    drv_motor_set_dji(lift_frame, EXTENSION_MOTOR_HIGH_L_FEEDBACK_ID - 0x205U, motor_high_l.send_current);
    drv_motor_set_dji(lift_frame, EXTENSION_MOTOR_HIGH_R_FEEDBACK_ID - 0x205U, motor_high_r.send_current);
    bsp_can_tx(&hcan2, M3508_SEND_ID, lift_frame);
}

/** 将伸缩架左右电机的电流指令按反馈 ID 填入对应槽位，通过 CAN2 发送 0x200 帧。 */
static void gantry_frame_send_flat_current(void)
{
    uint8_t extension_frame[8] = {0};

    // 伸缩架 0x200：右侧 0x201 占第 1 槽，左侧 0x202 占第 2 槽。
    drv_motor_set_dji(extension_frame, EXTENSION_MOTOR_L_FEEDBACK_ID - 0x201U, motor_left.send_current);
    drv_motor_set_dji(extension_frame, EXTENSION_MOTOR_R_FEEDBACK_ID - 0x201U, motor_right.send_current);
    bsp_can_tx(&hcan2, 0x200U, extension_frame);
}

/**
 * 运行左右位置环，根据两侧位置差和滤波后的速度差降低领先侧的目标转速。
 * 输入的实测角速度以伸出或上升为正（rad/s），dt 为控制周期（秒）。
 * 纠偏后按各自电机的旋转方向写入 tar_omega_speed，供速度环使用。
 */
static void gantry_frame_synchronized_speed(gantry_axis_t *axis,
                                                   float left_actual_rad_s,
                                                   float right_actual_rad_s,
                                                   float dt)
{
    const float sync_kp_rad_s_per_count = 0.02f;//位置纠偏
    const float sync_velocity_gain = 1;//速度纠偏
    const float speed_diff_filter_time_s = 0.012f;
    const float nominal_speed_rad_s = lib_rpm_to_rad_s((float)max_speed_rpm);
    const float max_correction_rad_s = 0.20f * nominal_speed_rad_s;
    app_extension_motor_t *left = axis->left;
    app_extension_motor_t *right = axis->right;

    // 伸出或上升为正，左侧电机的原始方向相反。
    const float left_count = -(float)left->position_count;
    const float right_count = (float)right->position_count;
    float left_speed_rad_s = -lib_pid_calc(&left->position_loop,(float)left->target_count,
                                    (float)left->position_count,dt);
    float right_speed_rad_s = lib_pid_calc(&right->position_loop,(float)right->target_count,
        (float)right->position_count,dt);

    const float skew_count = left_count - right_count;
    const float speed_diff_rad_s = left_actual_rad_s - right_actual_rad_s;
    const float filter_weight = dt / (speed_diff_filter_time_s + dt);
    axis->filtered_speed_diff_rad_s += filter_weight * (speed_diff_rad_s - axis->filtered_speed_diff_rad_s);
    // 起步时用实际速度差提前纠偏，位置差继续用于修正累计偏差。
    const float correction_rad_s = lib_clamp(skew_count * sync_kp_rad_s_per_count +
                                             axis->filtered_speed_diff_rad_s * sync_velocity_gain,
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
    left->tar_omega_speed = -left_speed_rad_s;
    right->tar_omega_speed = right_speed_rad_s;
}

/**
 * 根据单台电机的目标和实测角速度（rad/s）运行速度环 PID，dt 单位为秒。
 * 将限幅后的 M3508 电流指令写入 send_current，等待组帧发送。
 */
static void gantry_frame_current_cal(app_extension_motor_t *motor,
                                        float measured_speed_rad_s, float dt)
{
    const float current = lib_pid_calc(&motor->speed_loop, motor->tar_omega_speed,
                                       measured_speed_rad_s, dt);
    motor->send_current = (int16_t)lib_clamp(current, DRV_MOTOR_M3508_CURRENT_MIN,
                                           DRV_MOTOR_M3508_CURRENT_MAX);
}

/**
 * 计算一组左右电机本周期的电流指令。将反馈转速从 RPM 换算为 rad/s，
 * 先运行位置环和同步纠偏，再分别运行两侧速度环。dt 为该组电机的控制周期（秒）。
 */
static void gantry_frame_set3508_current(gantry_axis_t *axis, float dt)
{
    // 同步纠偏和速度环使用同一份转速反馈。
    const float left_actual_rad_s = -lib_rpm_to_rad_s(axis->left->motor_data.speed);
    const float right_actual_rad_s = lib_rpm_to_rad_s(axis->right->motor_data.speed);
    gantry_frame_synchronized_speed(axis, left_actual_rad_s, right_actual_rad_s, dt);

    gantry_frame_current_cal(axis->left, -left_actual_rad_s, dt);
    gantry_frame_current_cal(axis->right, right_actual_rad_s, dt);
}

/**
 * CAN2 接收回调。按标准帧 ID 选中电机，解码并保存反馈数据。
 * 每台电机的首帧角度作为位置基准，从第二帧开始累计编码器位移。
 */
static void gantry_frame_feedback(uint32_t std_id, uint8_t *data, uint8_t len)
{
    if (!data || len != 8U) return;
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

    if (motor->encoder_initialized) {
        gantry_frame_accumulate_encoder(motor, feedback.angle);
    }
    motor->motor_data = feedback;
    motor->feedback_ms = HAL_GetTick();
    motor->encoder_initialized = 1U;
}

static void gantry_motor_stop(app_extension_motor_t *motor)
{
    motor->target_count = motor->position_count;
    motor->tar_omega_speed = 0.0f;
    motor->send_current = 0;
    lib_pid_reset(&motor->position_loop);
    lib_pid_reset(&motor->speed_loop);
}

static void gantry_axis_stop(gantry_axis_t *axis)
{
    axis->source = APP_REMOTE_STOP;
    axis->filtered_speed_diff_rad_s = 0.0f;
    gantry_motor_stop(axis->left);
    gantry_motor_stop(axis->right);
}

/** 初始化伸缩架和升降架共四台电机的双环 PID，并在 CAN2 上注册各自的反馈 ID 和接收回调。 */
void app_armored_extension_init(void)
{
    motor_left.encoder_initialized = motor_right.encoder_initialized = 0U;
    motor_high_l.encoder_initialized = motor_high_r.encoder_initialized = 0U;
    gantry_axis_stop(&s_flat_axis);
    gantry_axis_stop(&s_high_axis);
    gantry_frame_pid_flat_init(&motor_left);
    gantry_frame_pid_flat_init(&motor_right);
    gantry_frame_pid_lift_init(&motor_high_l);
    gantry_frame_pid_lift_init(&motor_high_r);
    bsp_can_rx_reg(&hcan2, EXTENSION_MOTOR_L_FEEDBACK_ID, gantry_frame_feedback);
    bsp_can_rx_reg(&hcan2, EXTENSION_MOTOR_R_FEEDBACK_ID, gantry_frame_feedback);
    bsp_can_rx_reg(&hcan2, EXTENSION_MOTOR_HIGH_L_FEEDBACK_ID, gantry_frame_feedback);
    bsp_can_rx_reg(&hcan2, EXTENSION_MOTOR_HIGH_R_FEEDBACK_ID, gantry_frame_feedback);
}

/**
 * 为伸缩架生成平滑的位置轨迹。按转速上限（RPM）和加速度上限计算时长，
 * 每次推进 dt 秒，用三次插值将本周期的位置计数写入 reference_count。
 * 当前轨迹完成后，才从上一段终点向新的 target_count 规划下一段。
 */
static void gantry_frame_reference_cal(int32_t target_count, float move_max_speed_rpm,
                                       float dt, int32_t *reference_count)
{
    static int32_t start_count;
    static int32_t goal_count;
    static double elapsed;
    static double duration;

    // 离开自动模式后丢弃旧轨迹，重新从左右侧的实测平均位置起步。
    if (s_flat_axis.source != APP_REMOTE_AUTO) {
        goal_count = (motor_right.position_count - motor_left.position_count) / 2;
        elapsed = duration = 0.0;
    }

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

/**
 * 将已归一化的逻辑轴按转速上限（RPM）换算为速度，再按 dt（秒）积分为位置目标。
 * 首次初始化时取左右两侧同向位置的平均值，左侧计数减小、右侧计数增大表示伸出或上升。
 * 任一侧到达限位后停止向该方向累加，输出 target_count 限制在 0 到 max_value 个计数内。
 */
static void gantry_frame_dbus_ctrl(gantry_axis_t *axis, float stick,
                                   float move_max_speed_rpm, float dt,
                                   int32_t *target_count, int32_t max_value)
{
    const float min_count = 0.0f;
    const float max_count = max_value > 0 ? (float)max_value : 0.0f;

    const float left_count = -(float)axis->left->position_count;
    const float right_count = (float)axis->right->position_count;
    if (axis->source != APP_REMOTE_DBUS) {
        axis->dbus_target_count = 0.5f * (left_count + right_count);
    }
    const bool can_extend = left_count < max_count && right_count < max_count;
    const bool can_retract = left_count > min_count && right_count > min_count;
    if ((stick > 0.0f && can_extend) || (stick < 0.0f && can_retract)) {
        const float counts_per_s = stick * move_max_speed_rpm * (M3508_COUNTS_PER_REV / 60.0f);
        axis->dbus_target_count += counts_per_s * dt;
    }
    // 摇杆回中或运行中降低上限时也要限幅。
    axis->dbus_target_count = lib_clamp(axis->dbus_target_count, min_count, max_count);
    *target_count = (int32_t)lroundf(axis->dbus_target_count);
}

/** 每组独立检查两侧反馈和手动轴。仅明确选择自动模式时才使用位置目标。 */
static void gantry_frame_current(gantry_axis_t *axis, app_remote_axis_t input,
                                 int32_t target_count, int32_t max_count, float dt)
{
    const app_remote_t *remote = app_remote_get();
    const bool manual = remote->source == APP_REMOTE_DBUS && app_remote_axis_valid(remote, input);
    const uint32_t now = HAL_GetTick();
    if ((!manual && remote->source != APP_REMOTE_AUTO) ||
        !axis->left->encoder_initialized || !axis->right->encoder_initialized ||
        now - axis->left->feedback_ms >= GANTRY_FEEDBACK_TIMEOUT_MS ||
        now - axis->right->feedback_ms >= GANTRY_FEEDBACK_TIMEOUT_MS) {
        gantry_axis_stop(axis);
        return;
    }
    /* 来源切换时清掉旧目标的误差和同步滤波，避免新目标起步时出现电流突变。 */
    if (axis->source != remote->source) gantry_axis_stop(axis);
    int32_t ref_count = target_count;
    if (manual) {
        gantry_frame_dbus_ctrl(axis, remote->axis[input], max_speed_rpm, dt, &ref_count, max_count);
    } else {
        if (ref_count < 0) ref_count = 0;
        if (ref_count > max_count) ref_count = max_count;
        if (input == APP_REMOTE_EXTENSION) {
            gantry_frame_reference_cal(ref_count, max_speed_rpm, dt, &ref_count);
        }
    }
    axis->source = remote->source;
    axis->left->target_count = -ref_count;
    axis->right->target_count = ref_count;
    gantry_frame_set3508_current(axis, dt);
}

/** 预置升降架自动目标，进入自动模式时由 gantry_frame_current 统一限幅。 */
void app_armored_lift_set_target_count(int32_t target_count)
{
    s_high_target_count = target_count;
}

/** 旧接口名含 lift，但实际设置伸缩架的 a_count，保留原行为。 */
void app_armored_lift_set_target(int32_t target_count)
{
    extern int32_t a_count;
    if (target_count < 0) target_count = 0;
    if (target_count > flat_max_count) target_count = flat_max_count;
    a_count = target_count;
}

/**
 * 1 kHz 调度入口。每 4 ms 分时计算并发送两组电机的电流。
 * target_count 是伸缩架的位置目标（编码器计数），升降架单独读取 s_high_target_count。
 */
void app_armored_extension_1khz(int32_t target_count)
{
    // 4 ms 周期内，升降架和伸缩架分别在第 1、3 ms 发送。
    static uint8_t ticks;
    ++ticks;
    if (ticks == 1U) {
        gantry_frame_current(&s_high_axis, APP_REMOTE_LIFT, s_high_target_count, high_max_count, 0.004f);
        gantry_frame_send_lift_current();
    } else if (ticks == 3U) {
        gantry_frame_current(&s_flat_axis, APP_REMOTE_EXTENSION, target_count, flat_max_count, 0.004f);
        gantry_frame_send_flat_current();
    } else if (ticks >= 4U) {
        ticks = 0U;
    }
}

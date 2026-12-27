#include "App/Armored/gimbal/app_Armored_gimbal.h"

#include "drv_imu.h"
#include "Bsp/bsp_can.h"
#include "Bsp/bsp_uart.h"
#include "App/common/input/app_input.h"
#include "Drv/Drv_motor/drv_motor.h"
#include "Lib/Lib_math/lib_math.h"
#include "Lib/Lib_pid/lib_pid.h"
#include "Config/armored/armored_cfg.h"
#include <math.h>
#include <string.h>

#define HERO_YAW_QUERY_CAN_ID       0x141U
#define HERO_ANGLE_FEEDBACK_CAN_ID  0x163U
#define HERO_ANGLE_DELTA_CAN_ID     0x165U
#define GIMBAL_CTRL_PERIOD_TICKS    4U
#define GIMBAL_CTRL_DT              (GIMBAL_CTRL_PERIOD_TICKS * 0.001f)
#define PITCH_SOFT_ZONE_COUNT       100.0f
#define PITCH_CURRENT_CAN_ID        0x2FEU
#define PITCH_VOFA_CHANNEL_COUNT    16U
#define PITCH_VOFA_FRAME_SIZE       (PITCH_VOFA_CHANNEL_COUNT * sizeof(float) + 4U)
#define PITCH_CURRENT_SLOT          (HERO_PITCH_FEEDBACK_ID - 0x209U)
#define YAW_MIN_COUNT               25400
#define YAW_ZERO_COUNT              33540
#define YAW_MAX_COUNT               40000
#define GIMBAL_FEEDBACK_TIMEOUT_MS  20U
#define YAW_HOME_TIMEOUT_MS         15000U
#define YAW_HOME_TOLERANCE_DEG      1.0f
 #define YAW_HOME_SETTLED_FRAMES     2U
#define YAW_HOME_CURRENT_LIMIT      204

typedef struct {
    lib_pid_t position_loop;
    lib_pid_t speed_loop;
    app_remote_source_t source;
} armored_gimbal_axis_pid_t;

typedef struct {
    uint32_t query_submitted;
    uint32_t query_failed;
    uint32_t frames_received;
    uint32_t feedback_decoded;
    uint32_t home_first_feedback_ms;  /* 从回零开始计时，0 表示未收到反馈。 */
    uint32_t home_elapsed_ms;
    bool home_settled;
    uint8_t last_frame_length;
    uint8_t last_frame_command;
} armored_gimbal_yaw_feedback_debug_t;

armored_gimbal_axis_pid_t s_yaw_pid;
armored_gimbal_axis_pid_t s_pitch_pid;
drv_motor_data_t s_yaw_feedback;
armored_gimbal_yaw_feedback_debug_t s_yaw_feedback_debug;
drv_motor_data_t s_pitch_feedback;
/* Keil Watch：Pitch 实测角和目标角，单位 rad。 */
static float actual_rad = 0;
static float pitch_target_rad = 0;
static float target_Y = 0;  /* 单位 0.01° */
static float yaw_target_rad = 0;

static float s_pitch_current_output;
static float s_pitch_vofa_data[PITCH_VOFA_CHANNEL_COUNT];
static uint8_t s_pitch_vofa_frame[PITCH_VOFA_FRAME_SIZE];
static drv_imu_t *app_gimbal_imu;
static uint32_t s_gimbal_last_imu_tick;
static const float yaw_cdeg_per_count = 36000.0f / 65536.0f;

static volatile float pc_yaw_rad, pc_pitch_rad, pc_dpitch;
static volatile bool target_received;
static volatile bool pc_enabled;
static volatile bool yaw_received, pitch_received;
static volatile uint32_t yaw_feedback_ms, pitch_feedback_ms;

static bool gimbal_feedback_ready(void)
{
    const uint32_t now = HAL_GetTick();
    return yaw_received && pitch_received &&
           now - yaw_feedback_ms < GIMBAL_FEEDBACK_TIMEOUT_MS &&
           now - pitch_feedback_ms < GIMBAL_FEEDBACK_TIMEOUT_MS;
}

static float yaw_angle_rad(uint16_t count)
{
    return lib_enc_conv((float)count - YAW_ZERO_COUNT, LIB_ENC16_TO_RAD);
}

static float pitch_angle_rad(uint16_t count)
{
    return lib_enc_conv((float)count - HERO_PITCH_CENTER_COUNT, LIB_ENC13_TO_RAD);
}
//小端接收y,p
static float read_delta_rad(const uint8_t *bytes)
{
    const int16_t mrad = (int16_t)((uint16_t)bytes[0] | ((uint16_t)bytes[1] << 8));
    return (float)mrad / 1000.0f;
}

/* CAN1 RX 0x165。每帧只在接收时加一次增量，基准和正方向与 0x163 相同。 */
static void gimbal_pc_delta_rx(uint32_t id, uint8_t *data, uint8_t len)
{
    if (id != HERO_ANGLE_DELTA_CAN_ID || !data || len < 4U || !pc_enabled || !gimbal_feedback_ready()) {
        return;
    }
    const float dyaw = read_delta_rad(data);
    const float dpitch = read_delta_rad(data + 2);
    pc_yaw_rad = lib_clamp(yaw_angle_rad(s_yaw_feedback.angle) + dyaw,
                               yaw_angle_rad(YAW_MIN_COUNT), yaw_angle_rad(YAW_MAX_COUNT));
    pc_pitch_rad = lib_clamp(pitch_angle_rad(s_pitch_feedback.angle) + dpitch,
                           pitch_angle_rad(HERO_PITCH_TOP_COUNT), pitch_angle_rad(HERO_PITCH_BOTTOM_COUNT));
    pc_dpitch = dpitch;
    target_received = true;
}

static void armored_gimbal_feedback(uint32_t std_id, uint8_t *data, uint8_t len)
{
    if (!data) return;
    switch (std_id) {
    case HERO_YAW_FEEDBACK_ID:
        s_yaw_feedback_debug.frames_received++;
        s_yaw_feedback_debug.last_frame_length = len;
        s_yaw_feedback_debug.last_frame_command = len > 0U ? data[0] : 0U;
        if (len == 8U && data[0] == 0x9CU) {
            drv_motor_solve_lk(data, &s_yaw_feedback);
            s_yaw_feedback_debug.feedback_decoded++;
            yaw_feedback_ms = HAL_GetTick();
            yaw_received = true;
        }
        break;
    case HERO_PITCH_FEEDBACK_ID:
        if (len == 8U) {
            drv_motor_solve_dji(data, &s_pitch_feedback);
            pitch_feedback_ms = HAL_GetTick();
            pitch_received = true;
        }
        break;
    default:
        break;
    }
}
static void armored_gimbal_axis_pid_init(void)
{
    // yaw
    lib_pid_init(&s_yaw_pid.position_loop, 1, 0, 0,
                 0.0f, 0.0f, 0.0f, 0.0f, -1100.0f, 1100.0f, 110);
    lib_pid_init(&s_yaw_pid.speed_loop, 1, 0, 0.0f,
                 0.0f, 0.0f, 0.0f, 0.0f,
                 -2048, 2048, 216.0f);
    lib_pid_init(&s_pitch_pid.position_loop,
                 17000, 0, 200,
                 -3000, 0.0f, 5000.0f, 5000.0f,
                 DRV_MOTOR_GM6020_CURRENT_MIN, DRV_MOTOR_GM6020_CURRENT_MAX,
                 1600.0f);
}
//pitch
static void app_gimbal_pitch_vofa_collect(float actual_count, float actual_rad_s, float current)
{
    const lib_pid_t *pid = &s_pitch_pid.position_loop;
    const float error_rad = pid->err;
    const float gravity_ff = lib_clamp(pid->kff_g * cosf(actual_rad),-pid->max_ff_g, pid->max_ff_g);

    s_pitch_vofa_data[0] = (float)HAL_GetTick();
    s_pitch_vofa_data[3] = actual_count;
    s_pitch_vofa_data[4] = actual_rad_s;
    s_pitch_vofa_data[5] = pid->speed_lpf.out;
    s_pitch_vofa_data[6] = error_rad;
    s_pitch_vofa_data[7] = pid->kp * error_rad;
    s_pitch_vofa_data[8] = -pid->kd * pid->speed_lpf.out;
    s_pitch_vofa_data[9] = pid->ki * pid->integral;
    s_pitch_vofa_data[10] = gravity_ff;
    s_pitch_vofa_data[12] = current;
    s_pitch_vofa_data[14] = (float)s_pitch_feedback.current;
}

static void app_gimbal_pitch_vofa_send(void)
{
    static const uint8_t tail[4] = {0x00U, 0x00U, 0x80U, 0x7fU};
    memcpy(s_pitch_vofa_frame, s_pitch_vofa_data, sizeof(s_pitch_vofa_data));
    memcpy(s_pitch_vofa_frame + sizeof(s_pitch_vofa_data), tail, sizeof(tail));
    (void)bsp_uart_tx(&huart6, s_pitch_vofa_frame, (uint16_t)sizeof(s_pitch_vofa_frame));
}

/* 输入目标角度（rad），返回经过软限位处理的电流指令。 */
static float app_pitch_calc_current(float target_angle_rad)
{
    const float actual_count = (float)s_pitch_feedback.angle;
    const float actual_rad_s = lib_rpm_to_rad_s((float)s_pitch_feedback.speed);
    actual_rad = pitch_angle_rad(s_pitch_feedback.angle);
    float current = lib_pid_pos_calc(&s_pitch_pid.position_loop, target_angle_rad, actual_rad,
                                     cosf(actual_rad), 0, actual_rad_s, GIMBAL_CTRL_DT);
    app_gimbal_pitch_vofa_collect(actual_count, actual_rad_s, current);
    /* 靠近限位时线性削减朝外电流，保留朝内恢复能力。 */
    if (current > 0.0f && actual_count > HERO_PITCH_BOTTOM_COUNT - PITCH_SOFT_ZONE_COUNT) {
        current *= lib_clamp((HERO_PITCH_BOTTOM_COUNT - actual_count) / PITCH_SOFT_ZONE_COUNT, 0.0f, 1.0f);
        s_pitch_pid.position_loop.integral = 0.0f;
    } else if (current < 0.0f && actual_count < HERO_PITCH_TOP_COUNT + PITCH_SOFT_ZONE_COUNT) {
        current *= lib_clamp((actual_count - HERO_PITCH_TOP_COUNT) / PITCH_SOFT_ZONE_COUNT, 0.0f, 1.0f);
        s_pitch_pid.position_loop.integral = 0.0f;
    }
    s_pitch_pid.position_loop.out = current;
    return current;
}

static void app_gimbal_pitch_send(int16_t current)
{
    uint8_t frame[8] = {0};
    drv_motor_set_dji(frame, PITCH_CURRENT_SLOT, current);
    bsp_can_tx(&hcan2, PITCH_CURRENT_CAN_ID, frame);
}

static void app_gimbal_pitch_ctrl(float target_angle_rad)
{
    s_pitch_vofa_data[2] = HERO_PITCH_CENTER_COUNT + lib_enc_conv(target_angle_rad, LIB_RAD_TO_ENC13);
    s_pitch_current_output = app_pitch_calc_current(target_angle_rad);
    const float current = lib_clamp(s_pitch_current_output,
        DRV_MOTOR_GM6020_CURRENT_MIN, DRV_MOTOR_GM6020_CURRENT_MAX);
    s_pitch_vofa_data[13] = (float)(int16_t)current;
    app_gimbal_pitch_send((int16_t)current);
}

static void app_gimbal_yaw_send(int16_t current)
{
    uint8_t frame[8];
    drv_motor_set_lk(frame, current);
    bsp_can_tx(&hcan2, HERO_YAW_QUERY_CAN_ID, frame);
}

static void app_gimbal_yaw_ctrl(float target_angle_rad)
{
    /* 保留原 Yaw 位置环使用的绝对编码器角度和 0.01° 单位。 */
    target_Y = (YAW_ZERO_COUNT + lib_enc_conv(target_angle_rad, LIB_RAD_TO_ENC16)) * yaw_cdeg_per_count;
    const float actual_cdeg = (float)s_yaw_feedback.angle * yaw_cdeg_per_count;

    const float target_speed = lib_pid_calc(&s_yaw_pid.position_loop,
        target_Y, actual_cdeg, GIMBAL_CTRL_DT);
    const float output = lib_pid_calc(&s_yaw_pid.speed_loop,
        target_speed, (float)s_yaw_feedback.speed, GIMBAL_CTRL_DT);

    app_gimbal_yaw_send((int16_t)output);
}

void app_armored_gimbal_yaw_home(void)
{
    armored_gimbal_axis_pid_init();
    s_yaw_feedback_debug.home_first_feedback_ms = 0U;
    s_yaw_feedback_debug.home_elapsed_ms = 0U;
    s_yaw_feedback_debug.home_settled = false;
    bsp_can_rx_reg(&hcan2, HERO_YAW_FEEDBACK_ID, armored_gimbal_feedback);

    uint8_t frame[8];
    const float cdeg_per_count = 36000.0f / 65535.0f;
    const float target_cdeg = YAW_ZERO_COUNT * cdeg_per_count;
    /* 冷启动先等电机就绪，收到首帧后再使用运行中的反馈超时。 */
    const uint32_t first_feedback_timeout_ms = 2000U;
    const uint32_t start = HAL_GetTick();
    uint32_t last_feedback = start;
    uint32_t feedback_timeout_ms = first_feedback_timeout_ms;
    uint32_t sequence = s_yaw_feedback_debug.feedback_decoded;
    uint8_t settled_frames = 0U;

    while (HAL_GetTick() - start < YAW_HOME_TIMEOUT_MS &&
           HAL_GetTick() - last_feedback < feedback_timeout_ms) {
        const uint32_t cycle_start = HAL_GetTick();
        /* 与正常 Yaw 同步：周期中点查询，周期末读取中断反馈并发送电流。 */
        while (HAL_GetTick() - cycle_start < GIMBAL_CTRL_PERIOD_TICKS / 2U) {}
        drv_motor_get_lk(frame);
        bsp_can_tx(&hcan2, HERO_YAW_QUERY_CAN_ID, frame);
        while (HAL_GetTick() - cycle_start < GIMBAL_CTRL_PERIOD_TICKS) {}

        /* 序号与电机数据取自同一帧，跨周期到达的反馈也只处理一次。 */
        const uint32_t irq_state = __get_PRIMASK();
        __disable_irq();
        const uint32_t received = s_yaw_feedback_debug.feedback_decoded;
        const drv_motor_data_t feedback = s_yaw_feedback;
        __set_PRIMASK(irq_state);
        if (sequence == received) {
            settled_frames = 0U;
            drv_motor_set_lk(frame, 0);
            bsp_can_tx(&hcan2, HERO_YAW_QUERY_CAN_ID, frame);
            continue;
        }
        sequence = received;
        last_feedback = HAL_GetTick();
        if (s_yaw_feedback_debug.home_first_feedback_ms == 0U)
            s_yaw_feedback_debug.home_first_feedback_ms = last_feedback - start;
        feedback_timeout_ms = GIMBAL_FEEDBACK_TIMEOUT_MS;
        const float actual_cdeg = (float)feedback.angle * cdeg_per_count;
        if (fabsf(target_cdeg - actual_cdeg) <= YAW_HOME_TOLERANCE_DEG * 100.0f &&feedback.speed == 0) {
            if (++settled_frames >= YAW_HOME_SETTLED_FRAMES) {
                s_yaw_feedback_debug.home_settled = true;
                break;
            }
            drv_motor_set_lk(frame, 0);
            bsp_can_tx(&hcan2, HERO_YAW_QUERY_CAN_ID, frame);
            continue;
        }
        settled_frames = 0U;
        const float target_speed = lib_pid_calc(&s_yaw_pid.position_loop,
            target_cdeg, actual_cdeg, GIMBAL_CTRL_DT);
        const float output = lib_pid_calc(&s_yaw_pid.speed_loop,
            target_speed, (float)feedback.speed, GIMBAL_CTRL_DT);

        const float current = lib_clamp(output, -YAW_HOME_CURRENT_LIMIT, YAW_HOME_CURRENT_LIMIT);
        const bool outward = (feedback.angle <= YAW_MIN_COUNT && current < 0) ||
                             (feedback.angle >= YAW_MAX_COUNT && current > 0);
        drv_motor_set_lk(frame, outward ? 0 : (int16_t)current);
        bsp_can_tx(&hcan2, HERO_YAW_QUERY_CAN_ID, frame);
    }
    drv_motor_set_lk(frame, 0);
    bsp_can_tx(&hcan2, HERO_YAW_QUERY_CAN_ID, frame);
    s_yaw_feedback_debug.home_elapsed_ms = HAL_GetTick() - start;
}

static void armored_gimbal_update_imu(void)
{
    const bool has_sample = drv_imu_port_snapshot_update(app_gimbal_imu) != 0U;
    (void)drv_imu_port_async_start();
    if (has_sample) {
        const uint32_t now = HAL_GetTick();
        const float dt_s = (float)(now - s_gimbal_last_imu_tick) * 0.001f;
        s_gimbal_last_imu_tick = now;
        if (dt_s > 0.0f && dt_s <= 0.1f) {
            drv_imu_data_convert(app_gimbal_imu);
            drv_imu_update(app_gimbal_imu, dt_s);
            drv_imu_quat_to_euler(app_gimbal_imu);
        }
    }
}

/* CAN1 小端 float32：0..3 Yaw、4..7 Pitch，均为相对各自机械零点的弧度。 */
static void app_gimbal_angle_feedback_send(void)
{
    const float yaw_rad = yaw_angle_rad(s_yaw_feedback.angle);
    const float pitch_rad = pitch_angle_rad(s_pitch_feedback.angle);
    uint8_t frame[8];
    memcpy(frame, &yaw_rad, sizeof(yaw_rad));
    memcpy(frame + 4, &pitch_rad, sizeof(pitch_rad));
    (void)bsp_can_tx(&hcan1, HERO_ANGLE_FEEDBACK_CAN_ID, frame);
}

void app_armored_gimbal_init(drv_imu_t *imu_data)
{
    app_gimbal_imu = imu_data;
    s_gimbal_last_imu_tick = HAL_GetTick();
    armored_gimbal_axis_pid_init();
    yaw_received = pitch_received = false;
    s_yaw_pid.source = s_pitch_pid.source = APP_REMOTE_STOP;
    pc_enabled = false;
    target_received = false;
    s_pitch_current_output = 0.0f;
    memset(s_pitch_vofa_data, 0, sizeof(s_pitch_vofa_data));
    bsp_can_rx_reg(&hcan2, HERO_YAW_FEEDBACK_ID , armored_gimbal_feedback);
    bsp_can_rx_reg(&hcan2, HERO_PITCH_FEEDBACK_ID, armored_gimbal_feedback);
    bsp_can_rx_reg(&hcan1, HERO_ANGLE_DELTA_CAN_ID, gimbal_pc_delta_rx);
    app_gimbal_pitch_send(0);
}
static void armored_gimbal_yaw_poll_feedback(void)
{
    uint8_t frame[8];
    drv_motor_get_lk(frame);
    if (bsp_can_tx(&hcan2, HERO_YAW_QUERY_CAN_ID, frame) == 0U) {
        s_yaw_feedback_debug.query_submitted++;
    } else {
        s_yaw_feedback_debug.query_failed++;
    }
}

/* 来源切换、失效及恢复时从实测角度起步。同一来源内有效回中继续保持原目标。 */
static bool gimbal_axis_select(armored_gimbal_axis_pid_t *axis, app_remote_source_t source,
                               float measured_rad, float *target_rad)
{
    if (axis->source != source) {
        axis->source = source;
        *target_rad = measured_rad;
        lib_pid_reset(&axis->position_loop);
        lib_pid_reset(&axis->speed_loop);
    }
    return source != APP_REMOTE_STOP;
}

static void gimbal_dbus_target(const app_remote_t *remote)
{
    const float yaw = remote->axis[APP_REMOTE_YAW];
    const float pitch = remote->axis[APP_REMOTE_PITCH];
    yaw_target_rad = lib_clamp(yaw_target_rad - yaw * (175.0f * LIB_PI / 180.0f) * GIMBAL_CTRL_DT,
                               yaw_angle_rad(YAW_MIN_COUNT), yaw_angle_rad(YAW_MAX_COUNT));

    /* Pitch 接近上下限时按剩余行程减速。 */
    const float count = HERO_PITCH_CENTER_COUNT + lib_enc_conv(pitch_target_rad, LIB_RAD_TO_ENC13);
    const float remaining = pitch < 0.0f ? HERO_PITCH_BOTTOM_COUNT - count : count - HERO_PITCH_TOP_COUNT;
    const float rate = fminf(3500.0f, sqrtf(20000.0f * fmaxf(remaining, 0.0f)));
    const float dpitch = lib_enc_conv(-pitch * rate * GIMBAL_CTRL_DT, LIB_ENC13_TO_RAD);
    pitch_target_rad = lib_clamp(pitch_target_rad + dpitch, pitch_angle_rad(HERO_PITCH_TOP_COUNT),
                           pitch_angle_rad(HERO_PITCH_BOTTOM_COUNT));
    s_pitch_vofa_data[1] = dpitch;
}

/* 0x165 每帧只更新一次目标，帧间保持。 */
static void gimbal_pc_target(void)
{
    if (!target_received) return;
    yaw_target_rad = pc_yaw_rad;
    pitch_target_rad = pc_pitch_rad;
    s_pitch_vofa_data[1] = pc_dpitch;
    target_received = false;
}

void app_armored_gimbal_ctrl_1khz(void)
{
    static uint8_t ticks;
    armored_gimbal_update_imu();
    // 周期中点查询，周期末发送电流，给 CAN 接收中断留出处理时间。
    ++ticks;
    if (ticks == GIMBAL_CTRL_PERIOD_TICKS / 2U) {
        armored_gimbal_yaw_poll_feedback();
    }
    if (ticks < GIMBAL_CTRL_PERIOD_TICKS) {
        return;
    }
    ticks = 0U;
    const app_remote_t *remote = app_remote_get();
    const bool ready = gimbal_feedback_ready();
    if (ready) app_gimbal_angle_feedback_send();
    const bool manual = ready && remote->source == APP_REMOTE_DBUS;
    pc_enabled = ready && remote->source == APP_REMOTE_AUTO;
    const bool yaw_manual = manual && app_remote_axis_valid(remote, APP_REMOTE_YAW);
    const bool pitch_manual = manual && app_remote_axis_valid(remote, APP_REMOTE_PITCH);
    const bool yaw_enabled = gimbal_axis_select(&s_yaw_pid,
        (pc_enabled || yaw_manual) ? remote->source : APP_REMOTE_STOP,
        yaw_angle_rad(s_yaw_feedback.angle), &yaw_target_rad);
    const bool pitch_enabled = gimbal_axis_select(&s_pitch_pid,
        (pc_enabled || pitch_manual) ? remote->source : APP_REMOTE_STOP,
        pitch_angle_rad(s_pitch_feedback.angle), &pitch_target_rad);
    if (pc_enabled) {
        gimbal_pc_target();
    } else {
        target_received = false;
        if (manual) gimbal_dbus_target(remote);
    }
    if (yaw_enabled) {
        app_gimbal_yaw_ctrl(yaw_target_rad);
    } else {
        app_gimbal_yaw_send(0);
    }
    if (pitch_enabled) {
        app_gimbal_pitch_ctrl(pitch_target_rad);
    } else {
        s_pitch_current_output = 0.0f;
        s_pitch_vofa_data[13] = 0.0f;
        app_gimbal_pitch_send(0);
    }
    if (!yaw_enabled && !pitch_enabled) return;
    //vofa
    static uint8_t pitch_vofa_divider;
    if (++pitch_vofa_divider >= 2U) {
        pitch_vofa_divider = 0U;
        app_gimbal_pitch_vofa_send();
    }
}


#include "App/Armored/gimbal/app_Armored_gimbal.h"

#include "Bsp/bsp_can.h"
#include "Drv/Drv_dbus/drv_dbus.h"
#include "Drv/Drv_motor/drv_motor.h"
#include "Drv/Drv_vofa/drv_vofa.h"
#include "Lib/Lib_math/lib_math.h"
#include "Lib/Lib_pid/lib_pid.h"

#include <math.h>

#define HERO_YAW_QUERY_CAN_ID       0x141U
#define YAW_FORCE_ZERO_CURRENT      0U  // 1：跳过上电回中，所有 Yaw 电流指令置零，保留反馈
#define GIMBAL_CTRL_PERIOD_TICKS    4U
#define GIMBAL_CTRL_DT              (GIMBAL_CTRL_PERIOD_TICKS * 0.001f)
#define PITCH_DEG_PER_COUNT         (360.0f / 8192.0f)
#define PITCH_SOFT_ZONE_COUNT       100.0f
#define PITCH_MAX_RATE_CPS          3500.0f
#define PITCH_DECEL_CPS2            10000.0f
/* GM6020 电流模式下，1～4 号和 5～7 号电机分别从各组的第 0 槽开始。 */
#if HERO_PITCH_FEEDBACK_ID >= 0x205U && HERO_PITCH_FEEDBACK_ID <= 0x208U
#define PITCH_CURRENT_CAN_ID        0x1FEU
#define PITCH_CURRENT_SLOT          (HERO_PITCH_FEEDBACK_ID - 0x205U)
#elif HERO_PITCH_FEEDBACK_ID >= 0x209U && HERO_PITCH_FEEDBACK_ID <= 0x20BU
#define PITCH_CURRENT_CAN_ID        0x2FEU
#define PITCH_CURRENT_SLOT          (HERO_PITCH_FEEDBACK_ID - 0x209U)
#else
#error "Invalid GM6020 Pitch feedback ID"
#endif

#define PITCH_SOFT_MIN_COUNT        ((float)HERO_PITCH_TOP_COUNT)
#define PITCH_SOFT_MAX_COUNT        ((float)HERO_PITCH_BOTTOM_COUNT)
#define YAW_ZERO_COUNT              63106
#define YAW_LIMIT_CDEG              4500.0f  // 相对机械中心 ±45°
/* 仅用于世界系。默认编码器递增与车体正偏航同向，LK 速度与编码器同向，需实机核对。 */
#define YAW_ENCODER_SIGN            1.0f
#define YAW_SPEED_DPS_PER_LSB       1.0f
#define YAW_HOME_PERIOD_MS          4U
#define YAW_HOME_FEEDBACK_TIMEOUT_MS 20U
#define YAW_HOME_TIMEOUT_MS         15000U
#define YAW_HOME_TOLERANCE_DEG      1.0f
#define YAW_HOME_SETTLED_FRAMES     3U
#define YAW_HOME_CURRENT_LIMIT      204

/* DBUS 测试映射，保留原满杆每 4 ms 转 0.7° 和每秒 3500 个 Pitch 计数。 */
#define DBUS_YAW_RATE_DPS           175.0f
#define DBUS_PITCH_RATE_DPS         (PITCH_MAX_RATE_CPS * PITCH_DEG_PER_COUNT)
#define DBUS_STICK_DEADBAND         5.0f

typedef struct {
    lib_pid_t position_loop;
    lib_pid_t speed_loop;
} armored_gimbal_axis_pid_t;

typedef struct {
    uint32_t query_submitted;
    uint32_t query_failed;
    uint32_t current_submitted;
    uint32_t current_failed;
    uint32_t frames_received;
    uint32_t feedback_decoded;
    uint8_t last_frame_length;
    uint8_t last_frame_command;
} armored_gimbal_yaw_feedback_debug_t;

armored_gimbal_axis_pid_t s_yaw_pid;
lib_pid_t s_pitch_pid;
/* Watch: 0 disables breakaway assist, 500 maximum shared with I. Units are GM6020 current counts. */
volatile float pitch_friction_limit = 300.0f;
static uint32_t s_pitch_assist_frame;
static float s_pitch_assist;
armored_pitch_debug_t armored_pitch_debug;
#if GIMBAL_PITCH_VOFA_ENABLE
static uint8_t s_pitch_vofa_divider;
#endif
drv_motor_data_t s_yaw_feedback;
volatile armored_gimbal_yaw_feedback_debug_t s_yaw_feedback_debug;
drv_motor_data_t s_pitch_feedback;
/* Keil Watch：反馈帧计数和相对实测中心的偏差。 */
static volatile uint32_t s_pitch_feedback_frames;
static volatile int32_t s_pitch_offset_count;
static volatile bool s_yaw_feedback_ready;
static volatile bool s_pitch_feedback_ready;

typedef struct {
    drv_motor_data_t yaw;
    drv_motor_data_t pitch;
    bool yaw_ready;
    bool pitch_ready;
    uint32_t pitch_frame;
} gimbal_feedback_t;

typedef enum {
    YAW_FRAME_RELATIVE,
    YAW_FRAME_WORLD
} yaw_frame_t;

/* 相对模式保存编码器绝对读数换算的百分度，世界模式保存对地航向百分度。 */
static struct {
    yaw_frame_t frame;
    float target_cdeg;
    bool initialized;
} s_yaw_target;

static struct {
    float target_count;
    bool initialized;
} s_pitch_target;

static float s_pitch_current_output;
static drv_imu_t *app_gimbal_imu;
static bool s_imu_ready;
static uint32_t s_gimbal_last_imu_tick;
static uint32_t s_attitude_update_tick;  // 仅在完成欧拉角解算后更新
static uint8_t s_gimbal_ticks;
static const float yaw_cdeg_per_count = 36000.0f / 65536.0f;

/* 按编码器单圈回绕计算相对中心的有符号最短偏移。 */
static float yaw_relative_cdeg(uint16_t angle)
{
    int32_t delta = (int32_t)angle - YAW_ZERO_COUNT;
    if (delta >= 32768) {delta -= 65536;}
    if (delta < -32768) {delta += 65536;}
    return (float)delta * yaw_cdeg_per_count;
}

/* 限位处禁止继续向外施力，保留向中心恢复的电流。 */
static int16_t yaw_limit_current(float relative_cdeg, float current)
{
    if ((relative_cdeg <= -YAW_LIMIT_CDEG && current < 0.0f) ||
        (relative_cdeg >=  YAW_LIMIT_CDEG && current > 0.0f)) {
        return 0;
    }
    return (int16_t)current;
}

/* GM6020 主动回报。TIM7 单次计时，避免在 CAN 接收中断中忙等。 */
#define PITCH_RX_TO_TX_US 100U
static volatile bool s_pitch_pending;
static volatile int16_t s_pitch_pending_current;
static volatile uint32_t s_pitch_pending_tick;
static volatile uint32_t s_pitch_tx_failures;

static void pitch_tx_timer_init(void)
{
    __HAL_RCC_TIM7_CLK_ENABLE();
    /* APB1 分频为 4，定时器时钟为 PCLK1 的两倍。 */
    TIM7->CR1 = TIM_CR1_OPM | TIM_CR1_URS;
    TIM7->DIER = 0U;
    TIM7->PSC = (2U * HAL_RCC_GetPCLK1Freq() / 1000000U) - 1U;
    TIM7->ARR = PITCH_RX_TO_TX_US - 1U;
    TIM7->EGR = TIM_EGR_UG;
    TIM7->SR = 0U;
    s_pitch_pending = false;
    HAL_NVIC_ClearPendingIRQ(TIM7_IRQn);
    HAL_NVIC_SetPriority(TIM7_IRQn, 0U, 0U);
    HAL_NVIC_EnableIRQ(TIM7_IRQn);
    TIM7->DIER = TIM_DIER_UIE;
}

static uint8_t pitch_tx_now(int16_t current)
{
    uint8_t frame[8] = {0};
    drv_motor_set_dji(frame, PITCH_CURRENT_SLOT, current);
    return bsp_can_tx(&hcan2, PITCH_CURRENT_CAN_ID, frame);
}

void TIM7_IRQHandler(void)
{
    if (!(TIM7->SR & TIM_SR_UIF)) return;
    TIM7->SR = 0U;
    if (!s_pitch_pending) return;

    /* 邮箱忙时等下一帧反馈重试，过期指令只发零电流。 */
    if (HAL_GetTick() - s_pitch_pending_tick >= GIMBAL_CTRL_PERIOD_TICKS) {
        s_pitch_pending_current = 0;
    }
    if (pitch_tx_now(s_pitch_pending_current) == 0U) {
        s_pitch_pending = false;
    } else {
        ++s_pitch_tx_failures;
    }
}

static uint8_t app_gimbal_pitch_send(int16_t current)
{
    const uint32_t irq_state = __get_PRIMASK();
    __disable_irq();
    s_pitch_pending_current = current;
    s_pitch_pending_tick = HAL_GetTick();
    s_pitch_pending = true;
    __set_PRIMASK(irq_state);
    return 0U;
}

static uint8_t pitch_stop_now(void)
{
    const uint32_t irq_state = __get_PRIMASK();
    __disable_irq();
    TIM7->CR1 = TIM_CR1_OPM | TIM_CR1_URS;
    TIM7->SR = 0U;
    s_pitch_pending_current = 0;
    const uint8_t status = pitch_tx_now(0);
    s_pitch_pending = status != 0U;
    if (status != 0U) ++s_pitch_tx_failures;
    __set_PRIMASK(irq_state);
    return status;
}

static void armored_gimbal_feedback(uint32_t std_id, uint8_t *data, uint8_t len)
{
    switch (std_id) {
    case HERO_YAW_FEEDBACK_ID:
        s_yaw_feedback_debug.frames_received++;
        s_yaw_feedback_debug.last_frame_length = len;
        s_yaw_feedback_debug.last_frame_command = len > 0U ? data[0] : 0U;
        if (len == 8U && data[0] == 0x9CU) {
            drv_motor_solve_lk(data, &s_yaw_feedback);
            s_yaw_feedback_debug.feedback_decoded++;
            s_yaw_feedback_ready = true;
        }
        break;
    case HERO_PITCH_FEEDBACK_ID:
        if (len != 8U || data[0] >= 0x20U) break;
        if (s_pitch_pending) {
            TIM7->CR1 = TIM_CR1_OPM | TIM_CR1_URS;
            TIM7->EGR = TIM_EGR_UG;
            TIM7->SR = 0U;
            TIM7->CR1 = TIM_CR1_OPM | TIM_CR1_URS | TIM_CR1_CEN;
        }
        drv_motor_solve_dji(data, &s_pitch_feedback);
        s_pitch_offset_count = (int32_t)s_pitch_feedback.angle - (int32_t)HERO_PITCH_CENTER_COUNT;
        ++s_pitch_feedback_frames;
        s_pitch_feedback_ready = true;
        break;
    default:
        break;
    }
}

static gimbal_feedback_t gimbal_feedback_snapshot(void)
{
    /* 避免 CAN 中断在读取同一轴的角度和速度之间更新反馈。 */
    const uint32_t irq_state = __get_PRIMASK();
    __disable_irq();
    const gimbal_feedback_t feedback = {
        .yaw = s_yaw_feedback,
        .pitch = s_pitch_feedback,
        .yaw_ready = s_yaw_feedback_ready,
        .pitch_ready = s_pitch_feedback_ready,
        .pitch_frame = s_pitch_feedback_frames,
    };
    __set_PRIMASK(irq_state);
    return feedback;
}

static void armored_gimbal_axis_pid_init(void)
{
    //yaw
    lib_pid_init(&s_yaw_pid.position_loop, 1, 0, 0,
                 0.0f, 0.0f, 0.0f, 0.0f, -1100.0f, 1100.0f, 110);
    lib_pid_init(&s_yaw_pid.speed_loop, 1, 0, 0.0f,
                 0.0f, 0.0f, 0.0f, 0.0f,
                 -2048, 2048, 216.0f);
    /* Pitch 使用编码器正方向的弧度误差，实测速度提供阻尼，直接输出电流。 */
    lib_pid_init(&s_pitch_pid, 22000.0f, 4000.0f, 250.0f,
                 1100.0f, 0.0f, 5000.0f, 5000.0f,
                 DRV_MOTOR_GM6020_CURRENT_MIN, DRV_MOTOR_GM6020_CURRENT_MAX, 500.0f);
}

static uint8_t app_gimbal_yaw_send(int16_t current)
{
    uint8_t frame[8];
    drv_motor_set_lk(frame, YAW_FORCE_ZERO_CURRENT ? 0 : current);
    return bsp_can_tx(&hcan2, HERO_YAW_QUERY_CAN_ID, frame);
}

static uint8_t app_gimbal_yaw_ctrl(float target_cdeg, const drv_motor_data_t *feedback)
{
    const float actual_cdeg = yaw_relative_cdeg(feedback->angle);
    const float target_speed = lib_pid_calc(&s_yaw_pid.position_loop,
        target_cdeg, actual_cdeg, GIMBAL_CTRL_DT);
    const float output = lib_pid_calc(&s_yaw_pid.speed_loop,
        target_speed, (float)feedback->speed, GIMBAL_CTRL_DT);
    return app_gimbal_yaw_send(yaw_limit_current(actual_cdeg, output));
}

#if GIMBAL_PITCH_VOFA_ENABLE
/* UART1 JustFloat，125 Hz。角度以机械中心为零，低头为正。 */
static void gimbal_pitch_vofa_send(const drv_motor_data_t *feedback, float target_count,
                                   float integral_term, float gravity_cos, float assist, int16_t current, uint8_t tx_status)
{
    if (++s_pitch_vofa_divider < 2U) {
        return;
    }
    s_pitch_vofa_divider = 0U;
    const float actual_count = feedback ? (float)feedback->angle : NAN;
    /* 此处仍保存上一控制周期的目标，按 4 ms 差分，不按 VOFA 的 8 ms。 */
    const float target_rad_s = s_pitch_target.initialized && isfinite(target_count)
        ? lib_enc_conv(target_count - s_pitch_target.target_count, LIB_ENC13_TO_RAD) / GIMBAL_CTRL_DT
        : 0.0f;
    const float data[] = {
        (target_count - HERO_PITCH_CENTER_COUNT) * PITCH_DEG_PER_COUNT, // CH0 目标角度 (°)
        (actual_count - HERO_PITCH_CENTER_COUNT) * PITCH_DEG_PER_COUNT, // CH1 实际角度 (°)
        (target_count - actual_count) * PITCH_DEG_PER_COUNT,            // CH2 角度误差 (°)
        tx_status == 0U ? (float)current : NAN, // CH3 待发送电流
        feedback ? (float)feedback->current : NAN, // CH4 反馈电流
        s_pitch_pid.kp * s_pitch_pid.err, // CH5 P
        integral_term, // CH6 I
        -s_pitch_pid.kd * s_pitch_pid.speed_lpf.out, // CH7 D
        lib_clamp(s_pitch_pid.kff_g * gravity_cos,
                  -s_pitch_pid.max_ff_g, s_pitch_pid.max_ff_g), // CH8 重力前馈
        assist, // CH9 静摩擦补偿电流
        feedback ? lib_rpm_to_rad_s((float)feedback->speed) : NAN, // CH10 原始角速度 rad/s
        s_pitch_pid.speed_lpf.out, // CH11 D 项使用的滤波角速度 rad/s
        target_rad_s, // CH12 限幅后目标角速度 rad/s
    };
    (void)drv_vofa_port_send_n(data, sizeof(data) / sizeof(data[0]));
}
#endif

static uint8_t app_gimbal_pitch_ctrl(float target_count, const drv_motor_data_t *feedback, uint32_t frame)
{
    const float actual_count = (float)feedback->angle;
    const float actual_rad_s = lib_rpm_to_rad_s((float)feedback->speed);
    /* 目标和反馈均以机械中心为零，编码器增大（低头）为正。 */
    const float actual_rad = lib_enc_conv(actual_count - HERO_PITCH_CENTER_COUNT, LIB_ENC13_TO_RAD);
    const float target_rad = lib_enc_conv(target_count - HERO_PITCH_CENTER_COUNT, LIB_ENC13_TO_RAD);
    const float gravity_cos = cosf(actual_rad);
    /* 仅在目标保持、接近静止且远离机械端点时积分。低头实测约 3433。 */
    const float guard_min = PITCH_SOFT_MIN_COUNT + PITCH_SOFT_ZONE_COUNT;
    const float guard_max = fminf(PITCH_SOFT_MAX_COUNT, 3433.0f) - PITCH_SOFT_ZONE_COUNT;
    const bool allow_i = s_pitch_target.initialized &&
        fabsf(target_count - s_pitch_target.target_count) < 0.01f &&
        fabsf(target_rad - actual_rad) < 0.06981317f && /* 4 deg */
        fabsf(actual_rad_s) < 0.15f &&
        actual_count > guard_min && actual_count < guard_max &&
        target_count > guard_min && target_count < guard_max;

    /* 用局部副本关闭积分，保留 Watch 中配置的 Ki 和连续的速度滤波状态。 */
    lib_pid_t step = s_pitch_pid;
    if (!allow_i) step.ki = 0.0f;
    const float raw_current = lib_pid_pos_calc(&step, target_rad, actual_rad,
                                               gravity_cos, 0.0f, actual_rad_s, GIMBAL_CTRL_DT);
    step.ki = s_pitch_pid.ki;
    s_pitch_pid = step;

    /* 使用实测行程衰减朝外的总电流，朝内恢复不受限制。 */
    /* 在软限位清空积分前记录本周期积分输出。 */
    const float integral_term = s_pitch_pid.ki * s_pitch_pid.integral;
    /* Low-speed breakaway assist shares the I-term budget. No remembered
       direction across reversals, stale samples, motion or guard zones. */

    const float limit = pitch_friction_limit;
    const float err_deg = (target_count - actual_count) * PITCH_DEG_PER_COUNT;
    if (allow_i && frame != s_pitch_assist_frame && isfinite(limit) && limit > 0.0f &&
        fabsf(err_deg) > 0.2f && fabsf(step.speed_lpf.out) < 0.15f &&
        fabsf(raw_current) < DRV_MOTOR_GM6020_CURRENT_MAX) {
        const float budget = fmaxf(0.0f, 500.0f - fabsf(step.ki * step.integral));
        const float demand = fminf(limit, 500.0f) *
            lib_clamp((fabsf(err_deg) - 0.2f) / 0.8f, 0.0f, 1.0f);
        if (s_pitch_assist * err_deg < 0.0f) s_pitch_assist = 0.0f;
        const float amplitude = fminf(fminf(budget, demand), fabsf(s_pitch_assist) + 4.0f);
        s_pitch_assist = err_deg > 0.0f ? amplitude : -amplitude;
    } else {
        s_pitch_assist = 0.0f;
    }
    s_pitch_assist_frame = frame;
    float current = lib_clamp(raw_current + s_pitch_assist,
                              DRV_MOTOR_GM6020_CURRENT_MIN, DRV_MOTOR_GM6020_CURRENT_MAX);
    if (current > 0.0f && actual_count > PITCH_SOFT_MAX_COUNT - PITCH_SOFT_ZONE_COUNT) {
        current *= lib_clamp((PITCH_SOFT_MAX_COUNT - actual_count) / PITCH_SOFT_ZONE_COUNT, 0.0f, 1.0f);
        s_pitch_pid.integral = 0.0f;
    } else if (current < 0.0f && actual_count < PITCH_SOFT_MIN_COUNT + PITCH_SOFT_ZONE_COUNT) {
        current *= lib_clamp((actual_count - PITCH_SOFT_MIN_COUNT) / PITCH_SOFT_ZONE_COUNT, 0.0f, 1.0f);
        s_pitch_pid.integral = 0.0f;
    }
    s_pitch_pid.out = current;
    s_pitch_current_output = current;
    const uint8_t status = app_gimbal_pitch_send((int16_t)current);
#if GIMBAL_PITCH_VOFA_ENABLE
    gimbal_pitch_vofa_send(feedback, target_count, integral_term, gravity_cos, s_pitch_assist, (int16_t)current, status);
#else
    armored_pitch_debug = (armored_pitch_debug_t){
        .target_deg = (target_count - HERO_PITCH_CENTER_COUNT) * PITCH_DEG_PER_COUNT,
        .actual_deg = (actual_count - HERO_PITCH_CENTER_COUNT) * PITCH_DEG_PER_COUNT,
        .error_deg = err_deg,
        .cmd_current = (int16_t)current,
        .feedback_current = feedback->current,
        .p = step.kp * step.err,
        .i = integral_term,
        .d = -step.kd * step.speed_lpf.out,
        .gravity = lib_clamp(step.kff_g * gravity_cos, -step.max_ff_g, step.max_ff_g),
        .assist = s_pitch_assist,
    };
#endif
    return status;
}

static void gimbal_reset_target(void)
{
    s_yaw_target.initialized = false;
    s_pitch_target.initialized = false;
    s_pitch_current_output = 0.0f;
}

static void gimbal_yaw_reset(void)
{
    s_yaw_target.initialized = false;
    lib_pid_reset(&s_yaw_pid.position_loop);
    lib_pid_reset(&s_yaw_pid.speed_loop);
}

uint8_t gimbal_yaw_stop(void)
{
    gimbal_yaw_reset();
    return app_gimbal_yaw_send(0);
}

uint8_t gimbal_pitch_stop(void)
{
    s_pitch_target.initialized = false;
    s_pitch_current_output = 0.0f;
    s_pitch_assist = 0.0f;
    lib_pid_reset(&s_pitch_pid);
    const uint8_t status = pitch_stop_now();
    /* 停止时没有位置目标，仍可观察电机反馈和零电流指令。 */
    const gimbal_feedback_t feedback = gimbal_feedback_snapshot();
#if GIMBAL_PITCH_VOFA_ENABLE
    gimbal_pitch_vofa_send(feedback.pitch_ready ? &feedback.pitch : NULL, NAN, 0.0f, 0.0f, 0.0f, 0, status);
#else
    armored_pitch_debug = (armored_pitch_debug_t){
        .target_deg = NAN,
        .actual_deg = feedback.pitch_ready ?
            ((float)feedback.pitch.angle - HERO_PITCH_CENTER_COUNT) * PITCH_DEG_PER_COUNT : NAN,
        .error_deg = NAN,
        .feedback_current = feedback.pitch_ready ? (float)feedback.pitch.current : NAN,
    };
#endif
    return status;
}

uint8_t gimbal_stop(void)
{
    const uint8_t yaw_status = gimbal_yaw_stop();
    const uint8_t pitch_status = gimbal_pitch_stop();
    return yaw_status | pitch_status;
}

/* 切换坐标系时清除旧环状态，角速度指令从新坐标系的实测位置起步。 */
static float yaw_rate_target(yaw_frame_t frame, float actual_cdeg, float rate_dps)
{
    const float start = s_yaw_target.initialized && s_yaw_target.frame == frame
        ? s_yaw_target.target_cdeg : actual_cdeg;
    return start + rate_dps * GIMBAL_CTRL_DT * 100.0f;
}

static void yaw_set_target(yaw_frame_t frame, float target_cdeg)
{
    if (s_yaw_target.initialized && s_yaw_target.frame != frame) {
        gimbal_yaw_reset();
    }
    s_yaw_target.frame = frame;
    s_yaw_target.target_cdeg = target_cdeg;
    s_yaw_target.initialized = true;
}

static float pitch_rate_target(float actual_count, float rate_dps)
{
    if (!isfinite(rate_dps)) {
        return NAN;
    }
    const float start = s_pitch_target.initialized ? s_pitch_target.target_count : actual_count;
    /* 负速抬头，正速低头。按运动方向计算到对应限位的剩余行程。 */
    const float remaining = rate_dps < 0.0f ? start - PITCH_SOFT_MIN_COUNT
                                            : PITCH_SOFT_MAX_COUNT - start;
    const float max_cps = fminf(PITCH_MAX_RATE_CPS,
        sqrtf(2.0f * PITCH_DECEL_CPS2 * fmaxf(remaining, 0.0f)));
    const float limit_dps = max_cps * PITCH_DEG_PER_COUNT;
    return start + lib_clamp(rate_dps, -limit_dps, limit_dps) / PITCH_DEG_PER_COUNT * GIMBAL_CTRL_DT;
}

static uint8_t yaw_apply_relative(float target_cdeg, const gimbal_feedback_t *feedback)
{
    if (!feedback->yaw_ready || !isfinite(target_cdeg)) {
        return gimbal_yaw_stop();
    }
    yaw_set_target(YAW_FRAME_RELATIVE, lib_clamp(target_cdeg, -YAW_LIMIT_CDEG, YAW_LIMIT_CDEG));
    return app_gimbal_yaw_ctrl(s_yaw_target.target_cdeg, &feedback->yaw);
}

static uint8_t pitch_apply(float target_count, const gimbal_feedback_t *feedback)
{
    if (!feedback->pitch_ready || !isfinite(target_count)) {
        return gimbal_pitch_stop();
    }
    const float limited = lib_clamp(target_count, PITCH_SOFT_MIN_COUNT, PITCH_SOFT_MAX_COUNT);
    const uint8_t status = app_gimbal_pitch_ctrl(limited, &feedback->pitch, feedback->pitch_frame);
    s_pitch_target.target_count = limited;
    s_pitch_target.initialized = true;
    return status;
}

uint8_t gimbal_yaw_ctrl_rate(float yaw_rate_dps)
{
    const gimbal_feedback_t feedback = gimbal_feedback_snapshot();
    const float actual = yaw_relative_cdeg(feedback.yaw.angle);
    return yaw_apply_relative(yaw_rate_target(YAW_FRAME_RELATIVE, actual, yaw_rate_dps), &feedback);
}

uint8_t gimbal_yaw_ctrl_angle(float yaw_deg)
{
    const gimbal_feedback_t feedback = gimbal_feedback_snapshot();
    return yaw_apply_relative(yaw_deg * 100.0f, &feedback);
}

uint8_t gimbal_pitch_ctrl_rate(float pitch_rate_dps)
{
    const gimbal_feedback_t feedback = gimbal_feedback_snapshot();
    return pitch_apply(pitch_rate_target((float)feedback.pitch.angle, pitch_rate_dps), &feedback);
}

uint8_t gimbal_pitch_ctrl_angle(float pitch_deg)
{
    const gimbal_feedback_t feedback = gimbal_feedback_snapshot();
    return pitch_apply(HERO_PITCH_CENTER_COUNT + pitch_deg / PITCH_DEG_PER_COUNT, &feedback);
}

/* 保留双轴入口的同一帧快照和异常指令同时停两轴的行为。 */
static uint8_t gimbal_apply_target(float yaw_cdeg, float pitch_count, const gimbal_feedback_t *feedback)
{
    if (!isfinite(yaw_cdeg) || !isfinite(pitch_count)) {
        return gimbal_stop();
    }
    const uint8_t yaw_status = yaw_apply_relative(yaw_cdeg, feedback);
    const uint8_t pitch_status = pitch_apply(pitch_count, feedback);
    return yaw_status | pitch_status;
}

uint8_t gimbal_ctrl_angle(float yaw_deg, float pitch_deg)
{
    const gimbal_feedback_t feedback = gimbal_feedback_snapshot();
    const float yaw_cdeg = yaw_deg * 100.0f;
    const float pitch_count = HERO_PITCH_CENTER_COUNT + pitch_deg / PITCH_DEG_PER_COUNT;
    return gimbal_apply_target(yaw_cdeg, pitch_count, &feedback);
}

uint8_t gimbal_ctrl_rate(float yaw_rate_dps, float pitch_rate_dps)
{
    const gimbal_feedback_t feedback = gimbal_feedback_snapshot();
    const float actual = yaw_relative_cdeg(feedback.yaw.angle);
    return gimbal_apply_target(
        yaw_rate_target(YAW_FRAME_RELATIVE, actual, yaw_rate_dps),
        pitch_rate_target((float)feedback.pitch.angle, pitch_rate_dps), &feedback);
}

static float yaw_wrap_cdeg(float angle)
{
    angle = fmodf(angle, 36000.0f);
    if (angle >= 18000.0f) return angle - 36000.0f;
    if (angle < -18000.0f) return angle + 36000.0f;
    return angle;
}

static uint8_t yaw_ctrl_world(float command, bool rate_mode)
{
    const gimbal_feedback_t feedback = gimbal_feedback_snapshot();
    if (!feedback.yaw_ready || !s_imu_ready || !isfinite(command)) {
        return gimbal_yaw_stop();
    }

    /* IMU 固定在底盘上。近水平时，车体 Z 轴角速度近似底盘航向变化率。 */
    drv_imu_real_t gyro;
    drv_imu_get_body_gyro(app_gimbal_imu, &gyro);
    const float body_cdeg = app_gimbal_imu->euler.yaw * 100.0f;
    const float relative_cdeg = yaw_relative_cdeg(feedback.yaw.angle);
    const float world_dps = lib_rad_to_deg(gyro.z)
        + YAW_ENCODER_SIGN * (float)feedback.yaw.speed * YAW_SPEED_DPS_PER_LSB;
    if (!isfinite(body_cdeg) || !isfinite(world_dps)) {
        return gimbal_yaw_stop();
    }

    const float actual_cdeg = yaw_wrap_cdeg(body_cdeg + YAW_ENCODER_SIGN * relative_cdeg);
    const float requested = rate_mode
        ? yaw_rate_target(YAW_FRAME_WORLD, actual_cdeg, command) : command * 100.0f;
    if (!isfinite(requested)) {
        return gimbal_yaw_stop();
    }

    /* 将世界目标投影到机械行程内，仅保存可达目标，避免在限位处继续积分。 */
    const float requested_rel = YAW_ENCODER_SIGN * yaw_wrap_cdeg(requested - body_cdeg);
    const float limited_rel = lib_clamp(requested_rel, -YAW_LIMIT_CDEG, YAW_LIMIT_CDEG);
    yaw_set_target(YAW_FRAME_WORLD, yaw_wrap_cdeg(body_cdeg + YAW_ENCODER_SIGN * limited_rel));

    /* 将世界系最短角差和对地角速度转回原 PID 的电机正向、百分度和速度原始单位。 */
    const float error = YAW_ENCODER_SIGN * yaw_wrap_cdeg(s_yaw_target.target_cdeg - actual_cdeg);
    const float target_speed = lib_pid_calc(&s_yaw_pid.position_loop, error, 0.0f, GIMBAL_CTRL_DT);
    const float actual_speed = YAW_ENCODER_SIGN * world_dps / YAW_SPEED_DPS_PER_LSB;
    const float output = lib_pid_calc(&s_yaw_pid.speed_loop, target_speed, actual_speed, GIMBAL_CTRL_DT);
    /* 即使位置目标已经限幅，底盘旋转补偿仍可能要求电机向行程外施力。 */
    return app_gimbal_yaw_send(yaw_limit_current(relative_cdeg, output));
}

uint8_t gimbal_yaw_ctrl_world_rate(float yaw_rate_dps)
{
    return yaw_ctrl_world(yaw_rate_dps, true);
}

uint8_t gimbal_yaw_ctrl_world_angle(float yaw_deg)
{
    return yaw_ctrl_world(yaw_deg, false);
}

float app_armored_gimbal_get_pitch_current(void)
{
    return s_pitch_current_output;
}

void app_armored_gimbal_yaw_home(void)
{
    armored_gimbal_axis_pid_init();
    bsp_can_rx_reg(&hcan2, HERO_YAW_FEEDBACK_ID, armored_gimbal_feedback);
    if (YAW_FORCE_ZERO_CURRENT) {
        (void)app_gimbal_yaw_send(0);
        return;
    }

    uint8_t frame[8];
    const float target_cdeg = 0.0f;
    /* 冷启动先等电机就绪，收到首帧后再使用运行中的反馈超时。 */
    const uint32_t first_feedback_timeout_ms = 2000U;
    const uint32_t start = HAL_GetTick();
    uint32_t last_feedback = start;
    uint32_t feedback_timeout_ms = first_feedback_timeout_ms;
    uint32_t sequence = s_yaw_feedback_debug.feedback_decoded;
    uint8_t settled_frames = 0U;

    while (settled_frames < YAW_HOME_SETTLED_FRAMES &&
           HAL_GetTick() - start < YAW_HOME_TIMEOUT_MS &&
           HAL_GetTick() - last_feedback < feedback_timeout_ms) {
        const uint32_t cycle_start = HAL_GetTick();
        /* 与正常 Yaw 同步：周期中点查询，周期末读取中断反馈并发送电流。 */
        while (HAL_GetTick() - cycle_start < YAW_HOME_PERIOD_MS / 2U) {}
        drv_motor_get_lk(frame);
        bsp_can_tx(&hcan2, HERO_YAW_QUERY_CAN_ID, frame);
        while (HAL_GetTick() - cycle_start < YAW_HOME_PERIOD_MS) {}

        /* 序号与电机数据取自同一帧，跨周期到达的反馈也只处理一次。 */
        const uint32_t irq_state = __get_PRIMASK();
        __disable_irq();
        const uint32_t received = s_yaw_feedback_debug.feedback_decoded;
        const drv_motor_data_t feedback = s_yaw_feedback;
        __set_PRIMASK(irq_state);
        if (sequence == received) {
            settled_frames = 0U;
            (void)app_gimbal_yaw_send(0);
            continue;
        }
        sequence = received;
        last_feedback = HAL_GetTick();
        feedback_timeout_ms = YAW_HOME_FEEDBACK_TIMEOUT_MS;
        const float actual_cdeg = yaw_relative_cdeg(feedback.angle);
        const bool settled = fabsf(target_cdeg - actual_cdeg) <= YAW_HOME_TOLERANCE_DEG * 100.0f &&
                             feedback.speed == 0;
        settled_frames = settled ? settled_frames + 1U : 0U;

        const float target_speed = lib_pid_calc(&s_yaw_pid.position_loop,
            target_cdeg, actual_cdeg, GIMBAL_CTRL_DT);
        const float output = lib_pid_calc(&s_yaw_pid.speed_loop,
            target_speed, (float)feedback.speed, GIMBAL_CTRL_DT);

        const float current = lib_clamp(output, -YAW_HOME_CURRENT_LIMIT, YAW_HOME_CURRENT_LIMIT);
        (void)app_gimbal_yaw_send(settled ? 0 : yaw_limit_current(actual_cdeg, current));
    }
    (void)app_gimbal_yaw_send(0);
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
            s_attitude_update_tick = now;
            s_imu_ready = true;
        }
    }
}

void app_armored_gimbal_init(drv_imu_t *imu_data)
{
    app_gimbal_imu = imu_data;
    s_imu_ready = false;
    /* 重装云台板与底盘板同向固定在车体上，采用相同的安装角和航向定义。 */
    if (imu_data) {
        drv_imu_set_mounting(imu_data, 0.0f, 0.0f, 0.0f);
        drv_imu_set_euler_mode(imu_data, DRV_IMU_EULER_ZYX);
    }
    s_gimbal_last_imu_tick = HAL_GetTick();
    s_gimbal_ticks = 0U;
    armored_gimbal_axis_pid_init();
    gimbal_reset_target();
    s_yaw_feedback_ready = false;
    s_pitch_feedback_ready = false;
    s_pitch_feedback_frames = 0U;
    s_pitch_assist_frame = 0U;
    s_pitch_assist = 0.0f;
    pitch_tx_timer_init();
#if GIMBAL_PITCH_VOFA_ENABLE
    s_pitch_vofa_divider = 0U;
#endif
    bsp_can_rx_reg(&hcan2, HERO_YAW_FEEDBACK_ID, armored_gimbal_feedback);
    bsp_can_rx_reg(&hcan2, HERO_PITCH_FEEDBACK_ID, armored_gimbal_feedback);
    (void)pitch_stop_now();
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

bool app_armored_gimbal_tick_1khz(void)
{
    armored_gimbal_update_imu();
    // 周期中点查询，周期末发送电流，给 CAN 接收中断留出处理时间。
    ++s_gimbal_ticks;
    if (s_gimbal_ticks == GIMBAL_CTRL_PERIOD_TICKS / 2U) {
        armored_gimbal_yaw_poll_feedback();
    }
    if (s_gimbal_ticks < GIMBAL_CTRL_PERIOD_TICKS) {
        return false;
    }
    s_gimbal_ticks = 0U;
    return true;
}

static float gimbal_dbus_stick(uint16_t channel)
{
    const float centered = (float)channel - DRV_DBUS_CHANNEL_CENTER;
    return fabsf(centered) <= DBUS_STICK_DEADBAND ? 0.0f
        : lib_clamp(centered / DRV_DBUS_CHANNEL_RANGE, -1.0f, 1.0f);
}

/* 系统测试入口。更换输入源时只需替换调度就绪后的指令生成部分。 */
void app_armored_gimbal_ctrl_1khz(void)
{
    if (!app_armored_gimbal_tick_1khz()) {
        return;
    }
    const drv_dbus_data_t *dbus = drv_dbus_port_get_data();
    if (dbus == NULL) {
        (void)gimbal_stop();
        return;
    }
    const float yaw_rate_dps = -gimbal_dbus_stick(dbus->rc.ch[0]) * DBUS_YAW_RATE_DPS;
    const float pitch_rate_dps = -gimbal_dbus_stick(dbus->rc.ch[3]) * DBUS_PITCH_RATE_DPS;
    (void)gimbal_ctrl_rate(yaw_rate_dps, pitch_rate_dps);
}

void gimbal_get_status(gimbal_status_t *out)
{
    if (out == NULL) {
        return;
    }

    /* 清空上一周期的反馈数据 */
    *out = (gimbal_status_t){0};

    /* 获取同一时刻的两轴电机反馈快照 */
    const gimbal_feedback_t feedback = gimbal_feedback_snapshot();

    /* 更新反馈就绪状态 */
    out->yaw_ready = feedback.yaw_ready;
    out->pitch_ready = feedback.pitch_ready;

    /* Yaw 相对底盘反馈 */
    if (out->yaw_ready) {
        out->yaw_relative_deg = YAW_ENCODER_SIGN * yaw_relative_cdeg(feedback.yaw.angle) / 100.0f;

        out->yaw_relative_dps =YAW_ENCODER_SIGN *
            (float)feedback.yaw.speed * YAW_SPEED_DPS_PER_LSB;
    }

    /* Pitch 相对机械中心反馈 */
    if (out->pitch_ready) {
        out->pitch_deg = ((float)feedback.pitch.angle - HERO_PITCH_CENTER_COUNT) * PITCH_DEG_PER_COUNT;
        out->pitch_rate_dps = (float)feedback.pitch.speed * 6.0f; // RPM 转 °/s，低头为正
    }

    /* 获取底盘 IMU 反馈 */
    if (s_imu_ready && app_gimbal_imu != NULL) {
        drv_imu_real_t gyro;
        drv_imu_get_body_gyro(app_gimbal_imu, &gyro);

        const float body_yaw_deg = app_gimbal_imu->euler.yaw;
        const float body_yaw_dps = lib_rad_to_deg(gyro.z);

        out->imu_yaw_deg = yaw_wrap_cdeg(body_yaw_deg * 100.0f) / 100.0f;
        out->imu_pitch_deg = app_gimbal_imu->euler.pitch;
        out->imu_roll_deg = app_gimbal_imu->euler.roll;
        out->attitude_valid = (uint32_t)(HAL_GetTick() - s_attitude_update_tick) < 20U &&
                              drv_imu_port_is_online(20U) &&
                              isfinite(out->imu_yaw_deg) && isfinite(out->imu_pitch_deg) &&
                              isfinite(out->imu_roll_deg);

        out->imu_ready =isfinite(body_yaw_deg) && isfinite(body_yaw_dps);

        /* Yaw 世界系反馈 */
        if (out->yaw_ready && out->imu_ready) {
            out->yaw_world_deg = yaw_wrap_cdeg(
                (body_yaw_deg + out->yaw_relative_deg)* 100.0f) / 100.0f;

            out->yaw_world_dps =body_yaw_dps + out->yaw_relative_dps;
        }
    }
}

#include "app_Armored_launcher.h"
#include "Config/armored/armored_cfg.h"
#include "Bsp/bsp_can.h"
#include "drv_motor.h"
#include "Lib/Lib_math/lib_math.h"
#include "Lib/Lib_pid/lib_pid.h"
#include <math.h>

#define LAUNCHER_DT          0.004f
#define FEEDER_CPR           8192
#define FEEDER_RAD_PER_COUNT (2.0f * LIB_PI / (FEEDER_CPR * DRV_MOTOR_M3508_REDUCTION))
#define FEEDER_STEP_ANGLE    (LIB_PI / 3.0f)
#define FEEDER_SETTLE_TICKS  5U
#define FEEDER_SLOT          (FEEDER_MOTOR_FEEDBACK_ID - 0x205U)
#define FRICTION_L_SLOT      (FRICTION_MOTOR_L_FEEDBACK_ID - 0x205U)
#define FRICTION_R_SLOT      (FRICTION_MOTOR_R_FEEDBACK_ID - 0x205U)

#if FRICTION_L_SLOT > 3U || FRICTION_R_SLOT > 3U || FRICTION_L_SLOT == FRICTION_R_SLOT || \
    FRICTION_L_SLOT == FEEDER_SLOT || FRICTION_R_SLOT == FEEDER_SLOT
#error "Invalid or duplicate launcher current slot"
#endif

#if FEEDER_MOTOR_FEEDBACK_ID < 0x205U || FEEDER_MOTOR_FEEDBACK_ID > 0x208U
#error "Feeder motor outside the 0x1FF current group"
#endif

typedef enum {
    FEEDER_STATE_STOP = 0,
    FEEDER_STATE_HOLD,
    FEEDER_STATE_MOVING,
    FEEDER_STATE_SPEED_TEST
} feeder_state_t;

typedef struct {
    int64_t count;
    drv_motor_data_t motor;
    bool valid;
} feeder_feedback_t;

typedef struct {
    lib_pid_t position_loop;
    lib_pid_t speed_loop;
    feeder_state_t state;
    bool step_armed;
    uint8_t settle_count;
    float actual_angle;
    float target_angle;
    float actual_speed;
    float target_speed;
    int16_t send_current;
} feeder_motor_t;

typedef struct {
    drv_motor_data_t motor;
    bool valid;
} friction_feedback_t;

typedef struct {
    volatile friction_feedback_t feedback;
    lib_pid_t speed_loop;
    int16_t send_current;
} friction_motor_t;

static friction_motor_t s_left, s_right;

/* 台架调速默认参数。monitor 只发布观测值，不作为控制输入。 */
volatile launcher_debug_t launcher_debug = {
    .feeder.param = {
        .position_kp = 0.0f,
        .speed_kp = 3200.0f,
        .speed_ki = 400.0f,
        .speed_max_iout = 500.0f,
        .max_speed = 2000.0f,
        .max_acceleration = 0.0f,
        .max_current = 16384.0f,
        .position_tolerance = 0.0f,
        .speed_tolerance = 500.0f,
        .test_speed_rad_s = -3.0f,
    },
    .friction = {
        .test_speed_rad_s = -900.0f,
        .left_param = {
            .speed_kp = 80.0f,
            .speed_ki = 0.0f,
            .speed_max_iout = 0.0f,
            .max_current = 16384.0f,
            .max_speed = 1000.0f,
        },
        .right_param = {
            .speed_kp = 75.0f,
            .speed_ki = 0.0f,
            .speed_max_iout = 0.0f,
            .max_current = 16384.0f,
            .max_speed = 1000.0f,
        },
    },
};
static volatile feeder_feedback_t s_feedback;
static feeder_motor_t s_feeder;
static bool s_launcher_initialized;

/* 按 CAN 接收频率累计转子圈数。第一次有效反馈定义相对零点。 */
static void launcher_feedback(uint32_t id, uint8_t *data, uint8_t len)
{
    if (!data || len != 8U) return;

    drv_motor_data_t motor = {0};
    drv_motor_solve_dji(data, &motor);
    if (motor.angle >= FEEDER_CPR) return;

    if (id == FRICTION_MOTOR_L_FEEDBACK_ID || id == FRICTION_MOTOR_R_FEEDBACK_ID) {
        friction_motor_t *wheel = id == FRICTION_MOTOR_L_FEEDBACK_ID ? &s_left : &s_right;
        wheel->feedback = (friction_feedback_t){.motor = motor, .valid = true};
        return;
    }
    if (id != FEEDER_MOTOR_FEEDBACK_ID) return;

    if (s_feedback.valid) {
        int32_t delta = (int32_t)motor.angle - s_feedback.motor.angle;
        if (delta > FEEDER_CPR / 2) delta -= FEEDER_CPR;
        else if (delta < -FEEDER_CPR / 2) delta += FEEDER_CPR;
        s_feedback.count += delta;
    }
    s_feedback.motor = motor;
    s_feedback.valid = true;
}

static void launcher_pid_init(void)
{
    const feeder_param_t p = launcher_debug.feeder.param;
    lib_pid_init(&s_feeder.position_loop, p.position_kp, 0, 0, 0, 0, 0, 0,
                 -p.max_speed, p.max_speed, 0);
    lib_pid_init(&s_feeder.speed_loop, p.speed_kp, p.speed_ki, 0, 0, 0, 0, 0,
                 -p.max_current, p.max_current, p.speed_max_iout);
    const friction_param_t left = launcher_debug.friction.left_param;
    const friction_param_t right = launcher_debug.friction.right_param;
    lib_pid_init(&s_left.speed_loop, left.speed_kp, left.speed_ki, 0, 0, 0, 0, 0,
                 -left.max_current, left.max_current, left.speed_max_iout);
    lib_pid_init(&s_right.speed_loop, right.speed_kp, right.speed_ki, 0, 0, 0, 0, 0,
                 -right.max_current, right.max_current, right.speed_max_iout);
}

static void launcher_can_init(void)
{
    bsp_can_rx_reg(&hcan2, FEEDER_MOTOR_FEEDBACK_ID, launcher_feedback);
    bsp_can_rx_reg(&hcan2, FRICTION_MOTOR_L_FEEDBACK_ID, launcher_feedback);
    bsp_can_rx_reg(&hcan2, FRICTION_MOTOR_R_FEEDBACK_ID, launcher_feedback);
}

void launcher_init(void)
{
    s_launcher_initialized = false;
    s_feeder = (feeder_motor_t){0};
    s_feedback = (feeder_feedback_t){0};
    launcher_debug.feeder.monitor = (feeder_monitor_t){0};
    s_left = (friction_motor_t){0};
    s_right = (friction_motor_t){0};
    launcher_debug.friction.left_monitor = (friction_monitor_t){0};
    launcher_debug.friction.right_monitor = (friction_monitor_t){0};
    launcher_pid_init();
    launcher_can_init();
    s_launcher_initialized = true;
}

/* Watch 逐项写入时，未填完的控制参数不能启动动作。 */
static bool feeder_speed_param_valid(const feeder_param_t *p)
{
    return isfinite(p->speed_kp) && p->speed_kp > 0.0f &&
           isfinite(p->speed_ki) && p->speed_ki >= 0.0f &&
           isfinite(p->speed_max_iout) && p->speed_max_iout >= 0.0f &&
           isfinite(p->max_speed) && p->max_speed > 0.0f &&
           isfinite(p->max_current) && p->max_current > 0.0f;
}

static bool feeder_param_valid(const feeder_param_t *p)
{
    return feeder_speed_param_valid(p) &&
           isfinite(p->position_kp) && p->position_kp > 0.0f &&
           isfinite(p->max_acceleration) && p->max_acceleration > 0.0f &&
           isfinite(p->position_tolerance) && p->position_tolerance > 0.0f &&
           p->position_tolerance < FEEDER_STEP_ANGLE &&
           isfinite(p->speed_tolerance) && p->speed_tolerance > 0.0f;
}

/* 在线修改增益时保留积分和历史误差。 */
static void feeder_speed_param_update(const feeder_param_t *p)
{
    lib_pid_t *speed = &s_feeder.speed_loop;
    speed->kp = p->speed_kp;
    speed->ki = p->speed_ki;
    speed->max_out = lib_clamp(p->max_current, 0.0f, DRV_MOTOR_M3508_CURRENT_MAX);
    speed->min_out = -speed->max_out;
    speed->max_iout = lib_clamp(p->speed_max_iout, 0.0f, speed->max_out);
}

static void feeder_stop(void)
{
    s_feeder.state = FEEDER_STATE_STOP;
    s_feeder.step_armed = false;
    s_feeder.settle_count = 0U;
    s_feeder.target_angle = s_feeder.actual_angle;
    s_feeder.target_speed = 0.0f;
    s_feeder.send_current = 0;
    lib_pid_reset(&s_feeder.position_loop);
    lib_pid_reset(&s_feeder.speed_loop);
}

static void feeder_state_update(feeder_mode_t mode)
{
    switch (mode) {
    case FEEDER_READY:
        if (s_feeder.state == FEEDER_STATE_STOP) {
            s_feeder.target_angle = s_feeder.actual_angle;
            s_feeder.state = FEEDER_STATE_HOLD;
        }
        /* 运动中的 READY 不中断动作，也不提前允许下一次触发。 */
        s_feeder.step_armed = s_feeder.state == FEEDER_STATE_HOLD;
        break;
    case FEEDER_STEP:
        if (s_feeder.step_armed && s_feeder.state == FEEDER_STATE_HOLD) {
            s_feeder.target_angle += FEEDER_STEP_ANGLE;
            s_feeder.state = FEEDER_STATE_MOVING;
            s_feeder.settle_count = 0U;
        }
        s_feeder.step_armed = false;
        break;
    case FEEDER_STOP:
    default:
        feeder_stop();
        break;
    }
}

static void feeder_speed_execute(const feeder_param_t *p)
{
    feeder_speed_param_update(p);
    const float current = lib_pid_calc(&s_feeder.speed_loop, s_feeder.target_speed,
                                       s_feeder.actual_speed, LAUNCHER_DT);
    s_feeder.send_current = (int16_t)current;
}

static void feeder_control_execute(const feeder_param_t *p)
{
    s_feeder.position_loop.kp = p->position_kp;
    s_feeder.position_loop.max_out = p->max_speed;
    s_feeder.position_loop.min_out = -p->max_speed;
    const float ref = lib_pid_calc(&s_feeder.position_loop, s_feeder.target_angle,
                                   s_feeder.actual_angle, LAUNCHER_DT);
    const float delta = p->max_acceleration * LAUNCHER_DT;
    s_feeder.target_speed += lib_clamp(ref - s_feeder.target_speed, -delta, delta);
    s_feeder.target_speed = lib_clamp(s_feeder.target_speed, -p->max_speed, p->max_speed);
    feeder_speed_execute(p);

    /* 位置和两种速度均稳定 20 ms 后，保持原分度目标。 */
    if (fabsf(s_feeder.target_angle - s_feeder.actual_angle) <= p->position_tolerance &&
        fabsf(s_feeder.actual_speed) <= p->speed_tolerance &&
        fabsf(s_feeder.target_speed) <= p->speed_tolerance) {
        if (s_feeder.settle_count < FEEDER_SETTLE_TICKS) ++s_feeder.settle_count;
        if (s_feeder.settle_count == FEEDER_SETTLE_TICKS) s_feeder.state = FEEDER_STATE_HOLD;
    } else {
        s_feeder.settle_count = 0U;
    }
}

static feeder_feedback_t feeder_feedback_update(void)
{
    /* 在同一个临界区读取 64 位累计值和同帧的速度、电流。 */
    const uint32_t irq = __get_PRIMASK();
    __disable_irq();
    const feeder_feedback_t fb = s_feedback;
    __set_PRIMASK(irq);
    s_feeder.actual_angle = (float)fb.count * FEEDER_RAD_PER_COUNT;
    s_feeder.actual_speed = lib_rpm_to_rad_s(fb.motor.speed) / DRV_MOTOR_M3508_REDUCTION;
    return fb;
}

static void feeder_monitor_update(const feeder_feedback_t *fb)
{
    launcher_debug.feeder.monitor = (feeder_monitor_t){
        .actual_angle = s_feeder.actual_angle,
        .target_angle = s_feeder.target_angle,
        .angle_error = s_feeder.target_angle - s_feeder.actual_angle,
        .actual_speed = s_feeder.actual_speed,
        .target_speed = s_feeder.target_speed,
        .feedback_current = fb->motor.current,
        .output_current = s_feeder.send_current,
        .state = s_feeder.state,
        .in_position = s_feeder.settle_count == FEEDER_SETTLE_TICKS,
    };
}

static void feeder_ctrl(feeder_mode_t mode)
{
    if (!s_launcher_initialized) return;
    const feeder_feedback_t fb = feeder_feedback_update();
    const feeder_param_t p = launcher_debug.feeder.param;
    if (s_feeder.state == FEEDER_STATE_SPEED_TEST) feeder_stop();
    feeder_state_update(fb.valid && feeder_param_valid(&p) ? mode : FEEDER_STOP);
    if (s_feeder.state != FEEDER_STATE_STOP) feeder_control_execute(&p);
    feeder_monitor_update(&fb);
}

static bool friction_param_valid(const friction_param_t *p)
{
    return isfinite(p->speed_kp) && p->speed_kp > 0.0f &&
           isfinite(p->speed_ki) && p->speed_ki >= 0.0f &&
           isfinite(p->speed_max_iout) && p->speed_max_iout >= 0.0f &&
           isfinite(p->max_current) && p->max_current > 0.0f &&
           isfinite(p->max_speed) && p->max_speed > 0.0f;
}

static friction_monitor_t friction_wheel_update(friction_motor_t *wheel,const drv_motor_data_t *fb,
                                                const friction_param_t *p,float speed_rad_s, bool enabled)
{
    lib_pid_t *pid = &wheel->speed_loop;
    const float actual = lib_rpm_to_rad_s(fb->speed);
    const float ref = enabled ? lib_clamp(speed_rad_s, -p->max_speed, p->max_speed) : 0.0f;
    if (enabled) {
        pid->kp = p->speed_kp;
        pid->ki = p->speed_ki;
        pid->max_out = lib_clamp(p->max_current, 0.0f, DRV_MOTOR_M3508_CURRENT_MAX);
        pid->min_out = -pid->max_out;
        pid->max_iout = lib_clamp(p->speed_max_iout, 0.0f, pid->max_out);
        wheel->send_current = (int16_t)lib_pid_calc(pid, ref, actual, LAUNCHER_DT);
    } else {
        lib_pid_reset(pid);
        wheel->send_current = 0;
    }
    return (friction_monitor_t){
        .actual_speed = actual, .target_speed = ref,
        .feedback_current = fb->current, .output_current = wheel->send_current,
    };
}

static void friction_ctrl(float speed_rad_s)
{
    if (!s_launcher_initialized) return;
    const uint32_t irq = __get_PRIMASK();
    __disable_irq();
    const friction_feedback_t left = s_left.feedback;
    const friction_feedback_t right = s_right.feedback;
    __set_PRIMASK(irq);

    const friction_param_t left_param = launcher_debug.friction.left_param;
    const friction_param_t right_param = launcher_debug.friction.right_param;
    const bool enabled = left.valid && right.valid && isfinite(speed_rad_s) &&
                         speed_rad_s != 0.0f && friction_param_valid(&left_param) &&
                         friction_param_valid(&right_param);

    /* 镜像安装，反馈保留电机原始符号，左右积分独立。 */
    launcher_debug.friction.left_monitor =
        friction_wheel_update(&s_left, &left.motor, &left_param, speed_rad_s, enabled);
    launcher_debug.friction.right_monitor =
        friction_wheel_update(&s_right, &right.motor, &right_param, -speed_rad_s, enabled);
}

void launcher_ctrl(feeder_mode_t feeder_mode, float friction_speed_rad_s)
{
    feeder_ctrl(feeder_mode);
    friction_ctrl(friction_speed_rad_s);
}

#if ARMORED_FEEDER_TEST_ENABLE
void launcher_speed_test(float feeder_speed_rad_s, float friction_speed_rad_s)
{
    if (!s_launcher_initialized) return;
    friction_ctrl(friction_speed_rad_s);
    const feeder_feedback_t fb = feeder_feedback_update();
    const feeder_param_t p = launcher_debug.feeder.param;
    if (!fb.valid || !isfinite(feeder_speed_rad_s) || feeder_speed_rad_s == 0.0f ||
        !feeder_speed_param_valid(&p)) {
        feeder_stop();
    } else {
        /* 仅进入时清除原目标和积分，连续调速时保留 PI 状态。 */
        if (s_feeder.state != FEEDER_STATE_SPEED_TEST) feeder_stop();
        s_feeder.state = FEEDER_STATE_SPEED_TEST;
        s_feeder.target_angle = s_feeder.actual_angle;
        s_feeder.target_speed = lib_clamp(feeder_speed_rad_s, -p.max_speed, p.max_speed);
        feeder_speed_execute(&p);
    }
    feeder_monitor_update(&fb);
}
#endif

void launcher_frame_send_currents(void)
{
    uint8_t frame[8] = {0};
    drv_motor_set_dji(frame, FEEDER_SLOT, s_feeder.send_current);
    drv_motor_set_dji(frame, FRICTION_L_SLOT, s_left.send_current);
    drv_motor_set_dji(frame, FRICTION_R_SLOT, s_right.send_current);
    (void)bsp_can_tx(&hcan2, M3508_SEND_ID, frame);
}

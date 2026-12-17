/* 执行真实底盘源文件和真实 PID/数学/滤波库，CAN 与中断操作由主机桩替代。 */
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <string.h>
#include "../../Self_core/App/sentry/chassis/app_sentry_chassis.c"

static unsigned assertions;
static app_chassis_comm_rx_t test_rx;

uint32_t bsp_tim_get_tick_ms(void) { return 0U; }
#define NEAR(actual, expected, tolerance) do { \
    float a_ = (actual), e_ = (expected); ++assertions; \
    if (!isfinite(a_) || fabsf(a_ - e_) > (tolerance)) { \
        fprintf(stderr, "line %d: %s = %.9g; expected %.9g\n", \
                __LINE__, #actual, (double)a_, (double)e_); exit(1); \
    } \
} while (0)

uint8_t app_chassis_comm_read_rx(app_chassis_comm_rx_t *rx)
{ *rx = test_rx; return 1U; }
uint8_t app_chassis_comm_power_tx(int16_t power) { (void)power; return 0U; }
uint8_t app_chassis_comm_omega_tx(float omega) { (void)omega; return 0U; }

static void reset_state(void)
{
    memset(&s_motor_state, 0, sizeof(s_motor_state));
    memset(&s_motion_state, 0, sizeof(s_motion_state));
    memset(&s_chassis_state, 0, sizeof(s_chassis_state));
    memset(&test_rx, 0, sizeof(test_rx));
    test_rx.speed_is_valid = 1U;
    app_sentry_chassis_init();
}

static void test_speed_ramp(void)
{
    reset_state();
#if SENTRY_CHASSIS_RAMP_ENABLE
    s_motion_state.cmd_speed.vx_speed = SENTRY_CHASSIS_LINEAR_ACCEL_MM_S2;
    for (int n = 0; n < 1000; ++n) {
        chassis_ramp_update(0.001f);
        NEAR(s_motion_state.tar_speed.vx_speed, SENTRY_CHASSIS_LINEAR_ACCEL_MM_S2 * 0.001f * (float)(n + 1), 0.03f);
    }
    /* 到达目标不继续累加；普通回中制动平滑，换向经过零。 */
    chassis_ramp_update(0.001f);
    NEAR(s_motion_state.tar_speed.vx_speed, SENTRY_CHASSIS_LINEAR_ACCEL_MM_S2, 0.01f);
    s_motion_state.cmd_speed.vx_speed = 0.0f;
    for (int n = 0; n < 1000; ++n) chassis_ramp_update(0.001f);
    NEAR(s_motion_state.tar_speed.vx_speed, 0.0f, 0.01f);
    s_motion_state.tar_speed.vx_speed = SENTRY_CHASSIS_LINEAR_ACCEL_MM_S2;
    s_motion_state.cmd_speed.vx_speed = -SENTRY_CHASSIS_LINEAR_ACCEL_MM_S2;
    int brake_steps = (int)lroundf(1000.0f * SENTRY_CHASSIS_LINEAR_ACCEL_MM_S2
                                   / SENTRY_CHASSIS_LINEAR_DECEL_MM_S2);
    for (int n = 0; n < brake_steps; ++n) chassis_ramp_update(0.001f);
    NEAR(s_motion_state.tar_speed.vx_speed, 0.0f, 0.01f);
    for (int n = 0; n < 1000; ++n) chassis_ramp_update(0.001f);
    NEAR(s_motion_state.tar_speed.vx_speed, -SENTRY_CHASSIS_LINEAR_ACCEL_MM_S2, 0.01f);

    reset_state();
    s_motion_state.cmd_speed.vx_speed = SENTRY_CHASSIS_LINEAR_ACCEL_MM_S2;
    s_motion_state.cmd_speed.vy_speed = SENTRY_CHASSIS_LINEAR_ACCEL_MM_S2;
    s_motion_state.cmd_speed.vw_speed = 1.5f;
    for (int n = 0; n < 1000; ++n) chassis_ramp_update(0.001f);
    NEAR(s_motion_state.tar_speed.vx_speed, SENTRY_CHASSIS_LINEAR_ACCEL_MM_S2, 0.1f);
    NEAR(s_motion_state.tar_speed.vy_speed, SENTRY_CHASSIS_LINEAR_ACCEL_MM_S2, 0.1f);
    NEAR(s_motion_state.tar_speed.vw_speed, 1.5f, 0.0001f);

    /* 任意连续变向：每步平移向量长度和角速度增量均满足独立上限。 */
    reset_state();
    for (int n = 0; n < 5000; ++n) {
        app_sentry_chassis_speed_t previous = s_motion_state.tar_speed;
        s_motion_state.cmd_speed.vx_speed = 3000.0f * sinf(n * 0.17f);
        s_motion_state.cmd_speed.vy_speed = 3000.0f * cosf(n * 0.11f);
        s_motion_state.cmd_speed.vw_speed = 10.0f * sinf(n * 0.13f);
        chassis_ramp_update(0.001f);
        float dx = s_motion_state.tar_speed.vx_speed - previous.vx_speed;
        float dy = s_motion_state.tar_speed.vy_speed - previous.vy_speed;
        float step = sqrtf(dx * dx + dy * dy);
        if (!s_motion_state.planar_ramp.spin_bypass) NEAR(fminf(step, fmaxf(SENTRY_CHASSIS_LINEAR_ACCEL_MM_S2,
                              SENTRY_CHASSIS_LINEAR_DECEL_MM_S2) * 0.001f), step, 0.001f);
        float dw = fabsf(s_motion_state.tar_speed.vw_speed - previous.vw_speed);
        NEAR(fminf(dw, fmaxf(SENTRY_CHASSIS_ANGULAR_ACCEL_RAD_S2,
                            SENTRY_CHASSIS_ANGULAR_DECEL_RAD_S2) * 0.001f), dw, 0.00001f);
    }
#else
    s_motion_state.cmd_speed = (app_sentry_chassis_speed_t){ SENTRY_CHASSIS_LINEAR_ACCEL_MM_S2, -500.0f, 1.5f };
    chassis_ramp_update(0.001f);
    NEAR(s_motion_state.tar_speed.vx_speed, SENTRY_CHASSIS_LINEAR_ACCEL_MM_S2, 0.0f);
    NEAR(s_motion_state.tar_speed.vy_speed, -500.0f, 0.0f);
    NEAR(s_motion_state.tar_speed.vw_speed, 1.5f, 0.0f);
#endif
}

static void test_ramp_control_integration(void)
{
    reset_state();
    test_rx.speed.vx = 1000;
    app_sentry_chassis_ctrl();
    NEAR(s_motion_state.cmd_speed.vx_speed, 1000.0f, 0.0f);
#if SENTRY_CHASSIS_RAMP_ENABLE
    NEAR(s_motion_state.tar_speed.vx_speed, fminf(1000.0f, SENTRY_CHASSIS_LINEAR_ACCEL_MM_S2 * 0.001f), 0.0001f);
#else
    NEAR(s_motion_state.tar_speed.vx_speed, 1000.0f, 0.0f);
#endif
    /* 急停必须立刻清输出、清规划历史；解除后从零重新起步。 */
    test_rx.speed.vx = SENTRY_CHASSIS_ESTOP;
    app_sentry_chassis_ctrl();
    NEAR(s_motion_state.cmd_speed.vx_speed, 0.0f, 0.0f);
    NEAR(s_motion_state.tar_speed.vx_speed, 0.0f, 0.0f);
    NEAR(s_motion_state.tar_speed.vy_speed, 0.0f, 0.0f);
    NEAR(s_motion_state.tar_speed.vw_speed, 0.0f, 0.0f);
    for (int i = 0; i < 4; ++i) NEAR(s_motor_state.current[i], 0.0f, 0.0f);
    test_rx.speed.vx = 1000;
    app_sentry_chassis_ctrl();
#if SENTRY_CHASSIS_RAMP_ENABLE
    NEAR(s_motion_state.tar_speed.vx_speed, fminf(1000.0f, SENTRY_CHASSIS_LINEAR_ACCEL_MM_S2 * 0.001f), 0.0001f);
#endif
    app_sentry_chassis_init();
    NEAR(s_motion_state.tar_speed.vx_speed, 0.0f, 0.0f);
}

static void test_release_with_lagging_feedback(void)
{
#if SENTRY_CHASSIS_RAMP_ENABLE
    for (int measured_speed = 0; measured_speed <= 500; measured_speed += 500) {
        reset_state();
        s_motion_state.tar_speed.vx_speed = 3000.0f;
        int rpm = (int)lroundf((float)measured_speed * 60.0f * DRV_MOTOR_M3508_REDUCTION
                              / (2.0f * LIB_PI * SENTRY_WHEEL_RADIUS));
        s_motor_state.rx[M_DRIVE_L].speed = -rpm;
        s_motor_state.rx[M_DRIVE_R].speed = rpm;
        s_motor_state.rx[M_STEER_L].angle = (SENTRY_SWERVE_0_OFFSET + 8192 - 1024) % 8192;
        s_motor_state.rx[M_STEER_R].angle = (SENTRY_SWERVE_1_OFFSET + 1024) % 8192;
        /* 遥控回中，而规划速度高于实测速度；首周期不应继续加速。 */
        app_sentry_chassis_ctrl();
        if (measured_speed == 0) {
            NEAR(s_motion_state.tar_speed.vx_speed, 0.0f, 0.001f);
            NEAR(s_motor_state.current[M_DRIVE_L], 0, 0);
            NEAR(s_motor_state.current[M_DRIVE_R], 0, 0);
        } else {
            NEAR(s_motion_state.tar_speed.vx_speed < s_motion_state.cur_speed.vx_speed, 1, 0);
            NEAR(s_motor_state.current[M_DRIVE_L] > 0, 1, 0);
            NEAR(s_motor_state.current[M_DRIVE_R] < 0, 1, 0);
        }
    }
#endif
}

static void test_rotation_deadband(void)
{
    const int16_t samples[] = {0, 121, -121, 136, -136, 200, -200, 201, -201, 6864, -8212};
    for (unsigned i = 0; i < sizeof(samples) / sizeof(samples[0]); ++i) {
        reset_state();
        test_rx.speed.vx = 75;
        test_rx.speed.vy = -20;
        test_rx.speed.vz = samples[i];
        app_sentry_chassis_ctrl();
        float expected = abs(samples[i]) <= 200 ? 0.0f : samples[i] * 0.001f;
        NEAR(s_motion_state.cmd_speed.vw_speed, expected, 0.00001f);
        NEAR(s_motion_state.cmd_speed.vx_speed, 75, 0);
        NEAR(s_motion_state.cmd_speed.vy_speed, -20, 0);
    }
    reset_state();
    test_rx.speed.vz = 6864;
    for (int i = 0; i < 400; ++i) app_sentry_chassis_ctrl();
    test_rx.speed.vz = 121;
    for (int i = 0; i < 11000; ++i) app_sentry_chassis_ctrl();
    NEAR(s_motion_state.tar_speed.vw_speed, 0, 0);
    NEAR(s_motion_state.planar_ramp.spin_bypass, 0, 0);
    NEAR(s_motion_state.wheel_tar[0].drive_speed, 0, 0);
    NEAR(s_motion_state.wheel_tar[1].drive_speed, 0, 0);
}

static void test_swerve_geometry(void)
{
    reset_state();
    /* 460 mm 轴距：原地转动 4 rad/s 时，两侧切向线速度均为 920 mm/s。 */
    for (int sign = -1; sign <= 1; sign += 2) {
        app_sentry_chassis_speed_t spin = {0.0f, 0.0f, sign * 4.0f};
        inverse_kinematics(&spin);
        for (int i = 0; i < 2; ++i) {
            float speed = s_motion_state.wheel_tar[i].drive_speed;
            float angle = s_motion_state.wheel_tar[i].steer_angle;
            float vx = (i == 0 ? -1.0f : 1.0f) * sign * 920.0f / sqrtf(2.0f);
            NEAR(speed * cosf(angle), vx, 0.01f);
            NEAR(speed * sinf(angle), -vx, 0.01f);
            s_motion_state.wheel_cur[i].steer_angle = angle;
            float rpm = lib_motor_mm_s_to_rpm(speed, SENTRY_WHEEL_RADIUS, DRV_MOTOR_M3508_REDUCTION);
            s_motor_state.feedback[s_drive_index[i]].speed = (int16_t)lroundf(rpm * s_drive_direction[i]);
        }
        forward_kinematics();
        NEAR(s_motion_state.cur_speed.vw_speed, spin.vw_speed, 0.001f);
        NEAR(s_motion_state.cur_speed.vx_speed, 0, 0.01f);
        NEAR(s_motion_state.cur_speed.vy_speed, 0, 0.01f);
    }
    app_sentry_chassis_speed_t translation = {600.0f, 800.0f, 0.0f};
    inverse_kinematics(&translation);
    for (int i = 0; i < 2; ++i) {
        float speed = s_motion_state.wheel_tar[i].drive_speed;
        float angle = s_motion_state.wheel_tar[i].steer_angle;
        NEAR(speed * cosf(angle), 600, 0.01f);
        NEAR(speed * sinf(angle), 800, 0.01f);
    }
}

int main(void)
{
    test_swerve_geometry();
    test_rotation_deadband();
    test_speed_ramp();
    test_ramp_control_integration();
    test_release_with_lagging_feedback();
    printf("PASS: %u assertions (ramp=%d)\n", assertions, SENTRY_CHASSIS_RAMP_ENABLE);
    return 0;
}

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

static void test_release_angles(void)
{
#if SENTRY_CHASSIS_RAMP_ENABLE
    const float limit[] = {5000,4500,4000,3500,3200,3600,5000};
    reset_state();
    for (int deg=-180;deg<180;++deg) {
        float angle=(deg+45)*LIB_PI/180.0f;
        float x=1200*cosf(angle), y=1200*sinf(angle);
        int acute=abs(deg);
        if (acute>90) acute=180-acute;
        int k=acute/15;
        float expected=limit[k];
        if(k<6) expected+=(limit[k+1]-limit[k])*(acute%15)/15.0f;
        NEAR(release_decel(x,y),expected,.01f);
        s_motion_state.tar_speed=(app_sentry_chassis_speed_t){x,y,0};
        chassis_ramp_update(.001f);
        NEAR(s_motion_state.tar_speed.vx_speed,x*(1-expected/1200000.0f),.001f);
        NEAR(s_motion_state.tar_speed.vy_speed,y*(1-expected/1200000.0f),.001f);
        for(int n=1;n<380;++n) chassis_ramp_update(.001f);
        NEAR(s_motion_state.tar_speed.vx_speed,0,0);
        NEAR(s_motion_state.tar_speed.vy_speed,0,0);
    }
    /* A nonzero, falling upstream command must use the same curve as release. */
    for (int deg=-180;deg<180;++deg) {
        float angle=(deg+45)*LIB_PI/180.f;
        float x=2000*cosf(angle), y=2000*sinf(angle);
        float step=release_decel(x,y)*.001f;
        s_motion_state.tar_speed=(app_sentry_chassis_speed_t){x,y,0};
        s_motion_state.cmd_speed=(app_sentry_chassis_speed_t){.95f*x,.95f*y,0};
        chassis_ramp_update(.001f);
        NEAR(s_motion_state.tar_speed.vx_speed,x*(1-step/2000),.001f);
        NEAR(s_motion_state.tar_speed.vy_speed,y*(1-step/2000),.001f);
    }
    /* 60 degrees, 5 ms command frames with a 12 m/s^2 upstream ramp. */
    for (int sign=-1;sign<=1;sign+=2) {
        float x=sign*cosf(105*LIB_PI/180), y=sign*sinf(105*LIB_PI/180);
        s_motion_state.tar_speed=(app_sentry_chassis_speed_t){2000*x,2000*y,0};
        for(int ms=1;ms<=626;++ms) {
            float cmd=fmaxf(0,2000-60*((ms+4)/5));
            s_motion_state.cmd_speed=(app_sentry_chassis_speed_t){cmd*x,cmd*y,0};
            chassis_ramp_update(.001f);
            float speed=fmaxf(0,2000-3.2f*ms);
            NEAR(s_motion_state.tar_speed.vx_speed,speed*x,.05f);
            NEAR(s_motion_state.tar_speed.vy_speed,speed*y,.05f);
        }
    }
    s_motion_state.tar_speed=(app_sentry_chassis_speed_t){1000,0,0};
    s_motion_state.cmd_speed=(app_sentry_chassis_speed_t){200,0,0};
    chassis_ramp_update(.001f);
    NEAR(s_motion_state.tar_speed.vx_speed,996.5f,.001f);
    s_motion_state.cmd_speed=(app_sentry_chassis_speed_t){995,1,0};
    chassis_ramp_update(.001f);
    NEAR(s_motion_state.tar_speed.vx_speed,995,0);
    NEAR(s_motion_state.tar_speed.vy_speed,1,0);
    /* Only a large reverse command switches to adaptive braking here. */
    s_motion_state.tar_speed=(app_sentry_chassis_speed_t){1000,0,0};
    s_motion_state.cmd_speed=(app_sentry_chassis_speed_t){0,500,0};
    chassis_ramp_update(.001f);
    NEAR(s_motion_state.tar_speed.vx_speed,1000-5*1000/sqrtf(1250000),.001f);
    s_motion_state.tar_speed=(app_sentry_chassis_speed_t){1000,0,0};
    s_motion_state.cmd_speed=(app_sentry_chassis_speed_t){-200,0,0};
    chassis_ramp_update(.001f);
    NEAR(s_motion_state.tar_speed.vx_speed,996.5f,.001f);
    s_motion_state.cmd_speed.vx_speed=0;
    s_motion_state.tar_speed.vw_speed=.1f;
    chassis_ramp_update(.001f);
    NEAR(s_motion_state.tar_speed.vx_speed,991.5f,.001f);
    s_motion_state.cmd_speed.vw_speed=2;
    chassis_ramp_update(.001f);
    NEAR(s_motion_state.tar_speed.vx_speed,0,0);
    puts("PASS: release deceleration 360 directions, coast-down and spin");
#endif
}

static void test_turn_limit(void)
{
#if SENTRY_CHASSIS_RAMP_ENABLE
    const float dt=.001f;
    reset_state();
    NEAR(chassis_turn_limit_enable,1,0);
    for(int deg=0;deg<=135;++deg) {
        float angle=deg*LIB_PI/180;
        s_turn_cap_mm_s=0;
        float scale=turn_target_scale(3000*3000,2400*2400,3000*2400*cosf(angle),dt);
        NEAR(scale>=.6666f && scale<=1,1,0);
        if(deg<=15) NEAR(scale,1,.001f);
        if(deg>=30) NEAR(scale,2.f/3,.001f);
    }
    reset_state();
    NEAR(turn_target_scale(3000*3000,1000*1000,0,dt),1,0);
    NEAR(turn_target_scale(1800*1800,2500*2500,0,dt),1,0);
    NEAR(turn_target_scale(3000*3000,2500*2500,0,dt),2.f/3,.0001f);
    NEAR(turn_target_scale(3000*3000,2500*2500,7500000,dt),2001.5f/3000,.0001f);

    /* Cross both axes, then hold the new heading through full recovery. */
    for (int sign=-1;sign<=1;sign+=2) {
        reset_state();
        s_motion_state.tar_speed.vx_speed=3000;
        s_motion_state.cmd_speed.vy_speed=sign*3000;
        for(int n=0;n<2200;++n) {
            float x=s_motion_state.tar_speed.vx_speed,y=s_motion_state.tar_speed.vy_speed;
            chassis_ramp_update(dt);
            float nx=s_motion_state.tar_speed.vx_speed,ny=s_motion_state.tar_speed.vy_speed;
            NEAR(hypotf(nx-x,ny-y)<=6.001f,1,0);
            NEAR(nx>=0 && ny*sign>=0 && ny*sign<=3000,1,0);
            NEAR(s_motion_state.cmd_speed.vy_speed,sign*3000,0);
            if(n==449) NEAR(ny*sign>nx,1,0); /* More than halfway turned by 450 ms. */
            if(n==1149) NEAR(ny*sign>2850,1,0);
            NEAR(s_reversal_braking,0,0);
            if(!n) {
                NEAR(s_turn_cap_mm_s,2000,.001f);
                NEAR(ny/(3000-nx),sign*2.f/3,.001f);
            }
        }
        NEAR(s_motion_state.tar_speed.vy_speed,sign*3000,0);
        NEAR(s_motion_state.tar_speed.vx_speed,0,0);
        NEAR(s_turn_cap_mm_s,0,0);
    }
    /* Repeated turns must re-arm the cap even midway through its recovery. */
    for(int n=0;n<8;++n) {
        float x=s_motion_state.tar_speed.vx_speed,y=s_motion_state.tar_speed.vy_speed;
        float v=hypotf(x,y);
        s_motion_state.cmd_speed=(app_sentry_chassis_speed_t){-3000*y/v,3000*x/v,0};
        chassis_ramp_update(dt);
        NEAR(s_turn_cap_mm_s,2000,.01f);
        for(int j=1;j<650;++j) chassis_ramp_update(dt);
        NEAR(s_turn_cap_mm_s>2000 && s_turn_cap_mm_s<3000,1,0);
    }
    const app_sentry_chassis_speed_t exits[]={{0,0,0},{-3000,0,0},{0,3000,2},{0,3000,0}};
    for(unsigned i=0;i<4;++i) {
        reset_state();
        s_motion_state.tar_speed.vx_speed=2500;
        s_motion_state.cmd_speed.vy_speed=3000;
        chassis_ramp_update(dt);
        NEAR(s_turn_cap_mm_s,2000,.001f);
        if(i==3) chassis_turn_limit_enable=0;
        s_motion_state.cmd_speed=exits[i];
        chassis_ramp_update(dt);
        NEAR(s_turn_cap_mm_s,0,0);
        if(i==1) NEAR(s_reversal_braking,1,0);
        if(i==2) NEAR(s_motion_state.tar_speed.vy_speed,3000,0);
        chassis_turn_limit_enable=1;
    }
    s_turn_cap_mm_s=2000;
    test_rx.speed.vx=SENTRY_CHASSIS_ESTOP;
    app_sentry_chassis_ctrl();
    NEAR(s_turn_cap_mm_s,0,0);
    NEAR(s_motion_state.tar_speed.vy_speed,0,0);
    puts("PASS: adaptive high-speed turn, slew, recovery, reversal, bypass, override and ESTOP");
#endif
}
static void test_reversal(void)
{
#if SENTRY_CHASSIS_RAMP_ENABLE
    for (int deg=0;deg<360;++deg) {
        reset_state();
        float a=deg*LIB_PI/180, x=cosf(a), y=sinf(a);
        s_motion_state.tar_speed=(app_sentry_chassis_speed_t){2500*x,2500*y,0};
        s_motion_state.cmd_speed=(app_sentry_chassis_speed_t){-2900*x-400*y,-2900*y+400*x,0};
        float last=2500, step=release_decel(x,y)*.001f;
        for (int n=0;n<800 && last>0;++n) {
            chassis_ramp_update(.001f);
            float vx=s_motion_state.tar_speed.vx_speed, vy=s_motion_state.tar_speed.vy_speed;
            NEAR(vx*y-vy*x,0,.02f);
            NEAR(vx*x+vy*y,fmaxf(0,last-step),.002f);
            last=hypotf(vx,vy);
        }
        NEAR(last,0,0);
        NEAR(s_reversal_braking,0,0);
        s_motion_state.cmd_speed=(app_sentry_chassis_speed_t){0,1000,0};
        chassis_ramp_update(.001f);
        NEAR(s_motion_state.tar_speed.vy_speed,3,.001f);
    }
    reset_state();
    s_motion_state.tar_speed.vx_speed=1000;
    s_motion_state.cmd_speed=(app_sentry_chassis_speed_t){-1000,1000,0};
    chassis_ramp_update(.001f);
    NEAR(s_reversal_braking,1,0);
    s_motion_state.cmd_speed.vy_speed=1500;
    chassis_ramp_update(.001f);
    NEAR(s_motion_state.tar_speed.vy_speed,0,0);
    s_motion_state.cmd_speed.vx_speed=0;
    chassis_ramp_update(.001f);
    NEAR(s_reversal_braking,0,0);
    NEAR(s_motion_state.tar_speed.vy_speed>0,1,0);
    s_motion_state.cmd_speed=(app_sentry_chassis_speed_t){-1000,0,0};
    chassis_ramp_update(.001f);
    NEAR(s_reversal_braking,1,0);
    test_rx.speed.vx=SENTRY_CHASSIS_ESTOP;
    app_sentry_chassis_ctrl();
    NEAR(s_reversal_braking,0,0);
    NEAR(s_motion_state.tar_speed.vx_speed,0,0);
    puts("PASS: adaptive reversal 360 directions, zero crossing, cancellation and ESTOP");
#endif
}
static void test_launch_accel(void)
{
#if SENTRY_CHASSIS_RAMP_ENABLE
    reset_state();
    NEAR(launch_accel(1,0,0),3000,.01f);
    NEAR(launch_accel(1,1,299*299),6000,.01f);
    NEAR(launch_accel(1,0,300*300),3000,.01f);
    NEAR(launch_accel(1,1,1800*1800),3250,.01f);
    NEAR(launch_accel(1,1,2100*2100),4750,.01f);
    NEAR(launch_accel(1,1,2400*2400),6000,.01f);
    NEAR(s_launch_min_accel,0,0);
    s_motion_state.cmd_speed = (app_sentry_chassis_speed_t){3000,0,0};
    for (int i=0;i<200;++i) chassis_ramp_update(.001f);
    s_motion_state.cmd_speed.vy_speed = 3000;
    chassis_ramp_update(.001f);
    NEAR(hypotf(s_motion_state.tar_speed.vx_speed-600,s_motion_state.tar_speed.vy_speed),3.25f,.001f);
    const app_sentry_chassis_speed_t exits[] = {
        {500,0,0}, {-3000,0,0}, {0,3000,0}, {3000,0,2}, {601,0,0}
    };
    for (unsigned n=0;n<sizeof(exits)/sizeof(exits[0]);++n) {
        reset_state();
        s_motion_state.tar_speed = (app_sentry_chassis_speed_t){600,0,0};
        s_motion_state.cmd_speed = exits[n];
        s_launch_min_accel = 3000;
        chassis_ramp_update(.001f);
        NEAR(s_launch_min_accel,0,0);
    }
    puts("PASS: adaptive launch cap, recovery and exits");
#endif
}
static void test_speed_ramp(void)
{
    reset_state();
#if SENTRY_CHASSIS_RAMP_ENABLE
    for (int deg = 0; deg < 360; ++deg) {
        float angle = deg * LIB_PI / 180.0f;
        float x = cosf(angle), y = sinf(angle);
        float sine = sinf(2.0f * (angle - LIB_PI/4.0f));
        float step = 6.0f - 3.0f*sine*sine;
        reset_state();
        s_motion_state.cmd_speed = (app_sentry_chassis_speed_t){2000*x,2000*y,0};
        for (int n = 1; n <= 100; ++n) {
            chassis_ramp_update(.001f);
            NEAR(s_motion_state.tar_speed.vx_speed,n*step*x,.01f);
            NEAR(s_motion_state.tar_speed.vy_speed,n*step*y,.01f);
        }
    }
    puts("PASS: adaptive translation acceleration 360 directions");
    reset_state();
    s_motion_state.cmd_speed.vx_speed = SENTRY_CHASSIS_LINEAR_ACCEL_MM_S2;
    for (int n = 0; n < 2000; ++n) {
        chassis_ramp_update(0.001f);
        NEAR(s_motion_state.tar_speed.vx_speed, 3.0f * (float)(n + 1), 0.03f);
    }
    /* 到达目标不继续累加；普通回中制动平滑，换向经过零。 */
    chassis_ramp_update(0.001f);
    NEAR(s_motion_state.tar_speed.vx_speed, SENTRY_CHASSIS_LINEAR_ACCEL_MM_S2, 0.01f);
    s_motion_state.cmd_speed.vx_speed = 0.0f;
    /* Body X is 45 degrees to the line joining the modules. */
    int release_steps = (int)ceilf(SENTRY_CHASSIS_LINEAR_ACCEL_MM_S2 / 3.5f);
    for (int n = 1; n < release_steps; ++n) chassis_ramp_update(0.001f);
    NEAR(s_motion_state.tar_speed.vx_speed,
         SENTRY_CHASSIS_LINEAR_ACCEL_MM_S2 - 3.5f*(release_steps-1), 0.05f);
    chassis_ramp_update(0.001f);
    NEAR(s_motion_state.tar_speed.vx_speed, 0.0f, 0.0f);

    s_motion_state.tar_speed.vx_speed = SENTRY_CHASSIS_LINEAR_ACCEL_MM_S2;
    s_motion_state.cmd_speed.vx_speed = -SENTRY_CHASSIS_LINEAR_ACCEL_MM_S2;
    for (int n = 0; n < release_steps; ++n) chassis_ramp_update(0.001f);
    NEAR(s_motion_state.tar_speed.vx_speed, 0.0f, 0.01f);
    for (int n = 0; n < 2000; ++n) chassis_ramp_update(0.001f);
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
    NEAR(s_motion_state.tar_speed.vx_speed, 3.0f, 0.0001f);
#else
    NEAR(s_motion_state.tar_speed.vx_speed, 1000.0f, 0.0f);
#endif
    /* 急停必须立刻清输出、清规划历史；解除后从零重新起步。 */
    test_rx.speed.vx = SENTRY_CHASSIS_ESTOP;
    app_sentry_chassis_ctrl();
    NEAR(s_launch_min_accel,0,0);
    NEAR(s_motion_state.cmd_speed.vx_speed, 0.0f, 0.0f);
    NEAR(s_motion_state.tar_speed.vx_speed, 0.0f, 0.0f);
    NEAR(s_motion_state.tar_speed.vy_speed, 0.0f, 0.0f);
    NEAR(s_motion_state.tar_speed.vw_speed, 0.0f, 0.0f);
    for (int i = 0; i < 4; ++i) NEAR(s_motor_state.current[i], 0.0f, 0.0f);
    test_rx.speed.vx = 1000;
    app_sentry_chassis_ctrl();
#if SENTRY_CHASSIS_RAMP_ENABLE
    NEAR(s_motion_state.tar_speed.vx_speed, 3.0f, 0.0001f);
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

static void test_steering_trim(void)
{
    reset_state();
    test_rx.speed.vx = SENTRY_CHASSIS_ESTOP;
    uint8_t data[8] = {0};
    on_motor_feedback(SENTRY_CAN_CHASSIS_DRIVE_R, data, 8);
    on_motor_feedback(SENTRY_CAN_CHASSIS_DRIVE_L, data, 8);
    on_motor_feedback(SENTRY_CAN_CHASSIS_STEER_R, data, 8);
    for (int i=0;i<301;++i) app_sentry_chassis_ctrl();
    NEAR(chassis_trim_ready,0,0);
    on_motor_feedback(SENTRY_CAN_CHASSIS_STEER_L, data, 8);
    s_motor_state.rx[M_DRIVE_L].speed = -50;
    for (int i=0;i<301;++i) app_sentry_chassis_ctrl();
    NEAR(chassis_trim_ready,0,0);
    s_motor_state.rx[M_DRIVE_L].speed = 0;
    s_motor_state.rx[M_STEER_L].angle = SENTRY_SWERVE_0_OFFSET;
    s_motor_state.rx[M_STEER_R].angle = SENTRY_SWERVE_1_OFFSET;
    chassis_steer_zero_trim_l_deg = -0.75f;
    chassis_steer_zero_trim_r_deg = 0.75f;
    chassis_trim_apply = 1;
    app_sentry_chassis_ctrl();
    NEAR(chassis_trim_status,2,0);
    for (int i=0;i<299;++i) app_sentry_chassis_ctrl();
    NEAR(chassis_trim_ready,1,0);
    NEAR(chassis_trim_active_l_deg,-1.85f,0.0001f);
    NEAR(chassis_trim_active_r_deg,1.85f,0.0001f);
    chassis_trim_apply = 1;
    app_sentry_chassis_ctrl();
    NEAR(chassis_trim_status,1,0);
    NEAR(chassis_trim_apply,0,0);
    for (int i=0;i<4;++i) NEAR(s_motor_state.current[i],0,0);
    chassis_steer_zero_trim_l_deg = NAN;
    chassis_trim_apply = 1;
    app_sentry_chassis_ctrl();
    NEAR(chassis_trim_status,3,0);
    chassis_steer_zero_trim_l_deg = 2.1f;
    chassis_trim_apply = 1;
    app_sentry_chassis_ctrl();
    NEAR(chassis_trim_status,3,0);
    chassis_steer_zero_trim_l_deg = chassis_steer_zero_trim_r_deg = 0;
    test_rx.speed.vx = 300;
    chassis_trim_apply = 1;
    app_sentry_chassis_ctrl();
    NEAR(chassis_trim_status,2,0);
    NEAR(s_motion_state.wheel_cur[0].steer_angle,44.25f*LIB_PI/180,0.00001f);
    NEAR(s_motion_state.wheel_cur[1].steer_angle,-44.25f*LIB_PI/180,0.00001f);
    test_rx.speed.vx = SENTRY_CHASSIS_ESTOP;
    s_motor_rx_ms[0] = UINT32_MAX - 20U;
    for (int i=0;i<301;++i) app_sentry_chassis_ctrl();
    NEAR(chassis_trim_ready,0,0);
    s_motor_rx_ms[0] = 0U;
    for (int i=0;i<300;++i) app_sentry_chassis_ctrl();
    chassis_trim_apply = 1;
    app_sentry_chassis_ctrl();
    NEAR(chassis_trim_active_l_deg,0,0);
    NEAR(chassis_trim_active_r_deg,0,0);
    puts("PASS: steering trim interlock, paired angles, bounds and rollback");
}

static void test_drive_integral_release(void)
{
    reset_state();
    uint32_t stamp[MOTOR_COUNT] = {0};
    s_model_motor_seen_snapshot = (1U << M_DRIVE_L) | (1U << M_DRIVE_R);
    lib_pid_t *left = &s_control_state.drive[0], *right = &s_control_state.drive[1];
    left->integral = 999.0f / left->ki;
    right->integral = -659.0f / right->ki;
    wheel_control();
    NEAR(s_motor_state.current[M_DRIVE_L],999,0);
    NEAR(s_motor_state.current[M_DRIVE_R],-659,0);
    /* One fast wheel, a nonzero ramp target, spin, new stick input or stale feedback
       must leave BOTH integrators alone. */
    s_motion_state.wheel_cur[1].drive_speed = -81;
    drive_integral_release(0,stamp);
    s_motion_state.wheel_cur[1].drive_speed = 0;
    s_motion_state.wheel_tar[0].drive_speed = 10;
    drive_integral_release(0,stamp);
    s_motion_state.wheel_tar[0].drive_speed = 0;
    s_motion_state.cmd_speed.vw_speed = -1;
    drive_integral_release(0,stamp);
    s_motion_state.cmd_speed.vw_speed = 0;
    s_motion_state.cmd_speed.vy_speed = 1;
    drive_integral_release(0,stamp);
    s_motion_state.cmd_speed.vy_speed = 0;
    drive_integral_release(11,stamp);
    NEAR(left->integral,999.0f/40,.0001f);
    NEAR(right->integral,-659.0f/40,.0001f);

    /* Run through the real control loop with a static feedback snapshot. */
    s_model_motor_seen_mask = (1U << MOTOR_COUNT) - 1U;
    for (int i=0; i<MOTOR_COUNT; ++i) s_motor_rx_ms[i]=bsp_tim_get_tick_ms();
    test_rx.speed_rx_tick_ms=bsp_tim_get_tick_ms();
    for (int n=1;n<=110;++n) {
        app_sentry_chassis_ctrl();
        NEAR(left->out, fmaxf(999-40*n,0),.01f);
        NEAR(right->out, fminf(-659+40*n,0),.01f);
    }
    NEAR(left->integral,0,0);
    NEAR(right->integral,0,0);
    NEAR(s_motor_state.current[M_DRIVE_L],0,0);
    NEAR(s_motor_state.current[M_DRIVE_R],0,0);
    left->integral=100;
    right->integral=-100;
    for(int n=0;n<100;++n) app_sentry_chassis_ctrl();
    NEAR(left->out,0,.01f);
    NEAR(right->out,0,.01f);
    s_motor_state.rx[M_DRIVE_R].speed=25;
    app_sentry_chassis_ctrl();
    NEAR(right->out<0,1,0);
    s_motor_state.rx[M_DRIVE_R].speed=0;
    test_rx.speed.vx=500;
    app_sentry_chassis_ctrl();
    NEAR(fabsf(right->out)>1,1,0);
    test_rx.speed.vx=SENTRY_CHASSIS_ESTOP;
    app_sentry_chassis_ctrl();
    NEAR(right->integral,0,0);
    NEAR(left->integral,0,0);
    puts("PASS: drive integral release, braking, restart and emergency stop");
}

static void test_steer_response(void)
{
    reset_state();
    const float deg = LIB_PI / 180.0f;
    /* Cross the wrap in opposite directions, 5 degrees each. */
    s_motion_state.wheel_cur[0].steer_angle = 178.0f * deg;
    s_motion_state.wheel_tar[0].steer_angle = -177.0f * deg;
    s_motion_state.wheel_cur[1].steer_angle = -178.0f * deg;
    s_motion_state.wheel_tar[1].steer_angle = 177.0f * deg;
    wheel_control();
    NEAR(s_motor_state.current[M_STEER_L], 2181, 1);
    NEAR(s_motor_state.current[M_STEER_R], -2181, 1);
    s_motion_state.wheel_tar[0].steer_angle = -122.0f * deg;
    s_motion_state.wheel_tar[1].steer_angle = 122.0f * deg;
    wheel_control();
    NEAR(s_motor_state.current[M_STEER_L], DRV_MOTOR_GM6020_CURRENT_MAX, 0);
    NEAR(s_motor_state.current[M_STEER_R], DRV_MOTOR_GM6020_CURRENT_MIN, 0);
    test_rx.speed.vx = SENTRY_CHASSIS_ESTOP;
    app_sentry_chassis_ctrl();
    NEAR(s_motor_state.current[M_STEER_L], 0, 0);
    NEAR(s_motor_state.current[M_STEER_R], 0, 0);
    NEAR(s_control_state.steer[0].integral, 0, 0);
    NEAR(s_control_state.steer[1].integral, 0, 0);
}

int main(void)
{
    reset_state();
    s_motor_state.rx[M_STEER_L].angle = SENTRY_SWERVE_0_OFFSET;
    s_motor_state.rx[M_STEER_R].angle = SENTRY_SWERVE_1_OFFSET;
    app_sentry_chassis_ctrl();
    NEAR(chassis_trim_active_l_deg,-1.85f,0.0001f);
    NEAR(chassis_trim_active_r_deg,1.85f,0.0001f);
    NEAR(s_motion_state.wheel_cur[0].steer_angle,43.15f*LIB_PI/180,0.00001f);
    NEAR(s_motion_state.wheel_cur[1].steer_angle,-43.15f*LIB_PI/180,0.00001f);
    test_drive_integral_release();
    test_steer_response();
    test_steering_trim();
    test_swerve_geometry();
    test_rotation_deadband();
    test_release_angles();
    test_turn_limit();
    test_reversal();
    test_launch_accel();
    test_speed_ramp();
    test_ramp_control_integration();
    test_release_with_lagging_feedback();
    printf("PASS: %u assertions (ramp=%d)\n", assertions, SENTRY_CHASSIS_RAMP_ENABLE);
    return 0;
}

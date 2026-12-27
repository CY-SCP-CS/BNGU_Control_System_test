/* TEMP_CHASSIS_VOFA: remove this test with the temporary telemetry. */
#define main chassis_regression_main
#include "test_chassis_pr15.c"
#undef main

drv_imu_t app_chassis_imu;
static unsigned imu_starts;
static uint8_t imu_online = 1U;
uint8_t drv_imu_port_async_start(void)
{
    ++imu_starts;
    return 1U;
}
uint8_t drv_imu_port_snapshot_update(drv_imu_t *imu)
{
    (void)imu;
    return imu_online;
}
uint8_t drv_imu_port_is_online(uint32_t timeout_ms)
{
    NEAR(timeout_ms, 5, 0);
    return imu_online;
}
void drv_imu_data_convert(drv_imu_t *imu)
{
    imu->gyro.z = imu->gyro_raw.z * imu->gyro_lsb_to_radps;
}
void drv_imu_get_body_gyro(const drv_imu_t *imu, drv_imu_real_t *out)
{
    out->z = imu->gyro.z - imu->gyro_offset.z;
}

void drv_imu_get_body_acc(const drv_imu_t *imu, drv_imu_real_t *out)
{
    *out = imu->acc;
}
static unsigned debug_frame_count;
static size_t debug_channel_count;
static float debug_frame[DRV_VOFA_MAX_CHANNEL_COUNT];
static drv_vofa_status_t debug_tx_status;

drv_vofa_status_t drv_vofa_port_send_n(const float *data, size_t count)
{
    NEAR(count <= 10U, 1, 0); ++debug_frame_count;
    debug_channel_count = count;
    memcpy(debug_frame, data, count * sizeof(*data));
    return debug_tx_status;
}

static void test_shadow_isolation(void)
{
    chassis_yaw_enable = 0U;
    int16_t baseline[600][4];
    float arm = SENTRY_WHEEL_HALF_TRACK;
    for (int p=0; p<2; ++p) {
        memset(&s_motor_state, 0, sizeof(s_motor_state));
        memset(&s_motion_state, 0, sizeof(s_motion_state));
        memset(&test_rx, 0, sizeof(test_rx));
        app_sentry_chassis_init();
        chassis_vofa_mode = 5U;
        s_motor_state.rx[M_STEER_L].angle = SENTRY_SWERVE_0_OFFSET - 1024;
        s_motor_state.rx[M_STEER_R].angle = SENTRY_SWERVE_1_OFFSET + 1024;
        app_chassis_imu.gyro_lsb_to_radps = 0.01f;
        app_chassis_imu.gyro_offset.z = 0;
        for (int n=0; n<600; ++n) {
            test_rx.speed.vx = n<240 ? 600 : n<500 ? -600 : SENTRY_CHASSIS_ESTOP;
            test_rx.speed.vz = n>=490 ? 1000 : 0;
            imu_online = n<400 || n>=430;
            app_chassis_imu.gyro_raw.z = p ? (n<240 ? 60 : -60) : 0;
            app_sentry_chassis_ctrl();
            for (int m=0; m<4; ++m) {
                if (!p) baseline[n][m] = s_motor_state.current[m];
                else NEAR(s_motor_state.current[m], baseline[n][m], 0);
            }
            if (p && n==199) {
                NEAR(debug_frame[4], -30.0f / 230.0f, 0.0001f);
                NEAR(debug_frame[5]>0 && debug_frame[6]<0,1,0);
                NEAR(debug_frame[7]<2.87f,1,0);
            }
#if SENTRY_CHASSIS_RAMP_ENABLE
            if (p && n==399) NEAR(debug_frame[4],0,0); /* 40 mm/s, below yaw cutoff */
#endif
            if (p && n==479) {
                NEAR(s_motion_state.tar_speed.vx_speed< -120.0f,1,0);
                NEAR(debug_frame[4]>0,1,0);
            }
            if ((n>=400 && n<430) || n>=490) NEAR(s_preview.omega,0,0);
        }
    }
    for (int deg=-180; deg<180; ++deg) {
        float a = deg * LIB_PI / 180.0f;
        for (int v=0; v<=3000; v+=100) {
            float vx=v*cosf(a), vy=v*sinf(a);
            yaw_shadow_t y=yaw_preview(0.25f,vx,vy,-1.2f,v,-v,0,0,0,arm,arm);
            NEAR(y.omega>=0 && y.omega<=0.25f,1,0);
            NEAR(y.drive[0]>=0 && y.drive[1]<=0,1,0);
            for (int m=0; m<2; ++m) {
                float w=m ? -y.omega : y.omega;
                NEAR(fabsf(y.angle_delta[m])<0.0501f,1,0);
                NEAR(fabsf(y.drive[m])*cosf(a+y.angle_delta[m]),vx-w*arm,0.002f);
                NEAR(fabsf(y.drive[m])*sinf(a+y.angle_delta[m]),vy+w*arm,0.002f);
            }
        }
    }
    NEAR(yaw_preview(.2f,500,0,NAN,500,500,0,0,0,arm,arm).omega,0,0);
    NEAR(yaw_preview(.2f,500,0,-1,500,500,1.5f,0,0,arm,arm).omega,0,0);
    NEAR(yaw_preview(.2f,0,0,-1,0,0,0,0,0,arm,arm).omega,0,0);
    puts("PASS: shadow isolation, reverse, offline, spin, stop and 360-direction sweep");
    imu_online=1U;
    chassis_vofa_mode=0U;
    memset(&test_rx,0,sizeof(test_rx));
}

static void test_spin_lead(void)
{
    memset(&s_motion_state,0,sizeof(s_motion_state));
    chassis_spin_lead_enable=1U;
    for (int sign=-1;sign<=1;sign+=2) {
        app_sentry_chassis_speed_t v={1000,0,sign*4};
        s_motion_state.cmd_speed=v;
        s_motion_gyro_z=sign*4;
        s_motion_state.planar_ramp.spin_bypass=0;
        spin_lead_apply(&v,1);
        NEAR(v.vy_speed,0,0);
        s_motion_state.planar_ramp.spin_bypass=1;
        for (int n=0;n<100;++n) {
            v=s_motion_state.cmd_speed;
            spin_lead_apply(&v,1);
            NEAR(s_spin_lead_rad,sign*fminf((n+1)*.003f,.12f),.00001f);
            NEAR(hypotf(v.vx_speed,v.vy_speed),1000,.001f);
            NEAR(v.vw_speed,sign*4,0);
        }
        NEAR(v.vy_speed,sign*1000*sinf(.12f),.001f);
        s_motion_state.cmd_speed.vw_speed=0;
        spin_lead_apply(&v,1);
        NEAR(s_spin_lead_rad,sign*.117f,.00001f);
        s_motion_gyro_z=sign*10;
        s_motion_state.cmd_speed.vw_speed=sign*10;
        for(int n=0;n<100;++n) {
            v=s_motion_state.cmd_speed;
            spin_lead_apply(&v,1);
        }
        NEAR(s_spin_lead_rad,sign*LIB_PI/12,.00001f);
        v.vx_speed=0; v.vy_speed=0;
        spin_lead_apply(&v,1);
        NEAR(s_spin_lead_rad,0,0);
        NEAR(v.vx_speed,0,0);
        NEAR(v.vy_speed,0,0);
    }
    memset(&s_motor_state,0,sizeof(s_motor_state));
    memset(&test_rx,0,sizeof(test_rx));
    app_sentry_chassis_init();
    chassis_vofa_mode=9U;
    imu_online=1;
    s_model_motor_seen_mask=15U;
    for(unsigned i=0;i<4;++i) s_motor_rx_ms[i]=test_comm_ms;
    app_chassis_imu.gyro_lsb_to_radps=.01f;
    app_chassis_imu.gyro_offset.z=0;
    app_chassis_imu.gyro_raw.z=400;
    test_rx.speed.vx=1000;
    test_rx.speed.vz=4000;
    for(int i=0;i<300;++i) app_sentry_chassis_ctrl();
#if SENTRY_CHASSIS_RAMP_ENABLE
    NEAR(s_spin_lead_rad,.12f,.00001f);
    float y=0;
    for(int i=0;i<2;++i)
        y+=s_motion_state.wheel_tar[i].drive_speed*sinf(s_motion_state.wheel_tar[i].steer_angle)*.5f;
    NEAR(y,1000*sinf(.12f),.01f);
#endif
    NEAR(s_motion_state.tar_speed.vy_speed,0,0);
    NEAR(debug_frame[1],1000,0);
    NEAR(debug_frame[2],0,0);
    NEAR(s_yaw_applied,0,0);
    s_motor_rx_ms[0]=test_comm_ms-11U;
    app_sentry_chassis_ctrl();
    NEAR(s_spin_lead_rad,0,0);
    s_motor_rx_ms[0]=test_comm_ms;
    app_sentry_chassis_ctrl();
    imu_online=0;
    app_sentry_chassis_ctrl();
    NEAR(s_spin_lead_rad,0,0);
    imu_online=1;
    app_sentry_chassis_ctrl();
    chassis_spin_lead_enable=0;
    app_sentry_chassis_ctrl();
    NEAR(s_spin_lead_rad,0,0);
    chassis_spin_lead_enable=1;
    app_sentry_chassis_ctrl();
    test_rx.speed.vx=SENTRY_CHASSIS_ESTOP;
    app_sentry_chassis_ctrl();
    NEAR(s_spin_lead_rad,0,0);
    puts("PASS: spin lead sign, slew, limit, bypass, raw telemetry, stale and stop");
}

static void test_live_feedback(void)
{
    memset(&s_motor_state,0,sizeof(s_motor_state));
    memset(&s_motion_state,0,sizeof(s_motion_state));
    memset(&test_rx,0,sizeof(test_rx));
    app_sentry_chassis_init();
    chassis_vofa_mode=6U;
    chassis_yaw_enable=1U;
    imu_online=1U;
    s_model_motor_seen_mask=15U;
    for (unsigned i=0;i<4;++i) s_motor_rx_ms[i]=test_comm_ms;
    s_motor_state.rx[M_STEER_L].angle=SENTRY_SWERVE_0_OFFSET-1024;
    s_motor_state.rx[M_STEER_R].angle=SENTRY_SWERVE_1_OFFSET+1024;
    app_chassis_imu.gyro_lsb_to_radps=0.01f;
    app_chassis_imu.gyro_offset.z=0;
    app_chassis_imu.gyro_raw.z=100;
    app_chassis_imu.acc.x=0.5f;
    test_rx.speed.vx=1000;
    for (int n=0;n<250;++n) app_sentry_chassis_ctrl();
#if SENTRY_CHASSIS_RAMP_ENABLE
    NEAR(s_motion_state.tar_speed.vx_speed,750.0f,.001f);
    NEAR(debug_frame[4],-0.03f*750.0f/hypotf(SENTRY_WHEEL_HALF_BASE,SENTRY_WHEEL_HALF_TRACK),.0001f);
    for (int n=250;n<350;++n) app_sentry_chassis_ctrl();
#endif
    NEAR(s_motion_state.tar_speed.vx_speed,1000.0f,.001f);
    NEAR(debug_channel_count,10,0);
    NEAR(debug_frame[3],1,.001f);
    NEAR(debug_frame[4],-.10f,.0001f);
    NEAR(debug_frame[5],4.903325f,.0001f);
    NEAR(s_motion_state.tar_speed.vw_speed,0,0);
    NEAR(s_motion_state.wheel_tar[0].drive_speed>1000,1,0);
    NEAR(s_motion_state.wheel_tar[1].drive_speed<1000,1,0);
    NEAR(s_motor_state.current[M_DRIVE_L]<0,1,0);
    NEAR(s_motor_state.current[M_DRIVE_R]>0,1,0);
    app_chassis_imu.gyro_raw.z=-100;
    app_sentry_chassis_ctrl();
    NEAR(s_yaw_applied,.002f,.00001f);
    s_motor_rx_ms[0]=test_comm_ms-11U;
    app_sentry_chassis_ctrl();
    NEAR(s_yaw_applied,0,0);
    s_motor_rx_ms[0]=test_comm_ms;
    app_sentry_chassis_ctrl();
    NEAR(s_yaw_applied,.002f,.00001f);
    imu_online=0U;
    app_sentry_chassis_ctrl();
    NEAR(s_yaw_applied,0,0);
    NEAR(s_motion_state.wheel_tar[0].drive_speed,1000,.001f);
    imu_online=1U;
    test_rx.speed.vz=1000;
    app_sentry_chassis_ctrl();
    NEAR(s_yaw_applied,0,0);
    test_rx.speed.vz=0;
    for(int n=0;n<100;++n) app_sentry_chassis_ctrl();
    NEAR(s_yaw_applied,.10f,.0001f);
    chassis_yaw_enable=0U;
    app_sentry_chassis_ctrl();
    NEAR(s_yaw_applied,0,0);
    chassis_yaw_enable=1U;
    app_sentry_chassis_ctrl();
    test_rx.speed.vx=SENTRY_CHASSIS_ESTOP;
    app_sentry_chassis_ctrl();
    NEAR(s_yaw_applied,0,0);
    for (int i=0;i<4;++i) NEAR(s_motor_state.current[i],0,0);
    for (int speed=0;speed<=3000;speed+=10) {
        yaw_shadow_t y=yaw_candidate(.1f,0,speed,-1,speed,-speed,0,0,0,162.635f,162.635f,1);
        NEAR(y.omega<=.1f && y.omega>=0,1,0);
        if(speed<=120) NEAR(y.omega,0,0);
        for (int i=0;i<2;++i) {
            NEAR(fabsf(y.angle_delta[i])<0.0301f,1,0);
            NEAR(fabsf(fabsf(y.drive[i])-speed)<=speed*.03f+.001f,1,0);
        }
    }
    puts("PASS: live yaw sign, enable, slew, caps, stale feedback, offline, spin and stop");
}

static void test_imu_reversal(void)
{
#if SENTRY_CHASSIS_RAMP_ENABLE
    memset(&test_rx,0,sizeof(test_rx));
    app_sentry_chassis_init();
    chassis_reversal_boost_enable=1;
    chassis_vofa_mode=9;
    test_rx.speed.vx=-2500;
    s_motion_state.tar_speed.vx_speed=2500;
    imu_online=1;
    s_model_motor_seen_mask=15U;
    for (unsigned i=0;i<4;++i) s_motor_rx_ms[i]=test_comm_ms;
    app_chassis_imu.gyro_lsb_to_radps=.001f;
    app_chassis_imu.gyro_offset.z=0;
    app_chassis_imu.gyro_raw.z=0;
    app_sentry_chassis_ctrl();
    NEAR(s_motion_state.tar_speed.vx_speed,2496.5f,.001f);
    for (int i=1;i<=30;++i) {
        app_sentry_chassis_ctrl();
        NEAR(s_reversal_boost,.005f*i,.00001f);
    }
    float before=s_motion_state.tar_speed.vx_speed;
    app_sentry_chassis_ctrl();
    NEAR(before-s_motion_state.tar_speed.vx_speed,4.025f,.001f);
    for(int sign=-1;sign<=1;sign+=2) {
        app_chassis_imu.gyro_raw.z=325*sign;
        app_sentry_chassis_ctrl();
        NEAR(s_reversal_boost,.075f,.00001f);
    }
    app_chassis_imu.gyro_raw.z=-500;
    before=s_motion_state.tar_speed.vx_speed;
    app_sentry_chassis_ctrl();
    NEAR(s_reversal_boost,0,0);
    NEAR(before-s_motion_state.tar_speed.vx_speed,3.5f,.001f);
    app_chassis_imu.gyro_raw.z=0;
    app_sentry_chassis_ctrl();
    NEAR(s_reversal_boost,.005f,.00001f);
    imu_online=0;
    app_sentry_chassis_ctrl();
    NEAR(s_reversal_boost,0,0);
    imu_online=1;
    app_sentry_chassis_ctrl();
    s_motor_rx_ms[0]=test_comm_ms-11U;
    app_sentry_chassis_ctrl();
    NEAR(s_reversal_boost,0,0);
    s_motor_rx_ms[0]=test_comm_ms;
    app_sentry_chassis_ctrl();
    reversal_boost_update(NAN,1);
    NEAR(s_reversal_boost,0,0);
    app_sentry_chassis_ctrl();
    chassis_reversal_boost_enable=0;
    app_sentry_chassis_ctrl();
    NEAR(s_reversal_boost,0,0);
    chassis_reversal_boost_enable=1;
    s_motion_state.tar_speed=(app_sentry_chassis_speed_t){1000,1000,0};
    test_rx.speed.vy=-2500;
    app_sentry_chassis_ctrl();
    NEAR(hypotf(1000-s_motion_state.tar_speed.vx_speed,1000-s_motion_state.tar_speed.vy_speed),5,.001f);
    s_motion_state.tar_speed=(app_sentry_chassis_speed_t){1000,0,0};
    s_motion_state.cmd_speed=(app_sentry_chassis_speed_t){0};
    chassis_ramp_update(.001f);
    NEAR(s_reversal_boost,0,0);
    NEAR(s_motion_state.tar_speed.vx_speed,996.5f,.001f);
    test_rx.speed.vy=0;
    for(int i=0;i<5;++i) app_sentry_chassis_ctrl();
    NEAR(s_reversal_boost>0,1,0);
    s_motion_state.tar_speed.vx_speed=1;
    app_sentry_chassis_ctrl();
    NEAR(s_motion_state.tar_speed.vx_speed,0,0);
    NEAR(s_reversal_boost,0,0);
    app_sentry_chassis_ctrl();
    NEAR(s_motion_state.tar_speed.vx_speed,-3,.001f);
    test_rx.speed.vx=2500;
    s_motion_state.tar_speed.vx_speed=-1500;
    for(int i=0;i<5;++i) app_sentry_chassis_ctrl();
    NEAR(s_reversal_boost>0,1,0);
    test_rx.speed.vz=1500;
    app_sentry_chassis_ctrl();
    NEAR(s_reversal_boost,0,0);
    test_rx.speed.vx=SENTRY_CHASSIS_ESTOP;
    s_reversal_boost=.15f;
    app_sentry_chassis_ctrl();
    NEAR(s_reversal_boost,0,0);
    puts("PASS: adaptive IMU reversal, rate taper, cap, stale, release, spin, zero and stop");
#endif
}
#if SENTRY_CHASSIS_RAMP_ENABLE
static void guard_ticks(int count, float rate)
{
    s_motion_gyro_z = rate;
    for (int i = 0; i < count; ++i) chassis_ramp_update(.001f);
}

static void test_spin_guard(void)
{
    app_sentry_chassis_speed_t *cmd = &s_motion_state.cmd_speed;
    app_sentry_chassis_speed_t *tar = &s_motion_state.tar_speed;
    for (int sign = -1; sign <= 1; sign += 2) {
        app_sentry_chassis_init();
        chassis_reset();
        cmd->vx_speed = 3000;
        tar->vx_speed = 2500;
        guard_ticks(1, sign * 1.0f);
        NEAR(chassis_spin_guard_state, 1, 0);
        NEAR(tar->vx_speed, 2496.5f, .001f);
        guard_ticks(29, sign * 3.0f);
        NEAR(chassis_spin_guard_state, 1, 0);
        guard_ticks(1, MOTION_GYRO_INVALID);
        guard_ticks(29, sign * 2.5f);
        NEAR(chassis_spin_guard_state, 1, 0);
        guard_ticks(1, sign * 2.5f);
        NEAR(chassis_spin_guard_state, 2, 0);
        for (int n = 0; n < 800; ++n) {
            float before = tar->vx_speed;
            cmd->vx_speed = n % 2 ? -3000 : 0;
            cmd->vy_speed = n % 2 ? 0 : 3000;
            guard_ticks(1, sign * 4.0f);
            NEAR(tar->vx_speed <= before && before - tar->vx_speed <= 3.501f, 1, 0);
            NEAR(tar->vy_speed, 0, 0);
        }
        NEAR(tar->vx_speed, 0, 0);
        guard_ticks(150, 0);
        NEAR(chassis_spin_guard_state, 2, 0);
        cmd->vw_speed = 5;
        guard_ticks(150, 0);
        NEAR(tar->vw_speed, 0, 0);
        NEAR(tar->vx_speed, 0, 0);
        *cmd = (app_sentry_chassis_speed_t){0};
        guard_ticks(150, MOTION_GYRO_INVALID);
        guard_ticks(99, .29f);
        guard_ticks(1, .30f);
        guard_ticks(99, .29f);
        NEAR(chassis_spin_guard_state, 2, 0);
        guard_ticks(1, 0);
        NEAR(chassis_spin_guard_state, 0, 0);
        cmd->vy_speed = 3000;
        guard_ticks(1, 0);
        NEAR(tar->vy_speed > 0 && tar->vy_speed <= 5.01f, 1, 0);
    }
    chassis_reset();
    cmd->vx_speed = 3000;
    guard_ticks(350, NAN);
    NEAR(chassis_spin_guard_state, 0, 0);
    guard_ticks(299, 1.5f);
    NEAR(chassis_spin_guard_state, 1, 0);
    guard_ticks(1, 1.5f);
    NEAR(chassis_spin_guard_state, 2, 0);
    chassis_reset();
    NEAR(chassis_spin_guard_state, 2, 0);
    guard_ticks(100, 0);
    NEAR(chassis_spin_guard_state, 0, 0);
    cmd->vx_speed = 3000;
    cmd->vw_speed = 4;
    guard_ticks(600, 4);
    NEAR(chassis_spin_guard_state, 0, 0);
    NEAR(tar->vw_speed, 4, .001f);
    cmd->vw_speed = 0;
    for (int i = 0; i < 1000 && s_motion_state.planar_ramp.rotation_speed != 0; ++i)
        guard_ticks(1, 4);
    NEAR(s_motion_state.planar_ramp.rotation_speed, 0, 0);
    guard_ticks(150, 3);
    NEAR(chassis_spin_guard_state, 0, 0);
    guard_ticks(30, 3);
    NEAR(chassis_spin_guard_state, 2, 0);
    chassis_spin_guard_enable = 0;
    guard_ticks(400, 3);
    NEAR(chassis_spin_guard_state, 0, 0);
    chassis_spin_guard_enable = 1;
    memset(&test_rx, 0, sizeof(test_rx));
    test_rx.speed.vx = 2000;
    imu_online = 1;
    app_chassis_imu.gyro_lsb_to_radps = .001f;
    app_chassis_imu.gyro_raw.z = -3000;
    app_chassis_imu.gyro_offset.z = 0;
    for (int i = 0; i < 30; ++i) app_sentry_chassis_ctrl();
    NEAR(chassis_spin_guard_state, 2, 0);
    imu_online = 0;
    test_rx.speed.vx = SENTRY_CHASSIS_ESTOP;
    app_sentry_chassis_ctrl();
    NEAR(chassis_spin_guard_state, 2, 0);
    for (int i = 0; i < 4; ++i) NEAR(s_motor_state.current[i], 0, 0);
    test_rx.speed.vx = 2500;
    test_rx.speed.vz = 3000;
    for (int i = 0; i < 120; ++i) app_sentry_chassis_ctrl();
    NEAR(chassis_spin_guard_state, 2, 0);
    NEAR(tar->vx_speed, 0, 0);
    NEAR(tar->vw_speed, 0, 0);
    for (int i = 0; i < 2; ++i) NEAR(s_motion_state.wheel_tar[i].drive_speed, 0, 0);
    test_rx.speed.vx = test_rx.speed.vz = 0;
    for (int i = 0; i < 120; ++i) app_sentry_chassis_ctrl();
    NEAR(chassis_spin_guard_state, 2, 0);
    app_chassis_imu.gyro_raw.z = 0;
    imu_online = 1;
    for (int i = 0; i < 100; ++i) app_sentry_chassis_ctrl();
    NEAR(chassis_spin_guard_state, 0, 0);
    puts("PASS: IMU spin guard thresholds, braking, neutral, IMU loss, spin coast and ESTOP");
}
#endif
int main(void)
{
    static const uint32_t motor_id[] = {0x201U, 0x202U, 0x205U, 0x206U};
    static const int16_t current[] = {-3000, 2200, -400, 500};
    static const int16_t speed[] = {-1200, 925, -30, 40};
    uint8_t meter[8] = {0x60, 0x09, 0xc8, 0, 0xff, 0xff, 0xff, 0xff};
    memset(&s_motor_state,0,sizeof(s_motor_state));memset(&s_motion_state,0,sizeof(s_motion_state));
    s_power_state.model_config = (app_sentry_power_model_config_t)APP_SENTRY_POWER_MODEL_DEFAULT_CONFIG;
    app_sentry_chassis_init();
    memset(&test_rx, 0, sizeof(test_rx));
    NEAR(chassis_vofa_mode, 12, 0);
    test_rx.speed.vx = 500;
    for (unsigned k = 0; k < 300; ++k) {
        for (unsigned n = 0; n < 10; ++n) app_sentry_chassis_ctrl();
        NEAR(debug_frame_count, k + 1U, 0);
        NEAR(debug_frame[7], k % 3U == 0U ? 4 : 3, 0);
        NEAR(debug_frame[8], debug_frame[7], 0);
    }
    app_sentry_chassis_ctrl();
    test_comm_ms = s_config.command_timeout_ms;
    app_sentry_chassis_ctrl();
    NEAR(s_scan_tx.drive_accepted, 2, 0);
    NEAR(s_scan_tx.steer_accepted, 2, 0);
    for (unsigned m = 0; m < MOTOR_COUNT; ++m) NEAR(s_motor_state.current[m], 0, 0);
    test_comm_ms = 0;
    test_rx.speed.vx = SENTRY_CHASSIS_ESTOP;
    app_sentry_chassis_ctrl();
    NEAR(s_scan_tx.drive_accepted, 3, 0);
    NEAR(s_scan_tx.steer_accepted, 3, 0);
    puts("PASS: mode 12 motion 333 Hz, TX counters, immediate timeout and ESTOP");
    chassis_vofa_mode = 11U;
    memset(&test_rx, 0, sizeof(test_rx));
    app_sentry_chassis_init();
    debug_frame_count = imu_starts = 0U;
    for (unsigned sec = 0; sec < 3; ++sec) {
        const unsigned sent = sec == 0 ? 334U : 333U;
        for (unsigned n = 0; n < 1000; ++n) app_sentry_chassis_ctrl();
        NEAR(debug_frame_count, 100U * (sec + 1U), 0);
        NEAR(debug_frame[2], -333, 0);
        NEAR(debug_frame[3], sent, 0);
        NEAR(debug_frame[4], sent, 0);
        NEAR(debug_frame[6], 1000U - sent, 0);
    }
    app_sentry_chassis_ctrl();
    test_rx.speed.vx = SENTRY_CHASSIS_ESTOP;
    app_sentry_chassis_ctrl();
    NEAR(s_scan_tx.drive_accepted, 2, 0);
    NEAR(s_scan_tx.steer_accepted, 2, 0);
    test_rx.speed.vx = 500;
    for (unsigned n = 0; n < 10; ++n) app_sentry_chassis_ctrl();
    NEAR(s_scan_tx.drive_accepted, 5, 0);
    NEAR(s_scan_tx.steer_accepted, 5, 0);
    puts("PASS: mode 11 stationary and motion 333 Hz, immediate ESTOP");
    chassis_vofa_mode = 12U;
    debug_frame_count = 0;
    for (unsigned n = 0; n < 10; ++n) app_sentry_chassis_ctrl();
    NEAR(debug_frame_count, 1, 0);
    NEAR(debug_frame[7], 4, 0);
    NEAR(debug_frame[8], 4, 0);
    NEAR(debug_frame[9], -3, 0);
    chassis_vofa_mode = 10U;
    for (unsigned n = 0; n < 5; ++n) app_sentry_chassis_ctrl();
    chassis_vofa_mode = 12U;
    for (unsigned n = 0; n < 9; ++n) app_sentry_chassis_ctrl();
    NEAR(debug_frame_count, 1, 0);
    app_sentry_chassis_ctrl();
    NEAR(debug_frame_count, 2, 0);
    /* Both windows start on a multiple of three control ticks. */
    NEAR(debug_frame[7], 4, 0);
    NEAR(debug_frame[8], 4, 0);
    puts("PASS: changing telemetry mode discards partial frames and TX counters");
    chassis_vofa_mode = 9U;
    memset(&test_rx, 0, sizeof(test_rx));
    memset(&s_motion_state, 0, sizeof(s_motion_state));
    app_sentry_chassis_init();
    debug_frame_count = imu_starts = 0U;
    for (int n = 0; n < 9; ++n) app_sentry_chassis_ctrl();
    NEAR(debug_frame_count, 0, 0);
    app_sentry_chassis_ctrl();
    NEAR(debug_frame_count, 1, 0);
    NEAR(debug_channel_count, 10, 0);
    NEAR(debug_frame[0], 10, 0);
    NEAR(imu_starts, 10, 0);
    {
        test_rx.speed.vx=720;
        test_rx.speed.vy=-240;
        test_rx.speed.vz=-3000;
        s_motion_gyro_z=-2.9f;
        s_motion_state.cur_speed.vx_speed=660;
        s_motion_state.cur_speed.vy_speed=-290;
        s_motion_state.wheel_tar[0].steer_angle=-179*LIB_PI/180;
        s_motion_state.wheel_cur[0].steer_angle=179*LIB_PI/180;
        s_motion_state.wheel_cur[1].steer_angle=0;
        s_motion_state.wheel_tar[1].steer_angle=-5*LIB_PI/180;
        s_motion_state.planar_ramp.spin_bypass=1;
        motion_vofa_send(&test_rx,0U);
        const float spin_expected[10]={10,720,-240,-3,-2.9f,660,-290,2,-5,1};
        NEAR(debug_channel_count,10,0);
        for(int i=0;i<10;++i) NEAR(debug_frame[i],spin_expected[i],.001f);
        test_rx.speed.vx=SENTRY_CHASSIS_ESTOP;
        motion_vofa_send(&test_rx,1U);
        NEAR(debug_frame[9],-1,0);
        for(int i=1;i<9;++i) if(i!=4) NEAR(debug_frame[i],0,0);
        memset(&test_rx,0,sizeof(test_rx));
        memset(&s_motion_state,0,sizeof(s_motion_state));
        motion_log_reset();
        puts("PASS: mode 9 spin command, body estimate, wrapped steering, bypass and ESTOP");
    }
    chassis_vofa_mode=8U;
    motion_vofa_send(&test_rx,0U);
    NEAR(debug_frame[1],-180,0);
    drive_ref_step(500,500,0,0);
    NEAR(drive_ref_deg(),0,.001f);
    drive_ref_step(-500,-500,0,0);
    NEAR(drive_ref_deg(),0,.001f);
    drive_ref_step(500,-500,0,0);
    NEAR(fabsf(drive_ref_deg()),90,.001f);
    drive_ref_step(100,0,1,0);
    for(int n=0;n<99;++n) drive_ref_step(0,0,1,1);
    NEAR(drive_ref_deg(),84.27042f,.001f);
    drive_ref_step(0,0,-99,1);
    NEAR(drive_ref_deg(),-180,0);
    drive_ref_step(0,0,0,1);
    NEAR(drive_ref_deg(),-180,0);
    drive_ref_step(400,0,0,0);
    NEAR(drive_ref_deg(),-45,.001f);
    for(int n=0;n<2000;++n) drive_ref_step(0,0,0,1);
    NEAR(drive_ref_deg(),-180,0);
    drive_ref_reset();
    puts("PASS: drive line angle, reversal, yaw wrap, braking, IMU loss and timeout");
    {
        s_motion_state.tar_speed.vx_speed=-300;
        s_motion_state.tar_speed.vy_speed=400;
        s_motion_state.cur_speed.vw_speed=-0.25f;
        s_motion_gyro_z=0.5f;
        s_motion_state.wheel_tar[0].drive_speed=510;
        s_motion_state.wheel_cur[0].drive_speed=471;
        s_motion_state.wheel_tar[1].drive_speed=-490;
        s_motion_state.wheel_cur[1].drive_speed=-452;
        s_motor_state.current[M_DRIVE_L]=-1234;
        s_motor_state.current[M_DRIVE_R]=567;
        drive_ref_step(-300,400,0.5f,0);
        motion_vofa_send(&test_rx,0U);
        const float expected[10]={10,81.86990f,0.5f,-0.25f,510,471,-490,-452,-1234,567};
        for(int i=0;i<10;++i) NEAR(debug_frame[i],expected[i],.0001f);
        s_motor_state.current[M_DRIVE_L]=s_motor_state.current[M_DRIVE_R]=0;
        motion_vofa_send(&test_rx,1U);
        NEAR(debug_frame[1],-180,0);
        for(int i=3;i<10;++i) NEAR(debug_frame[i],0,0);
        memset(&s_motion_state,0,sizeof(s_motion_state));
        motion_log_reset();
    }
    chassis_vofa_mode = 0U;
    chassis_vofa_debug_reset();
    debug_frame_count = imu_starts = 0;
    for (unsigned i = 0; i < 4; ++i) {
        uint8_t motor[8] = {0, 0, LIB_HI_BYTE(speed[i]), LIB_LO_BYTE(speed[i]),
                           LIB_HI_BYTE(current[i]), LIB_LO_BYTE(current[i]), 25, 0};
        on_motor_feedback(motor_id[i], motor, sizeof(motor));
    }
    for (int n = 0; n < 19; ++n) app_sentry_chassis_ctrl();
    NEAR(debug_frame_count, 0, 0);
    on_power_measure_feedback(0x212, meter, sizeof(meter));
    app_sentry_chassis_ctrl();
    NEAR(debug_frame_count, 1, 0);
    NEAR(debug_channel_count, 10, 0);
    for (int i = 0; i < 4; ++i) {
        NEAR(debug_frame[i], current[i], 0);
        NEAR(debug_frame[4+i], speed[i], 0);
    }
    NEAR(debug_frame[8], 48, .001f);
    NEAR(debug_frame[9],s_power_state.model.total_w,.001f);
    NEAR(s_chassis_vofa_meter_snapshot,1,0);
    uint8_t packed[15 * sizeof(float) + 4];
    const uint8_t tail[] = {0, 0, 0x80, 0x7f};
    NEAR(drv_vofa_pack_n(debug_frame, 15, packed, sizeof(packed)), DRV_VOFA_OK, 0);
    NEAR(memcmp(packed, debug_frame, 15 * sizeof(float)), 0, 0);
    NEAR(memcmp(packed + 15 * sizeof(float), tail, sizeof(tail)), 0, 0);
    NEAR(drv_vofa_pack_n(debug_frame, 15, packed, sizeof(packed)-1), DRV_VOFA_ERR_ARGUMENT, 0);
    NEAR(drv_vofa_pack(debug_frame, packed), DRV_VOFA_OK, 0);
    NEAR(memcmp(packed + DRV_VOFA_DATA_SIZE, tail, sizeof(tail)), 0, 0);

    chassis_vofa_mode = 7U;
    debug_tx_status = DRV_VOFA_ERR_BUSY;
    for (int n = 0; n < 20; ++n) app_sentry_chassis_ctrl();
    NEAR(debug_frame_count, 2, 0);
    NEAR(debug_frame[1], 1, 0);
    debug_tx_status = DRV_VOFA_OK;
    meter[2] = 100U;
    on_power_measure_feedback(0x212, meter, sizeof(meter));
    test_rx.speed.vx = SENTRY_CHASSIS_ESTOP;
    for (int n = 0; n < 20; ++n) app_sentry_chassis_ctrl();
    NEAR(debug_frame_count, 3, 0);
    NEAR(debug_frame[8], 24, .001f);
    NEAR(debug_frame[0], .06f, .00001f);
    NEAR(debug_frame[1], 2, 0);
    for (int i = 0; i < 4; ++i) NEAR(s_motor_state.current[i], 0, 0);
    puts("PASS: power VOFA channels, 50 Hz, JustFloat framing, meter sequence, busy recovery and ESTOP");
    chassis_vofa_mode = 3U;
    NEAR(imu_starts, 60, 0);
    app_chassis_imu.gyro_lsb_to_radps = 0.01f;
    app_chassis_imu.gyro_offset.z = 0.25f;
    test_rx.speed.vx = 0;
    for (unsigned n = 0; n < MOTION_DEPTH + 4U; ++n) {
        app_chassis_imu.gyro_raw.z = (int16_t)n - 500;
        test_rx.speed.vx = (int16_t)n;
        app_sentry_chassis_ctrl();
    }
    NEAR(debug_channel_count, 10, 0);
    NEAR(debug_frame[9], (debug_frame[1] - 500) * 0.01f - 0.25f, 0.0001f);
    imu_online = 0U;
    NEAR(chassis_log_frozen, 0, 0);
    test_rx.speed.vx = SENTRY_CHASSIS_ESTOP;
    app_sentry_chassis_ctrl();
    NEAR(chassis_log_frozen, 1, 0);
    chassis_vofa_mode = 2U;
    debug_tx_status = DRV_VOFA_ERR_BUSY;
    for (int n = 0; n < 10; ++n) app_sentry_chassis_ctrl();
    NEAR(chassis_log_remaining, MOTION_DEPTH, 0);
    debug_tx_status = DRV_VOFA_OK;
    for (unsigned n = 0; n < MOTION_DEPTH; ++n) {
        for (int tick = 0; tick < 10; ++tick) app_sentry_chassis_ctrl();
        NEAR(debug_frame[1], n + 4U, 0);
        NEAR(debug_frame[9], ((float)n + 4 - 500) * 0.01f - 0.25f, 0.0001f);
    }
    NEAR(chassis_log_remaining, 0, 0);
    NEAR(chassis_vofa_mode, 1, 0);
    chassis_vofa_mode = 3U;
    app_sentry_chassis_ctrl();
    NEAR(chassis_log_frozen, 0, 0);
    NEAR(s_motion_count, 0, 0);
    for (int tick = 0; tick < 10; ++tick) app_sentry_chassis_ctrl();
    NEAR(debug_frame[9], -99, 0);
    NEAR(chassis_cmd_age_ms, 0, 0);
    chassis_vofa_mode = 0U;
    puts("PASS: motion ring wrap, stop freeze, busy retry, replay order and rearm");
    chassis_vofa_mode = 4U;
    s_motion_state.wheel_tar[0].steer_angle = -179.0f * LIB_PI / 180.0f;
    s_motion_state.wheel_cur[0].steer_angle = 179.0f * LIB_PI / 180.0f;
    s_motion_state.wheel_tar[1].steer_angle = 0.0f;
    s_motion_state.wheel_cur[1].steer_angle = LIB_PI / 4;
    s_motion_state.wheel_cur[0].drive_speed = -321;
    s_motion_state.wheel_cur[1].drive_speed = 123;
    test_rx.speed.vx = 789;
    const uint32_t motor_ms[MOTOR_COUNT] = {0};
    unsigned before = debug_frame_count;
    for (int n = 0; n < 10; ++n) chassis_vofa_debug_send(&test_rx, 0U, motor_ms);
    NEAR(debug_frame_count, before+1, 0);
    NEAR(debug_channel_count, 8, 0);
    NEAR(debug_frame[1], 179, .001f);
    NEAR(debug_frame[2], 45, .001f);
    NEAR(debug_frame[3], 2, .001f);
    NEAR(debug_frame[4], -45, .001f);
    NEAR(debug_frame[5], -321, 0);
    NEAR(debug_frame[6], 123, 0);
    NEAR(debug_frame[7], -99, 0);
    NEAR(s_motion_log[0][1], 789, 0);
    uint8_t compact[36];
    NEAR(drv_vofa_pack_n(debug_frame,8,compact,sizeof(compact)),DRV_VOFA_OK,0);
    NEAR(memcmp(compact+32,tail,4),0,0);
    float last = debug_frame[0];
    for (int n = 0; n < 10; ++n) chassis_vofa_debug_send(&test_rx, 1U, motor_ms);
    NEAR(debug_frame[0], last+10, 0);
    NEAR(debug_frame[5], 0, 0);
    NEAR(debug_frame[6], 0, 0);
    NEAR(chassis_log_frozen, 1, 0);
    unsigned busy = chassis_vofa_busy_count, errors = chassis_vofa_error_count;
    debug_tx_status = DRV_VOFA_ERR_BUSY;
    for (int n = 0; n < 10; ++n) chassis_vofa_debug_send(&test_rx, 1U, motor_ms);
    debug_tx_status = DRV_VOFA_ERR_UART;
    for (int n = 0; n < 10; ++n) chassis_vofa_debug_send(&test_rx, 1U, motor_ms);
    NEAR(chassis_vofa_busy_count,busy+1,0);
    NEAR(chassis_vofa_error_count,errors+1,0);
    debug_tx_status = DRV_VOFA_OK;
    puts("PASS: steering 8 channels, 36 bytes, 100 Hz, stop and TX counters");
    test_spin_lead();
    test_live_feedback();
    test_shadow_isolation();
    test_imu_reversal();
#if SENTRY_CHASSIS_RAMP_ENABLE
    test_spin_guard();
#endif
    return chassis_regression_main();
}

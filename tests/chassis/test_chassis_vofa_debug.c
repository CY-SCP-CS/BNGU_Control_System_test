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

static unsigned debug_frame_count;
static size_t debug_channel_count;
static float debug_frame[DRV_VOFA_MAX_CHANNEL_COUNT];
static drv_vofa_status_t debug_tx_status;

drv_vofa_status_t drv_vofa_port_send_n(const float *data, size_t count)
{
    ++debug_frame_count;
    debug_channel_count = count;
    memcpy(debug_frame, data, count * sizeof(*data));
    return debug_tx_status;
}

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
    NEAR(debug_channel_count, 15, 0);
    for (int i = 0; i < 4; ++i) {
        NEAR(debug_frame[i], current[i], 0);
        NEAR(debug_frame[4+i], speed[i], 0);
    }
    NEAR(debug_frame[8], 48, .001f);
    NEAR(debug_frame[9], debug_frame[10]+debug_frame[11]+4.708f, .001f);
    NEAR(debug_frame[12], .02f, .00001f);
    NEAR(debug_frame[13], 1, 0);
    NEAR(debug_frame[14], 1, 0);

    uint8_t packed[15 * sizeof(float) + 4];
    const uint8_t tail[] = {0, 0, 0x80, 0x7f};
    NEAR(drv_vofa_pack_n(debug_frame, 15, packed, sizeof(packed)), DRV_VOFA_OK, 0);
    NEAR(memcmp(packed, debug_frame, 15 * sizeof(float)), 0, 0);
    NEAR(memcmp(packed + 15 * sizeof(float), tail, sizeof(tail)), 0, 0);
    NEAR(drv_vofa_pack_n(debug_frame, 15, packed, sizeof(packed)-1), DRV_VOFA_ERR_ARGUMENT, 0);
    NEAR(drv_vofa_pack(debug_frame, packed), DRV_VOFA_OK, 0);
    NEAR(memcmp(packed + DRV_VOFA_DATA_SIZE, tail, sizeof(tail)), 0, 0);

    debug_tx_status = DRV_VOFA_ERR_BUSY;
    for (int n = 0; n < 20; ++n) app_sentry_chassis_ctrl();
    NEAR(debug_frame_count, 2, 0);
    NEAR(debug_frame[13], 1, 0);
    debug_tx_status = DRV_VOFA_OK;
    meter[2] = 100U;
    on_power_measure_feedback(0x212, meter, sizeof(meter));
    test_rx.speed.vx = SENTRY_CHASSIS_ESTOP;
    for (int n = 0; n < 20; ++n) app_sentry_chassis_ctrl();
    NEAR(debug_frame_count, 3, 0);
    NEAR(debug_frame[8], 24, .001f);
    NEAR(debug_frame[12], .06f, .00001f);
    NEAR(debug_frame[13], 2, 0);
    for (int i = 0; i < 4; ++i) NEAR(s_motor_state.current[i], 0, 0);
    puts("PASS: power VOFA channels, 50 Hz, JustFloat framing, meter sequence, busy recovery and ESTOP");
    chassis_vofa_mode = 3U;
    NEAR(imu_starts, 0, 0);
    app_chassis_imu.gyro_lsb_to_radps = 0.01f;
    app_chassis_imu.gyro_offset.z = 0.25f;
    test_rx.speed.vx = 0;
    for (unsigned n = 0; n < MOTION_DEPTH + 4U; ++n) {
        app_chassis_imu.gyro_raw.z = (int16_t)n - 500;
        test_rx.speed.vx = (int16_t)n;
        app_sentry_chassis_ctrl();
    }
    NEAR(debug_channel_count, 16, 0);
    NEAR(debug_frame[15], (debug_frame[1] - 500) * 0.01f - 0.25f, 0.0001f);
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
        NEAR(debug_frame[15], ((float)n + 4 - 500) * 0.01f - 0.25f, 0.0001f);
    }
    NEAR(chassis_log_remaining, 0, 0);
    NEAR(chassis_vofa_mode, 1, 0);
    chassis_vofa_mode = 3U;
    app_sentry_chassis_ctrl();
    NEAR(chassis_log_frozen, 0, 0);
    NEAR(s_motion_count, 0, 0);
    for (int tick = 0; tick < 10; ++tick) app_sentry_chassis_ctrl();
    NEAR(debug_frame[15], -99, 0);
    NEAR(chassis_cmd_age_ms, 0, 0);
    chassis_vofa_mode = 0U;
    puts("PASS: motion ring wrap, stop freeze, busy retry, replay order and rearm");
    return chassis_regression_main();
}

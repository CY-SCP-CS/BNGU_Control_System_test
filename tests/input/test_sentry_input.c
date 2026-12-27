/* DBUS DMA -> 1 kHz scheduler -> gimbal controller -> 200 Hz CAN, with simulated hardware. */
#include "stubs/dbus_fixture.h"
#include "App/common/input/app_input.h"
#include "App/common/system/app_control.h"
#include "app_chassis_comm.h"
#include "app_sentry_gimbal.h"
#include "drv_buzzer.h"
#include "drv_mag_port.h"
#include "drv_vofa.h"
#include "bsp_can.h"

extern volatile app_sentry_gimbal_debug_t app_sentry_gimbal_debug;
CAN_HandleTypeDef hcan1, hcan2;
static bsp_can_rx_callback_t rx[0x300];
static app_chassis_speed_cmd_t chassis;
static unsigned commands;
static uint8_t currents[8], launcher[8];

void bsp_can_rx_reg(CAN_HandleTypeDef *can, uint32_t id, bsp_can_rx_callback_t callback)
{
    assert(can == (id < 0x200U ? &hcan1 : &hcan2));
    assert(id < 0x300U);
    rx[id] = callback;
}

uint8_t bsp_can_tx(CAN_HandleTypeDef *can, uint32_t id, uint8_t bytes[8])
{
    if (can == &hcan1 && id == APP_CHASSIS_CAN_ID_SPEED_CMD) {
        ++commands;
        memcpy(&chassis, bytes, 8U);
    } else if (can == &hcan2 && id == SENTRY_CAN_GIMBAL_TX_YAW) {
        memcpy(currents, bytes, 8U);
    } else if (can == &hcan2 && id == SENTRY_CAN_GIMBAL_TX_LAUNCH) {
        memcpy(launcher, bytes, 8U);
    }
    return 0U;
}

uint32_t bsp_tim_get_tick_us(void) { return now_ms * 1000U; }
void bsp_tim_tick_us_start(void) {}
void drv_buzzer_on(void) {}
void drv_buzzer_off(void) {}
void drv_buzzer_set_freq(uint16_t frequency) { (void)frequency; }
void drv_mag_port_process(void) {}
bool drv_mag_port_read_snapshot(drv_mag_snapshot_t *mag) { (void)mag; return false; }
uint8_t drv_imu_filter_is_ready(const drv_imu_t *imu) { return imu != NULL; }
uint8_t drv_imu_port_snapshot_update(drv_imu_t *imu) { return imu != NULL; }
uint8_t drv_imu_port_async_start(void) { return 1U; }
uint8_t drv_imu_set_mounting(drv_imu_t *imu, float a, float b, float c)
{
    (void)imu; (void)a; (void)b; (void)c;
    return 1U;
}
void drv_imu_set_euler_mode(drv_imu_t *imu, drv_imu_euler_mode_t mode) { (void)imu; (void)mode; }
void drv_imu_mag_default_config(drv_imu_mag_config_t *cfg) { *cfg = (drv_imu_mag_config_t){0}; }
uint8_t drv_imu_mag_configure(drv_imu_t *imu, const drv_imu_mag_config_t *cfg)
{ (void)imu; (void)cfg; return 1U; }
uint8_t drv_imu_mag_update(drv_imu_t *imu, const drv_imu_real_t *field, uint32_t tick, uint32_t now)
{ (void)imu; (void)field; (void)tick; (void)now; return 0U; }
void drv_imu_data_convert(drv_imu_t *imu) { (void)imu; }
void drv_imu_update(drv_imu_t *imu, float dt) { (void)imu; (void)dt; }
void drv_imu_quat_to_euler(drv_imu_t *imu) { (void)imu; }
void drv_imu_get_body_gyro(const drv_imu_t *imu, drv_imu_real_t *out)
{ (void)imu; *out = (drv_imu_real_t){0}; }
void drv_imu_get_body_acc(const drv_imu_t *imu, drv_imu_real_t *out)
{ (void)imu; *out = (drv_imu_real_t){0}; }
drv_vofa_status_t drv_vofa_port_send(const float data[DRV_VOFA_CHANNEL_COUNT])
{ (void)data; return DRV_VOFA_OK; }

static void motor(uint32_t id, uint16_t position)
{
    uint8_t bytes[8] = {LIB_HI_BYTE(position), LIB_LO_BYTE(position)};
    rx[id](id, bytes, 8U);
}

/* One complete 200 Hz interval. All yaw and pitch encoders stay at their calibrated origins. */
static void cycle(void)
{
    commands = 0U;
    for (int i = 0; i < 5; ++i) {
        ++now_ms;
        motor(SENTRY_CAN_GIMBAL_L_YAW, SENTRY_GIMBAL_L_YAW_ZERO);
        motor(SENTRY_CAN_GIMBAL_S_YAW, SENTRY_GIMBAL_S_YAW_ZERO);
        motor(SENTRY_CAN_GIMBAL_PITCH, SENTRY_GIMBAL_PITCH_ZERO);
        app_control_1khz();
    }
    assert(commands <= 1U);
}

static void radar(void)
{
    app_gimbal_radar_cmd_t cmd = {.vx = 1300, .vz = 1000};
    rx[APP_GIMBAL_CAN_ID_RADAR_SPEED](APP_GIMBAL_CAN_ID_RADAR_SPEED, (uint8_t *)&cmd, 8U);
}

static void expect_stop(void)
{
    static const uint8_t zeros[8] = {0};
    assert(commands == 1U && chassis.vx == SENTRY_CHASSIS_ESTOP && !chassis.vy && !chassis.vz);
    assert(!memcmp(currents, zeros, 8U) && !memcmp(launcher, zeros, 8U));
    assert(!app_sentry_gimbal_is_ready());
}

int main(void)
{
    drv_imu_t imu = {0};
    drv_dbus_port_init();
    app_gimbal_comm_init();
    app_sentry_gimbal_init(&imu);
    app_control_init_complete();
#ifdef TEST_NO_WHEEL
    radar();
    cycle();
    expect_stop();
    pack((uint16_t[]){1684, 1024, 1024, 1024}, 0, 1, 1);
    receive(18);
    for (int i = 0; i < 6; ++i) cycle();
    assert(commands == 1 && chassis.vx < 0 && chassis.vz == 0);
    pack((uint16_t[]){1684, 1024, 1024, 1024}, 364, 3, 1);
    receive(18);
    cycle();
    assert(commands == 1 && chassis.vx == 0 && chassis.vz == 5000);
    pack((uint16_t[]){364, 1024, 1024, 1024}, 1684, 3, 1);
    receive(18);
    cycle();
    assert(commands == 1 && chassis.vx == 0 && chassis.vz == -5000);
    pack((uint16_t[]){1684, 1024, 1024, 1024}, 1684, 2, 1);
    receive(18);
    cycle();
    assert(commands == 1 && chassis.vx == 0 && chassis.vz == 0);
    assert(app_sentry_gimbal_debug.command.data.fire == APP_SENTRY_FIRE_OFF);
    pack((uint16_t[]){1684, 1024, 1024, 1024}, 0, 0, 1);
    receive(18);
    cycle();
    /* S1 only selects the CH0 function. S2 is the manual enable. */
    assert(app_sentry_gimbal_is_ready() && commands == 1 && chassis.vx == 0 && chassis.vz == 0);
    pack((uint16_t[]){1684, 1024, 1024, 1024}, 0, 1, 3);
    receive(18);
    radar();
    cycle();
    expect_stop();
    puts("PASS: alternate sentry profile, CH0 translation/spin, stuck wheel and switch loss");
#else
    app_gimbal_dbus_input_t input;
    assert(!app_gimbal_comm_dbus_rx(NULL));
    radar();
    cycle();
    expect_stop(); /* No radar forwarding while the controller is not ready. */
    for (int i = 0; i < 5; ++i) cycle();
    assert(!app_gimbal_comm_dbus_rx(&input) && input.source == APP_GIMBAL_INPUT_CAN);
    assert(app_sentry_gimbal_is_ready());
    radar();
    cycle();
    assert(commands == 1 && chassis.vx == -1300 && chassis.vz == 1000);

    /* A reserved chassis stop is never a velocity to clamp or rotate. */
    app_gimbal_radar_cmd_t stop = {.vx = SENTRY_CHASSIS_ESTOP, .vy = 1100, .vz = 1500};
    rx[APP_GIMBAL_CAN_ID_RADAR_SPEED](APP_GIMBAL_CAN_ID_RADAR_SPEED, (uint8_t *)&stop, 8U);
    cycle();
    assert(commands == 1 && chassis.vx == SENTRY_CHASSIS_ESTOP && !chassis.vy && !chassis.vz);
    radar();
    cycle();
    assert(commands == 1 && chassis.vx == -1300 && chassis.vz == 1000);

    pack((uint16_t[]){1684, 694, 1354, 364}, 1684, 3, 1);
    receive(18);
    cycle();
    assert(app_gimbal_comm_dbus_rx(&input) && input.source == APP_GIMBAL_INPUT_DBUS);
    assert(input.launcher_mode == APP_SENTRY_FIRE_FIR);
    assert(input.yaw_rate_norm == 0.5f && input.pitch_rate_norm == -1.0f);
    assert(commands == 1 && chassis.vx == -3000 && chassis.vy == -1500 && chassis.vz == 10000);
    assert(app_sentry_gimbal_debug.command.data.fire == APP_SENTRY_FIRE_FIR);

    /* A bad wheel cannot become full spin, and a bad switch cannot fire. */
    pack((uint16_t[]){1684, 694, 1354, 364}, 0, 0, 1);
    receive(18);
    cycle();
    assert(commands == 1 && chassis.vx == -3000 && chassis.vy == -1500 && chassis.vz == 0);
    assert(app_sentry_gimbal_debug.command.data.fire == APP_SENTRY_FIRE_OFF);
    pack((uint16_t[]){1684, 694, 1024, 1024}, 1024, 1, 1);
    receive(18);
    for (int i = 0; i < 15; ++i) cycle(); /* Let the spin bypass expire. */
    pack((uint16_t[]){1024, 694, 1024, 1024}, 1024, 1, 1);
    receive(18);
    cycle();
    assert(chassis.vx < 0 && chassis.vx > -3000); /* Normal centering ramps down. */
    pack((uint16_t[]){0, 694, 1024, 1024}, 1024, 1, 1);
    receive(18);
    cycle();
    assert(commands == 1 && chassis.vx == 0 && chassis.vy == -1500);
    pack((uint16_t[]){1684, 0, 1024, 1024}, 1024, 1, 1);
    receive(18);
    cycle();
    assert(chassis.vx < 0 && chassis.vy == 0);

    radar(); /* Received under DBUS immediately before the switch to CAN. */
    pack((uint16_t[]){1024, 1024, 1024, 1024}, 1024, 1, 3);
    receive(18);
    cycle();
    assert(!commands);
    radar();
    cycle();
    assert(commands == 1 && chassis.vx == -1300);

    pack((uint16_t[]){1684, 694, 1024, 1024}, 1024, 2, 0);
    receive(18);
    radar();
    cycle();
    expect_stop();
    assert(app_gimbal_comm_dbus_rx(&input) && input.source == APP_GIMBAL_INPUT_ESTOP);
    assert(input.launcher_mode == APP_SENTRY_FIRE_OFF && !input.chassis_vx_norm);

    pack((uint16_t[]){1684, 694, 1024, 1024}, 1024, 1, 3);
    receive(18);
    radar();
    cycle();
    expect_stop();
    for (int i = 0; i < 5; ++i) cycle();
    assert(!commands); /* Old radar command was discarded, wait for a fresh one. */
    radar();
    cycle();
    assert(commands == 1 && chassis.vx == -1300);
    for (int i = 0; i < 12; ++i) cycle();
    assert(app_remote_get()->source == APP_REMOTE_CAN);
    radar();
    cycle(); /* DBUS reaches 100 ms, a fresh radar command must not take over. */
    expect_stop();
    assert(app_remote_get()->source == APP_REMOTE_STOP);
    receive(18);
    for (int i = 0; i < 6; ++i) cycle();
    assert(app_remote_get()->source == APP_REMOTE_CAN && !commands);
    receive(17);
    cycle();
    expect_stop();
    puts("PASS: sentry scheduler, CAN arbitration, centering, invalid axes, timeout and recovery");
#endif
    return 0;
}

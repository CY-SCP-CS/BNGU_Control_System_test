/* Exercise the real control loops, PID and motor codecs at their CAN boundary. */
#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "App/Armored/gimbal/app_Armored_extension_ctrl.h"
#include "App/Armored/gimbal/app_Armored_gimbal.h"
#include "App/common/input/app_input.h"
#include "Bsp/bsp_can.h"
#include "Bsp/bsp_uart.h"
#include "Config/armored/armored_cfg.h"

CAN_HandleTypeDef hcan1, hcan2;
UART_HandleTypeDef huart6;
int32_t a_count;
static app_remote_t remote;
static uint32_t now_ms;
static bsp_can_rx_callback_t rx[0x300];
static uint8_t tx[0x300][8];
static unsigned current_frames;

const app_remote_t *app_remote_get(void) { return &remote; }
uint32_t __get_PRIMASK(void) { return 0U; }
void __disable_irq(void) {}
void __set_PRIMASK(uint32_t state) { (void)state; }
uint32_t HAL_GetTick(void) { return now_ms; }
uint8_t drv_imu_port_snapshot_update(drv_imu_t *imu) { (void)imu; return 0U; }
uint8_t drv_imu_port_async_start(void) { return 0U; }
void drv_imu_update(drv_imu_t *imu, float dt) { (void)imu; (void)dt; }
void drv_imu_data_convert(drv_imu_t *imu) { (void)imu; }
void drv_imu_quat_to_euler(drv_imu_t *imu) { (void)imu; }

HAL_StatusTypeDef bsp_uart_tx(UART_HandleTypeDef *uart, uint8_t *data, uint16_t len)
{
    (void)uart;
    (void)data;
    (void)len;
    return 0;
}

void bsp_can_rx_reg(CAN_HandleTypeDef *can, uint32_t id, bsp_can_rx_callback_t callback)
{
    assert(can == (id == 0x165U ? &hcan1 : &hcan2));
    assert(id < 0x300U);
    rx[id] = callback;
}

uint8_t bsp_can_tx(CAN_HandleTypeDef *can, uint32_t id, uint8_t data[8])
{
    if (can != &hcan2 || (id == HERO_YAW_FEEDBACK_ID && data[0] == 0x9CU)) return 0U;
    assert(id < 0x300U);
    memcpy(tx[id], data, 8U);
    ++current_frames;
    return 0U;
}

static void feedback(uint32_t id, uint16_t count, uint8_t len)
{
    uint8_t data[8] = { LIB_HI_BYTE(count), LIB_LO_BYTE(count) };
    if (id == HERO_YAW_FEEDBACK_ID) {
        data[0] = 0x9CU;
        data[6] = LIB_LO_BYTE(count);
        data[7] = LIB_HI_BYTE(count);
    }
    rx[id](id, data, len);
}

static void all_feedback(uint16_t position, uint16_t yaw)
{
    feedback(EXTENSION_MOTOR_L_FEEDBACK_ID, 4000U - position, 8U);
    feedback(EXTENSION_MOTOR_R_FEEDBACK_ID, 4000U + position, 8U);
    feedback(EXTENSION_MOTOR_HIGH_L_FEEDBACK_ID, 4000U - position, 8U);
    feedback(EXTENSION_MOTOR_HIGH_R_FEEDBACK_ID, 4000U + position, 8U);
    feedback(HERO_PITCH_FEEDBACK_ID, HERO_PITCH_CENTER_COUNT, 8U);
    feedback(HERO_YAW_FEEDBACK_ID, yaw, 8U);
}

static void pc_delta(uint8_t len)
{
    uint8_t data[4] = { 100U, 0U, 156U, 255U };  /* +100 mrad, -100 mrad */
    rx[0x165U](0x165U, data, len);
}

static void cycle(int32_t extension_target)
{
    current_frames = 0U;
    memset(tx, 0xCC, sizeof(tx));
    for (unsigned i = 0; i < 4U; ++i) {
        app_armored_extension_1khz(extension_target);
        app_armored_gimbal_ctrl_1khz();
        ++now_ms;
    }
    assert(current_frames == 4U);
    assert(tx[HERO_YAW_FEEDBACK_ID][0] == 0xA1U);
}

static int16_t yaw_current(void)
{
    const uint8_t *frame = tx[HERO_YAW_FEEDBACK_ID];
    return (int16_t)(frame[4] | ((uint16_t)frame[5] << 8));
}

static int16_t dji_current(uint32_t id, unsigned slot)
{
    return (int16_t)(((uint16_t)tx[id][2U * slot] << 8) | tx[id][2U * slot + 1U]);
}

static void assert_stopped(void)
{
    assert(yaw_current() == 0 && dji_current(0x2FEU, 0) == 0);
    assert(dji_current(0x200U, 0) == 0 && dji_current(0x200U, 1) == 0);
    assert(dji_current(M3508_SEND_ID, 0) == 0 && dji_current(M3508_SEND_ID, 2) == 0);
}

static void test_manual(void)
{
    cycle(10000);
    assert_stopped();
    remote.source = APP_REMOTE_DBUS;
    remote.valid_axes = UINT8_MAX;
    remote.axis[APP_REMOTE_EXTENSION] = 1.0f;
    remote.axis[APP_REMOTE_LIFT] = 0.5f;
    remote.axis[APP_REMOTE_YAW] = 1.0f;
    remote.axis[APP_REMOTE_PITCH] = 1.0f;
    feedback(EXTENSION_MOTOR_HIGH_L_FEEDBACK_ID, 4000U, 8U);
    feedback(EXTENSION_MOTOR_HIGH_R_FEEDBACK_ID, 4000U, 7U);
    feedback(HERO_PITCH_FEEDBACK_ID, HERO_PITCH_CENTER_COUNT, 8U);
    feedback(HERO_YAW_FEEDBACK_ID, 33540U, 7U);
    cycle(10000);
    assert_stopped();

    all_feedback(0U, 33540U);
    cycle(10000);  /* HAL tick wraps here. */
    assert(motor_right.target_count == 546 && motor_left.target_count == -546);
    assert(motor_high_r.target_count == 273 && motor_high_l.target_count == -273);
    assert(dji_current(0x200U, 0) > 0 && dji_current(0x200U, 1) < 0);
    assert(dji_current(M3508_SEND_ID, 0) > 0 && dji_current(M3508_SEND_ID, 2) < 0);
    assert(yaw_current() < 0 && dji_current(0x2FEU, 0) < -3000);

    memset(remote.axis, 0, sizeof(remote.axis));
    cycle(10000);
    assert(motor_right.target_count == 546 && motor_high_r.target_count == 273);
    assert(yaw_current() < 0 && dji_current(0x2FEU, 0) < -3000);

    /* A broken axis is independent of its neighbours and never selects auto. */
    remote.valid_axes = (1U << APP_REMOTE_EXTENSION) | (1U << APP_REMOTE_PITCH);
    cycle(10000);
    assert(dji_current(M3508_SEND_ID, 0) == 0 && dji_current(M3508_SEND_ID, 2) == 0);
    assert(motor_right.target_count == 546 && dji_current(0x200U, 0) > 0);
    assert(yaw_current() == 0 && dji_current(0x2FEU, 0) < -3000);
    remote.valid_axes = (1U << APP_REMOTE_LIFT) | (1U << APP_REMOTE_YAW);
    remote.axis[APP_REMOTE_YAW] = -1.0f;
    remote.axis[APP_REMOTE_LIFT] = 1.0f;
    cycle(10000);
    assert(dji_current(0x200U, 0) == 0 && dji_current(0x200U, 1) == 0);
    assert(motor_high_r.target_count == 546 && dji_current(M3508_SEND_ID, 0) > 0);
    assert(yaw_current() > 0 && dji_current(0x2FEU, 0) == 0);
}

static void test_recovery_and_auto(void)
{
    remote.source = APP_REMOTE_STOP;
    all_feedback(300U, 34000U);
    cycle(10000);
    assert_stopped();
    remote.source = APP_REMOTE_CAN;
    cycle(10000);
    assert_stopped();
    memset(remote.axis, 0, sizeof(remote.axis));
    remote.source = APP_REMOTE_DBUS;
    remote.valid_axes = UINT8_MAX;
    cycle(10000);
    assert(motor_right.target_count == 300 && motor_high_r.target_count == 300);
    assert(dji_current(0x200U, 0) == 0 && dji_current(M3508_SEND_ID, 0) == 0);
    assert(yaw_current() == 0 && dji_current(0x2FEU, 0) == -3000);

    pc_delta(4U);  /* Manual mode must not queue a PC command. */
    remote.source = APP_REMOTE_AUTO;
    remote.valid_axes = 0;
    all_feedback(300U, 34000U);
    cycle(10000);
    assert(motor_right.target_count > 300 && motor_right.target_count < 310);
    assert(motor_high_r.target_count == 0 && dji_current(M3508_SEND_ID, 0) < 0);
    assert(yaw_current() == 0);
    pc_delta(3U);
    cycle(10000);
    assert(yaw_current() == 0);
    pc_delta(4U);
    cycle(10000);
    assert(yaw_current() > 0 && dji_current(0x2FEU, 0) < -3000);

    /* Changing source must release the previous target, even with both axes healthy. */
    pc_delta(4U);
    remote.source = APP_REMOTE_DBUS;
    remote.valid_axes = UINT8_MAX;
    all_feedback(300U, 34000U);
    app_armored_lift_set_target_count(800);
    cycle(10000);
    assert(motor_right.target_count == 300 && motor_high_r.target_count == 300);
    assert(dji_current(0x200U, 0) == 0 && dji_current(M3508_SEND_ID, 0) == 0);
    assert(yaw_current() == 0 && dji_current(0x2FEU, 0) == -3000);
    remote.axis[APP_REMOTE_YAW] = -1.0f;
    cycle(10000);
    assert(yaw_current() > 0);
    remote.source = APP_REMOTE_AUTO;
    remote.valid_axes = 0;
    cycle(10000);
    assert(motor_high_r.target_count == 800 && motor_high_l.target_count == -800);
    assert(motor_right.target_count >= 300 && motor_right.target_count < 310);
    assert(yaw_current() == 0 && dji_current(0x2FEU, 0) == -3000);

    app_armored_lift_set_target_count(-1);
    pc_delta(4U);
    remote.source = APP_REMOTE_STOP;
    cycle(10000);
    assert_stopped();
    pc_delta(4U);
    all_feedback(500U, 33540U);
    remote.source = APP_REMOTE_AUTO;
    cycle(500);
    assert(motor_high_r.target_count == 0 && motor_high_l.target_count == 0);
    assert(motor_right.target_count == 500 && dji_current(0x200U, 0) == 0);
    assert(yaw_current() == 0 && dji_current(0x2FEU, 0) == -3000);

    /* One missing motor stops its pair, while the other pair stays active. */
    now_ms += 20U;
    feedback(EXTENSION_MOTOR_L_FEEDBACK_ID, 3500U, 8U);
    feedback(EXTENSION_MOTOR_HIGH_L_FEEDBACK_ID, 3500U, 8U);
    feedback(EXTENSION_MOTOR_HIGH_R_FEEDBACK_ID, 4500U, 8U);
    feedback(HERO_PITCH_FEEDBACK_ID, HERO_PITCH_CENTER_COUNT, 8U);
    cycle(10000);
    assert(dji_current(0x200U, 0) == 0 && dji_current(0x200U, 1) == 0);
    assert(dji_current(M3508_SEND_ID, 0) < 0);
    assert(yaw_current() == 0 && dji_current(0x2FEU, 0) == 0);
    now_ms += 20U;
    cycle(10000);
    assert_stopped();
}

int main(void)
{
    drv_imu_t imu = {0};
    now_ms = UINT32_MAX - 9U;
    app_armored_extension_init();
    app_armored_gimbal_init(&imu);
    test_manual();
    test_recovery_and_auto();
    puts("PASS: Armored gimbal, extension, lift, feedback timeout and recovery");
    return 0;
}

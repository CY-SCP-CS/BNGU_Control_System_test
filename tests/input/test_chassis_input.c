/* Exercise the production control loops with a logical remote snapshot. */
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "App/common/input/app_input.h"
#include "App/common/communication/app_chassis_comm.h"
#include "App/Navigation/navigation_ctrl.h"
#include "App/Navigation/chassis.h"
#include "App/Armored/chassis/app_Armored_ctrl.h"
#include "App/Armored/chassis/app_Armored_mecanum.h"
#include "Bsp/bsp_tim.h"
#include "Drv/Drv_game_controller/drv_game_controller.h"

/* Compile the same production loop for each temporary wheel input setting. */
#ifndef ARMORED_TEMP_WHEEL_SOURCE
#define ARMORED_TEMP_WHEEL_SOURCE 1
#endif

static app_remote_t remote;
static uint16_t keys;
static uint32_t now_ms;
static app_chassis_comm_rx_t can_rx;
static drv_game_controller_buttons_t gamepad;
static bool can_read, gamepad_online, imu_online;
static unsigned gamepad_process_count;
static drv_imu_t imu;

const app_remote_t *app_remote_get(void) { return &remote; }
uint16_t app_input_read_keys(app_input_source_t source)
{
    assert(source == APP_INPUT_SOURCE_DBUS);
    return keys;
}
uint32_t bsp_tim_get_tick_ms(void) { return now_ms; }
uint8_t app_chassis_comm_read_rx(app_chassis_comm_rx_t *rx)
{
    if (can_read) *rx = can_rx;
    return can_read;
}
uint8_t drv_game_controller_uart_process(void) { ++gamepad_process_count; return 0U; }
uint8_t drv_game_controller_uart_read(drv_game_controller_buttons_t *out, uint32_t timeout_ms)
{
    assert(timeout_ms == 100U);
    if (gamepad_online) *out = gamepad;
    return gamepad_online;
}
uint8_t drv_imu_port_is_online(uint32_t timeout_ms)
{
    assert(timeout_ms == 20U);
    return imu_online;
}

/* Distinguish a zero velocity target from an explicit stop, and detect any double command. */
typedef enum { NONE, STOP, BODY, WORLD } output_t;
static output_t output;
static float vx, vy, wz;

uint8_t chassis_stop(void)
{
    assert(output == NONE);
    output = STOP;
    return 0U;
}
uint8_t chassis_ctrl_body(float x, float y, float w)
{
    assert(output == NONE);
    output = BODY;
    vx = x; vy = y; wz = w;
    return 0U;
}
uint8_t chassis_ctrl_world(float x, float y, float w, float yaw)
{
    assert(yaw == imu.euler.yaw);
    chassis_ctrl_body(x, y, w);
    output = WORLD;
    return 0U;
}
uint8_t mecanum_stop(void) { return chassis_stop(); }
uint8_t mecanum_ctrl_body(float x, float y, float w, float pitch)
{
    assert(pitch == 0.0f);
    return chassis_ctrl_body(x, y, w);
}
uint8_t mecanum_ctrl_world(float x, float y, float w, float yaw, float pitch)
{
    assert(pitch == 0.0f);
    return chassis_ctrl_world(x, y, w, yaw);
}

static void expect(output_t mode, float x, float y, float w)
{
    assert(output == mode);
    if (mode != STOP) {
        assert(fabsf(vx - x) < 1e-5f && fabsf(vy - y) < 1e-5f && fabsf(wz - w) < 1e-5f);
    }
    output = NONE;
}

static void nav(output_t mode, float x, float y, float w)
{
    const unsigned before = gamepad_process_count;
    for (uint8_t i = 1; i <= 5; ++i) navigation_ctrl_1khz(i);
    assert(gamepad_process_count == before + 1U);
    expect(mode, x, y, w);
}

static void armored(output_t mode, float x, float y, float w)
{
    for (unsigned i = 0; i < 4; ++i) app_armored_ctrl_1khz_temp();
    expect(mode, x, y, w);
}

static app_remote_t sticks(void)
{
    return (app_remote_t){
        .online = true, .source = APP_REMOTE_DBUS, .frame = APP_REMOTE_FRAME_BODY,
        .valid_axes = (1U << APP_REMOTE_VX) | (1U << APP_REMOTE_VY) | (1U << APP_REMOTE_OMEGA),
        .axis = {[APP_REMOTE_VX] = 0.5f, [APP_REMOTE_VY] = -0.25f, [APP_REMOTE_OMEGA] = -1.0f}
    };
}

static void test_navigation(void)
{
    navigation_ctrl_init(&imu);
    nav(STOP, 0, 0, 0);
    remote = sticks();
    nav(BODY, 3, -1.5f, -6);
    remote.frame = APP_REMOTE_FRAME_WORLD;
    nav(STOP, 0, 0, 0);  /* no IMU, no fallback to body */
    imu_online = true;
    nav(WORLD, 3, -1.5f, -6);
    imu.euler.yaw = NAN;
    nav(STOP, 0, 0, 0);
    imu.euler.yaw = 42.0f;
    remote.frame = APP_REMOTE_FRAME_HOLD;
    remote.valid_axes = 1U << APP_REMOTE_VX;
    remote.axis[APP_REMOTE_VY] = remote.axis[APP_REMOTE_OMEGA] = 0.0f;
    nav(WORLD, 3, 0, 0);
    remote.axis[APP_REMOTE_VX] = 0.0f;
    nav(WORLD, 0, 0, 0);
    remote.valid_axes = 1U << APP_REMOTE_YAW;
    nav(STOP, 0, 0, 0);

    remote.source = APP_REMOTE_GAMEPAD;
    nav(STOP, 0, 0, 0);
    gamepad = (drv_game_controller_buttons_t){.lx = 0.1f, .ly = -0.5f, .rx = 0.25f};
    gamepad_online = true;
    nav(WORLD, 3, 0, -1.5f);
    remote.frame = APP_REMOTE_FRAME_STOP;
    nav(STOP, 0, 0, 0);

    remote.source = APP_REMOTE_CAN; /* CAN uses body coordinates independently of S2. */
    can_read = true;
    nav(STOP, 0, 0, 0);
    can_rx.speed = (app_chassis_speed_cmd_t){1200, -400, -500, 0};
    can_rx.speed_is_valid = 1U;
    can_rx.speed_rx_tick_ms = UINT32_MAX - 50U;
    now_ms = can_rx.speed_rx_tick_ms + 99U;
    nav(BODY, 1.2f, -0.4f, -0.5f);
    ++now_ms;
    nav(STOP, 0, 0, 0);
    can_rx.speed_rx_tick_ms = now_ms;
    can_read = false;
    nav(STOP, 0, 0, 0);
    can_read = true;
    nav(BODY, 1.2f, -0.4f, -0.5f);
    can_rx.speed.vx = INT16_MIN;
    nav(STOP, 0, 0, 0);
    can_rx.speed.vx = 1200;

    remote = sticks();
    remote.frame = APP_REMOTE_FRAME_HOLD;
    nav(BODY, 3, -1.5f, -6);
    remote.source = APP_REMOTE_AUTO;
    nav(STOP, 0, 0, 0);
    remote = (app_remote_t){0};
    nav(STOP, 0, 0, 0);  /* fresh CAN/gamepad must not take over after DBUS loss */
}

static void test_armored(void)
{
    app_armored_ctrl_init_temp(&imu);
    /* Wheels run 2 ms after each 4 ms joint slot. */
    app_armored_ctrl_1khz_temp();
    app_armored_ctrl_1khz_temp();
    gamepad_online = false;
#if ARMORED_TEMP_WHEEL_SOURCE == 0
    armored_ctrl_temp.vx = 0.3f;
    armored(BODY, 0.3f, 0, 0);
#else
    armored(STOP, 0, 0, 0);
#endif
#if ARMORED_TEMP_WHEEL_SOURCE == 3
    remote.online = true;
    keys = APP_KEY_W;
    armored(STOP, 0, 0, 0); /* online but in stop position */
    remote = sticks();
    armored(BODY, 0.012f, 0, 0);
    armored(BODY, 0.024f, 0, 0);
    keys = 0U;
    armored(BODY, 0.012f, 0, 0);
    keys = APP_KEY_W;
    armored(BODY, 0.024f, 0, 0);
    remote.source = APP_REMOTE_STOP;
    armored(STOP, 0, 0, 0);
    remote.source = APP_REMOTE_DBUS;
    armored(BODY, 0.012f, 0, 0);
    remote.online = false;
    armored(STOP, 0, 0, 0);
    keys = APP_KEY_A;
    remote.online = true;
    armored(BODY, 0, 0.012f, 0);
#elif ARMORED_TEMP_WHEEL_SOURCE == 2
    gamepad = (drv_game_controller_buttons_t){.lx = -0.5f, .ly = 0.05f, .rx = 1.0f};
    gamepad_online = true;
    armored(STOP, 0, 0, 0);
    gamepad.lb = 1U;
    armored(BODY, 0, 0.5f, -2);
    gamepad.rb = 1U;
    armored(WORLD, 0, 0.5f, -2);
    imu_online = false;
    armored(STOP, 0, 0, 0);
    imu_online = true;
    app_armored_ctrl_init_temp(NULL);
    app_armored_ctrl_1khz_temp();
    app_armored_ctrl_1khz_temp();
    armored(STOP, 0, 0, 0);
    gamepad.rb = 0U;
    armored(BODY, 0, 0.5f, -2);
    gamepad_online = false;
    armored(STOP, 0, 0, 0);
#elif ARMORED_TEMP_WHEEL_SOURCE == 1
    remote = sticks();
    armored(BODY, 1.5f, -0.75f, -2);
    remote.frame = APP_REMOTE_FRAME_WORLD;
    imu_online = false;
    armored(STOP, 0, 0, 0);
    imu_online = true;
    armored(WORLD, 1.5f, -0.75f, -2);
    remote.frame = APP_REMOTE_FRAME_HOLD;
    armored(STOP, 0, 0, 0);
    remote.frame = APP_REMOTE_FRAME_STOP;
    armored(STOP, 0, 0, 0);
    remote.frame = APP_REMOTE_FRAME_BODY;
    remote.valid_axes = 1U << APP_REMOTE_OMEGA;
    remote.axis[APP_REMOTE_VX] = remote.axis[APP_REMOTE_VY] = 0.0f;
    armored(BODY, 0, 0, -2);
    remote.axis[APP_REMOTE_OMEGA] = 0.0f;
    armored(BODY, 0, 0, 0);
    remote.valid_axes = 0U;
    armored(STOP, 0, 0, 0);
    remote = sticks();
    remote.source = APP_REMOTE_GAMEPAD;
    armored(STOP, 0, 0, 0);
    remote = sticks();
    armored(BODY, 1.5f, -0.75f, -2);
    remote = (app_remote_t){0};
    armored(STOP, 0, 0, 0);
#endif
}

int main(void)
{
    imu.euler.yaw = 62.0f;
    test_navigation();
    test_armored();
    puts("PASS: navigation and armored chassis inputs");
    return 0;
}

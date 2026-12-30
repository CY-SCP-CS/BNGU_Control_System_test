/* Host test. Use tests/stubs_launcher before Self_core on the include path. */
#include "Bsp/bsp_can.h"
#include "App/Armored/gimbal/app_Armored_launcher.h"
#include "drv_motor.h"
#include "lib_math.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

#define MON launcher_debug.feeder.monitor
#define PARAM launcher_debug.feeder.param
#define FRICTION launcher_debug.friction
#define LEFT FRICTION.left_monitor
#define RIGHT FRICTION.right_monitor
CAN_HandleTypeDef hcan2;
static bsp_can_rx_callback_t receive;
static int frames;
static unsigned registered;

void bsp_can_rx_reg(CAN_HandleTypeDef *bus, uint32_t id, bsp_can_rx_callback_t callback)
{
    assert(bus == &hcan2 && (id == 0x205 || id == 0x207 || id == 0x208));
    assert(!receive || receive == callback);
    registered |= 1U << (id - 0x205);
    receive = callback;
}

uint8_t bsp_can_tx(CAN_HandleTypeDef *bus, uint32_t id, uint8_t *frame)
{
    assert(bus == &hcan2 && id == 0x1ff);
    assert((int16_t)((frame[0] << 8) | frame[1]) == MON.output_current);
    assert(frame[2] == 0 && frame[3] == 0);
    assert((int16_t)((frame[4] << 8) | frame[5]) == LEFT.output_current);
    assert((int16_t)((frame[6] << 8) | frame[7]) == RIGHT.output_current);
    ++frames;
    return 0;
}

static void sample(int count, int rpm)
{
    uint16_t angle = (8100 + count) & 8191;
    uint8_t data[8] = {LIB_HI_BYTE(angle), LIB_LO_BYTE(angle),
                       LIB_HI_BYTE(rpm), LIB_LO_BYTE(rpm), 0xff, 0xfe};
    receive(0x205, data, 8);
}

static void test_friction(void)
{
    uint8_t left[8] = {0};
    uint8_t right[8] = {0};
    FRICTION.left_param = (friction_param_t){
        .speed_kp = 10, .speed_ki = 250, .speed_max_iout = 10,
        .max_current = 40, .max_speed = 5,
    };
    FRICTION.right_param = FRICTION.left_param;
    receive(0x207, left, 8);
    receive(0x208, right, 7);
    launcher_ctrl(FEEDER_STEP, 10.0f);
    assert(!LEFT.output_current && !RIGHT.output_current);
    receive(0x208, right, 8);
    launcher_ctrl(FEEDER_STEP, 10.0f);
    assert(LEFT.target_speed == 5 && RIGHT.target_speed == -5);
    assert(LEFT.output_current == 40 && RIGHT.output_current == -40);
    assert(MON.output_current != 0);
    assert(frames == 0);  /* Only the upper scheduler sends frames. */
    launcher_frame_send_currents();
    left[3] = 30;
    receive(0x207, left, 8);
    launcher_ctrl(FEEDER_STEP, 2.0f);
    assert(LEFT.target_speed == 2 && RIGHT.target_speed == -2);
    assert(LEFT.actual_speed > 3 && RIGHT.actual_speed == 0);
    assert(LEFT.output_current < 0 && RIGHT.output_current == -22);
    launcher_ctrl(FEEDER_STEP, -10.0f);
    assert(LEFT.target_speed == -5 && RIGHT.target_speed == 5);
    launcher_ctrl(FEEDER_STEP, 0.0f);
    assert(!LEFT.output_current && !RIGHT.output_current);
    left[3] = 0;
    receive(0x207, left, 8);
    launcher_ctrl(FEEDER_STEP, -3.0f);
    assert(LEFT.output_current == -33 && RIGHT.output_current == 33);
    launcher_frame_send_currents();
    launcher_ctrl(FEEDER_STEP, 0.0f);
    FRICTION.right_param = (friction_param_t){
        .speed_kp = 3, .speed_ki = 0, .speed_max_iout = 0,
        .max_current = 20, .max_speed = 2,
    };
    launcher_ctrl(FEEDER_STEP, 10.0f);
    assert(LEFT.target_speed == 5 && RIGHT.target_speed == -2);
    assert(LEFT.output_current == 40 && RIGHT.output_current == -6);
    FRICTION.right_param.max_current = 4;
    launcher_ctrl(FEEDER_STEP, 10.0f);
    assert(LEFT.output_current == 40 && RIGHT.output_current == -4);
    FRICTION.right_param.speed_kp = NAN;
    launcher_ctrl(FEEDER_STEP, -10.0f);
    assert(!LEFT.output_current && !RIGHT.output_current);
    assert(frames == 2);
}

int main(void)
{
    launcher_init();
    assert(registered == 0x0d);
    launcher_ctrl(FEEDER_READY, 0.0f);
    assert(MON.state == 0 && MON.output_current == 0);
    /* Synthetic values solely for checking the state machine. */
    PARAM = (feeder_param_t){10, 100, 1, 20, 1, 25, 50, 0.001f, 0.01f};
    launcher_ctrl(FEEDER_READY, 0.0f);
    assert(MON.state == 0);
    sample(0, 0);
    launcher_ctrl(FEEDER_STEP, 0.0f);
    assert(MON.state == 0);
    sample(200, 0);
    launcher_ctrl(FEEDER_STOP, 0.0f);
    assert(MON.actual_angle > 0);
    sample(0, 0);
    launcher_ctrl(FEEDER_READY, 0.0f);
    assert(MON.state == 1 && MON.actual_angle == 0 && MON.feedback_current == -2);
    launcher_ctrl(FEEDER_STEP, 0.0f);
    assert(MON.state == 2 && fabsf(MON.target_speed - 0.1f) < 1e-5f);
    assert(MON.output_current > 0);
    test_friction();
    launcher_frame_send_currents();
    for (int i = 0; i < 20; ++i) launcher_ctrl(FEEDER_READY, 0.0f);
    assert(MON.state == 2 && MON.output_current == 50);
    const float step = LIB_PI / 3;
    for (int i = 1; i <= 6; ++i) {
        if (i > 1) {
            launcher_ctrl(FEEDER_READY, 0.0f);
            launcher_ctrl(FEEDER_STEP, 0.0f);
        }
        assert(MON.state == 2 && !MON.in_position);
        assert(fabsf(MON.target_angle - i * step) < 1e-5f);
        int end = (int)lroundf(i * 8192 * DRV_MOTOR_M3508_REDUCTION / 6);
        for (int j = end - 25000; j < end; j += 1000) sample(j, 200);
        sample(end, 200);
        for (int j = 0; j < 30; ++j) launcher_ctrl(FEEDER_STEP, 0.0f);
        assert(MON.state == 2 && MON.output_current < 0);
        launcher_frame_send_currents();
        sample(end, 0);
        for (int j = 0; j < 4; ++j) launcher_ctrl(FEEDER_STEP, 0.0f);
        assert(!MON.in_position);
        launcher_ctrl(FEEDER_STEP, 0.0f);
        assert(MON.in_position && MON.state == 1);
        for (int j = 0; j < 100; ++j) launcher_ctrl(FEEDER_STEP, 0.0f);
        assert(MON.state == 1 && fabsf(MON.target_angle - i * step) < 1e-5f);
    }
    launcher_ctrl(FEEDER_READY, 0.0f);
    launcher_ctrl(FEEDER_STEP, 0.0f);
    launcher_ctrl(FEEDER_STOP, 0.0f);
    assert(MON.state == 0 && MON.output_current == 0 && MON.target_speed == 0);
    launcher_frame_send_currents();
    assert(frames == 10);
    launcher_ctrl(FEEDER_STEP, 0.0f);
    assert(MON.state == 0);
    PARAM.speed_kp = NAN;
    launcher_ctrl(FEEDER_READY, 0.0f);
    assert(MON.state == 0);
    puts("PASS: six steps, hold, stop, direct dual wheel PI, shared CAN2 frame");
}

#include <assert.h>
#include <stdio.h>
#include "../../Self_core/App/common/communication/app_chassis_comm.c"
#include "../../Self_core/App/sentry/chassis/app_sentry_chassis.c"

static uint32_t now_ms;
uint32_t bsp_tim_get_tick_ms(void) { return now_ms; }

int main(void)
{
    app_chassis_speed_cmd_t cmd = { 1000, 0, 0, 0 };
    now_ms = UINT32_MAX - 50U;
    app_chassis_comm_init();
    app_sentry_chassis_init();
    app_sentry_chassis_ctrl();
    assert(s_motion_state.tar_speed.vx_speed == 0.0f);
    on_speed_cmd(APP_CHASSIS_CAN_ID_SPEED_CMD, (uint8_t *)&cmd, sizeof(cmd));
    now_ms += 99U;
    app_sentry_chassis_ctrl();
    assert(s_motion_state.tar_speed.vx_speed > 0.0f);
    on_speed_cmd(APP_CHASSIS_CAN_ID_SPEED_CMD, (uint8_t *)&cmd, 7U);
    ++now_ms;
    app_sentry_chassis_ctrl();
    assert(s_motion_state.tar_speed.vx_speed == 0.0f);
    for (unsigned i = 0; i < MOTOR_COUNT; ++i) {
        assert(s_motor_state.current[i] == 0);
    }
    on_speed_cmd(APP_CHASSIS_CAN_ID_SPEED_CMD, (uint8_t *)&cmd, sizeof(cmd));
    app_sentry_chassis_ctrl();
    assert(s_motion_state.tar_speed.vx_speed > 0.0f);
    puts("PASS: 100 ms timeout, short frame, tick wrap and recovery");
    return 0;
}

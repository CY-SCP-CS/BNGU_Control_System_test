/** 哨兵手动示例。S2 上挡使能，S1 切换 CH0 的用途。切挡前先回中。 */
#ifndef SENTRY_REMOTE_NO_WHEEL_H
#define SENTRY_REMOTE_NO_WHEEL_H

#if CURRENT_ROBOT != ROBOT_SENTRY || CURRENT_BOARD != BOARD_GIMBAL
#error "sentry_remote_no_wheel.h requires SENTRY_Gimbal"
#endif

static inline void app_remote_configure(app_remote_t *cmd, const drv_dbus_data_t *rc,
                                        drv_dbus_rx_status_t status)
{
    (void)status;
    cmd->source = drv_dbus_select(rc, RC_S2, APP_REMOTE_DBUS, APP_REMOTE_STOP, APP_REMOTE_STOP);
    if (cmd->source != APP_REMOTE_DBUS) return;

    const int mode = drv_dbus_select(rc, RC_S1, 1, -1, 0);
    if (mode > 0) BIND_AXIS(RC_CH0, VX,    1.0f, 15);
    if (mode < 0) BIND_AXIS(RC_CH0, OMEGA, 0.5f, 15);
    BIND_AXIS(RC_CH1, VY,    1.0f, 0);
    BIND_AXIS(RC_CH2, YAW,   1.0f, 0);
    BIND_AXIS(RC_CH3, PITCH, 1.0f, 0);
}
#endif

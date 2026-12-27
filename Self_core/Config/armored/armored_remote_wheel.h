/** 装甲车云台示例。只把伸缩换到滚轮，沿用原来的控制源、升降和云台操作。 */
#if CURRENT_ROBOT != ROBOT_HERO || CURRENT_BOARD != BOARD_GIMBAL
#error "armored_remote_wheel.h requires ARMORED_Gimbal"
#endif

static inline void app_remote_configure(app_remote_t *cmd, const drv_dbus_data_t *rc,
                                        drv_dbus_rx_status_t status)
{
    app_remote_configure_default(cmd, rc, status);
    if (cmd->source == APP_REMOTE_DBUS) {
        BIND_AXIS(RC_WHEEL, EXTENSION, 1.0f, 5);
    }
}

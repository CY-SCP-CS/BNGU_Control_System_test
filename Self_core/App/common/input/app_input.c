/** @file app_input.c  旧车组的控制指令适配。单独使用 DBUS 绑定无需依赖本模块。 */
#include "app_input.h"
#include "Config/remote_cfg.h"

static app_remote_t s_remote;
static drv_dbus_data_t s_frame;

void app_remote_update(void)
{
    const drv_dbus_rx_status_t status = drv_dbus_port_read_snapshot(&s_frame, NULL);
    const drv_dbus_data_t *rc = status == DRV_DBUS_VALID ? &s_frame : NULL;
    s_remote = (app_remote_t){.online = rc != NULL};
    app_remote_configure(&s_remote, rc, status);
    if (!app_remote_manual_data()) return;

    if (s_frame.keyboard.w) s_remote.keys |= APP_KEY_W;
    if (s_frame.keyboard.s) s_remote.keys |= APP_KEY_S;
    if (s_frame.keyboard.a) s_remote.keys |= APP_KEY_A;
    if (s_frame.keyboard.d) s_remote.keys |= APP_KEY_D;
}

const app_remote_t *app_remote_get(void)
{
    return &s_remote;
}

const drv_dbus_data_t *app_remote_manual_data(void)
{
    return s_remote.online && s_remote.source == APP_REMOTE_DBUS ? &s_frame : NULL;
}

uint16_t app_input_read_keys(app_input_source_t source)
{
    switch (source) {
    case APP_INPUT_SOURCE_DBUS:
        return app_input_read_dbus_keys();

    case APP_INPUT_SOURCE_VIDEO_LINK:
        return app_input_read_video_link_keys();

    default:
        return 0U;
    }
}

uint16_t app_input_read_dbus_keys(void)
{
    return s_remote.keys;
}

uint16_t app_input_read_video_link_keys(void)
{
    return 0U; /* 图传输入尚未接入，保持无按键状态。 */
}

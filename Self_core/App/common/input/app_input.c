//
// Created by 33140 on 2026/12/3.
//

/** 目前用来个给所有键盘输入转换成统一的键盘掩码 目前还没想好游戏手柄加不加 */
#include "app_input.h"
#include "drv_dbus.h"
#include "Drv/Drv_referee/drv_video_link.h"


uint16_t app_input_read_keys(app_input_source_t source)
{
    switch (source) {
    case APP_INPUT_SOURCE_DBUS:
        return app_input_read_dbus_keys();

    case APP_INPUT_SOURCE_VIDEO_LINK:
        return 0U;  /* 图传接入后在这里调用它的读取函数。 */

    default:
        return 0U;
    }
}

uint16_t app_input_read_dbus_keys(void)
{
    const drv_dbus_data_t *dbus = drv_dbus_port_get_data();
    uint16_t keys = 0U;

    if (!dbus) {
        return keys;
    }

    if (dbus->keyboard.w) { keys |= APP_KEY_W; }
    if (dbus->keyboard.s) { keys |= APP_KEY_S; }
    if (dbus->keyboard.a) { keys |= APP_KEY_A; }
    if (dbus->keyboard.d) { keys |= APP_KEY_D; }

    return keys;
}

uint16_t app_input_read_video_link_keys(void)
{
    return 0U; /* 图传输入尚未接入，保持无按键状态。 */
}

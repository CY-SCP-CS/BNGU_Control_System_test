/**
 * @file    drv_dbus.c
 * @brief   DBUS 遥控器数据解码实现 (纯逻辑层)
 */
#include "drv_dbus.h"
#include <string.h>

void drv_dbus_decode(const uint8_t buffer[DRV_DBUS_BUFFER_SIZE],
                     drv_dbus_data_t *data)
{
    memset(data, 0, sizeof(*data));

    /* ── 摇杆通道 ── */
    data->rc.ch[0] = buffer[0] | ((buffer[1] & 0x07) << 8);
    data->rc.ch[1] = ((buffer[1] & 0xF8) >> 3) | ((buffer[2] & 0x3F) << 5);
    data->rc.ch[2] = ((buffer[2] & 0xC0) >> 6) | (buffer[3] << 2)
                   | ((buffer[4] & 0x01) << 10);
    data->rc.ch[3] = ((buffer[4] & 0xFE) >> 1) | ((buffer[5] & 0x0F) << 7);

    /* ── 拨轮开关 ── */
    data->rc.s1 = (buffer[5] >> 6) & 0x03;
    data->rc.s2 = (buffer[5] >> 4) & 0x03;

    /* ── 鼠标 ── */
    data->mouse.x     = (int16_t)(buffer[6] | (buffer[7] << 8));
    data->mouse.y     = (int16_t)(buffer[8] | (buffer[9] << 8));
    data->mouse.z     = (int16_t)(buffer[10] | (buffer[11] << 8));
    data->mouse.left  = buffer[12];
    data->mouse.right = buffer[13];

    /* ── 键盘 ── */
    data->keyboard.w     = (buffer[14] >> 0) & 0x01;
    data->keyboard.s     = (buffer[14] >> 1) & 0x01;
    data->keyboard.a     = (buffer[14] >> 2) & 0x01;
    data->keyboard.d     = (buffer[14] >> 3) & 0x01;
    data->keyboard.q     = (buffer[14] >> 4) & 0x01;
    data->keyboard.e     = (buffer[14] >> 5) & 0x01;
    data->keyboard.shift = (buffer[14] >> 6) & 0x01;
    data->keyboard.ctrl  = (buffer[14] >> 7) & 0x01;

    /* ── 滚轮 ── */
    data->rc.rolling_wheel = (buffer[16] | (buffer[17] << 8));
}

/* 仅解析本次绑定使用的输入。越界值不能当成满幅指令。 */
static bool read_centered(const drv_dbus_data_t *data, drv_dbus_input_t input, int *value)
{
    if (!data) return false;
    int raw;
    switch (input) {
    case RC_CH0: case RC_CH1: case RC_CH2: case RC_CH3:
        raw = data->rc.ch[input - RC_CH0];
        break;
    case RC_WHEEL:
        raw = data->rc.rolling_wheel;
        break;
    case RC_S1: case RC_S2:
        switch (input == RC_S1 ? data->rc.s1 : data->rc.s2) {
        case DRV_DBUS_SWITCH_UP:     *value = DRV_DBUS_CHANNEL_RANGE; return true;
        case DRV_DBUS_SWITCH_MIDDLE: *value = 0; return true;
        case DRV_DBUS_SWITCH_DOWN:   *value = -DRV_DBUS_CHANNEL_RANGE; return true;
        default: return false;
        }
    default: return false;
    }
    *value = raw - DRV_DBUS_CHANNEL_CENTER;
    return *value >= -DRV_DBUS_CHANNEL_RANGE && *value <= DRV_DBUS_CHANNEL_RANGE;
}

bool drv_dbus_read_axis(const drv_dbus_data_t *data, drv_dbus_input_t input,
                        uint16_t deadzone, bool cut_only, float *value)
{
    int x;
    if (!value) return false;
    *value = 0.0f;
    if (!read_centered(data, input, &x) || deadzone >= DRV_DBUS_CHANNEL_RANGE) return false;
    const int magnitude = x < 0 ? -x : x;
    if (magnitude > deadzone) {
        const int cut = cut_only ? 0 : deadzone;
        const float norm = (float)(magnitude - cut) / (DRV_DBUS_CHANNEL_RANGE - cut);
        *value = x < 0 ? -norm : norm;
    }
    return true;
}

float drv_dbus_value(const drv_dbus_data_t *data, drv_dbus_input_t input)
{
    int x;
    return read_centered(data, input, &x) ? (float)x / DRV_DBUS_CHANNEL_RANGE : 0.0f;
}

/* 括号保留整数函数本身，避免展开头文件中的同名泛型宏。 */
int32_t (drv_dbus_select)(const drv_dbus_data_t *data, drv_dbus_input_t input,
                          int32_t up, int32_t middle, int32_t down)
{
    int x;
    if (!read_centered(data, input, &x)) return 0;
    if (x >= DRV_DBUS_CHANNEL_RANGE / 2) return up;
    if (x <= -DRV_DBUS_CHANNEL_RANGE / 2) return down;
    return middle;
}

float drv_dbus_selectf(const drv_dbus_data_t *data, drv_dbus_input_t input,
                       float up, float middle, float down)
{
    switch (drv_dbus_select(data, input, DRV_DBUS_SWITCH_UP, DRV_DBUS_SWITCH_MIDDLE, DRV_DBUS_SWITCH_DOWN)) {
    case DRV_DBUS_SWITCH_UP:     return up;
    case DRV_DBUS_SWITCH_MIDDLE: return middle;
    case DRV_DBUS_SWITCH_DOWN:   return down;
    default: return 0.0f;
    }
}

void drv_dbus_apply(const drv_dbus_data_t *data, const drv_dbus_binding_t *bindings, size_t count)
{
    if (!bindings) return;
    for (size_t i = 0; i < count; ++i) {
        const drv_dbus_binding_t *b = &bindings[i];
        if (b->target) *b->target = drv_dbus_value(data, b->input) * b->scale;
    }
}

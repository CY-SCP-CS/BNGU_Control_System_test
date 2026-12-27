/** @file remote_cfg.h  现有车组的操作习惯。直接绑定变量只需包含 drv_dbus.h。 */
#ifndef BNGU_REMOTE_CFG_H
#define BNGU_REMOTE_CFG_H

#include "board_cfg.h"
#include "robot_cfg.h"
#include "App/common/input/app_input.h"

_Static_assert(APP_REMOTE_AXIS_COUNT <= 8, "Widen app_remote_t.valid_axes");

/* 现有控制器接收归一化指令，并区分回中与未启用。 */
static inline void app_bind_axis(app_remote_t *cmd, const drv_dbus_data_t *rc,
                                 drv_dbus_input_t input, app_remote_axis_t axis,
                                 float gain, uint16_t deadzone)
{
    /* 装甲车云台原有角速度曲线仅切除死区，保持死区外的斜率。 */
    const bool cut_only = CURRENT_ROBOT == ROBOT_HERO && CURRENT_BOARD == BOARD_GIMBAL &&
                          (axis == APP_REMOTE_YAW || axis == APP_REMOTE_PITCH);
    /* 后绑定的输入覆盖之前的选择。RC_NONE 或无值时也要清除旧指令。 */
    float value;
    if (drv_dbus_read_axis(rc, input, deadzone, cut_only, &value)) {
        cmd->valid_axes |= 1U << axis;
    } else {
        cmd->valid_axes &= ~(1U << axis);
    }
    value *= gain;
    cmd->axis[axis] = value > 1.0f ? 1.0f : value < -1.0f ? -1.0f : value;
}

/* 本文件内的短写，输入、已有动作、倍率、死区。新变量可直接用 drv_dbus_value。 */
#define BIND_AXIS(input, action, gain, deadzone) \
    app_bind_axis(cmd, rc, input, APP_REMOTE_##action, gain, deadzone)

static inline void app_remote_configure_default(app_remote_t *cmd, const drv_dbus_data_t *rc,
                                                drv_dbus_rx_status_t status)
{
    (void)status;
#if CURRENT_ROBOT == ROBOT_SENTRY && CURRENT_BOARD == BOARD_GIMBAL
    /* 只有开机等待首帧时允许无遥控 CAN 启动。 */
    cmd->source = status == DRV_DBUS_WAITING ? APP_REMOTE_CAN :
        drv_dbus_select(rc, RC_S2, APP_REMOTE_DBUS, APP_REMOTE_CAN, APP_REMOTE_STOP);
    if (cmd->source != APP_REMOTE_DBUS) return;
    cmd->launcher = drv_dbus_select(rc, RC_S1, APP_REMOTE_LAUNCHER_OFF,
                                    APP_REMOTE_LAUNCHER_SPIN, APP_REMOTE_LAUNCHER_FEED);
    BIND_AXIS(RC_CH0,   VX,    1.0f, 0);
    BIND_AXIS(RC_CH1,   VY,    1.0f, 0);
    BIND_AXIS(RC_WHEEL, OMEGA, 1.0f, 0);
    BIND_AXIS(RC_CH2,   YAW,   1.0f, 0);
    BIND_AXIS(RC_CH3,   PITCH, 1.0f, 0);
#elif CURRENT_ROBOT == ROBOT_HERO && CURRENT_BOARD == BOARD_GIMBAL
    cmd->source = drv_dbus_select(rc, RC_S1, APP_REMOTE_DBUS, APP_REMOTE_AUTO, APP_REMOTE_AUTO);
    if (cmd->source != APP_REMOTE_DBUS) return;
    BIND_AXIS(RC_CH0, EXTENSION, 1.0f, 5);
    BIND_AXIS(RC_CH1, LIFT,      1.0f, 5);
    BIND_AXIS(RC_CH2, YAW,       1.0f, 5);
    BIND_AXIS(RC_CH3, PITCH,     1.0f, 3);
#elif CURRENT_ROBOT == ROBOT_HERO && CURRENT_BOARD == BOARD_CHASSIS
    cmd->source = drv_dbus_select(rc, RC_S1, APP_REMOTE_STOP, APP_REMOTE_DBUS, APP_REMOTE_STOP);
    cmd->frame = drv_dbus_select(rc, RC_S2, APP_REMOTE_FRAME_WORLD, APP_REMOTE_FRAME_BODY, APP_REMOTE_FRAME_STOP);
    if (cmd->frame == APP_REMOTE_FRAME_STOP) cmd->source = APP_REMOTE_STOP;
    if (cmd->source != APP_REMOTE_DBUS) return;
    BIND_AXIS(RC_CH3, VX,     1.0f, 15);
    BIND_AXIS(RC_CH2, VY,    -1.0f, 15);
    BIND_AXIS(RC_CH0, OMEGA, -1.0f, 15);
#elif CURRENT_ROBOT == ROBOT_NAVIGATION && CURRENT_BOARD == BOARD_CHASSIS
    cmd->source = drv_dbus_select(rc, RC_S1, APP_REMOTE_GAMEPAD, APP_REMOTE_DBUS, APP_REMOTE_CAN);
    cmd->frame = cmd->source == APP_REMOTE_CAN ? APP_REMOTE_FRAME_BODY :
        drv_dbus_select(rc, RC_S2, APP_REMOTE_FRAME_WORLD, APP_REMOTE_FRAME_BODY, APP_REMOTE_FRAME_HOLD);
    if (cmd->frame == APP_REMOTE_FRAME_STOP) cmd->source = APP_REMOTE_STOP;
    if (cmd->source != APP_REMOTE_DBUS) return;
    BIND_AXIS(RC_CH3, VX,     1.0f, 0);
    BIND_AXIS(RC_CH2, VY,    -1.0f, 0);
    BIND_AXIS(RC_CH0, OMEGA, -1.0f, 0);
#else
    (void)cmd;
    (void)rc;
#endif
}

/* 独立配置可调用默认映射后只覆盖个别动作，也可以自行定义整套操作。 */
#ifdef BNGU_REMOTE_PROFILE_HEADER
#include BNGU_REMOTE_PROFILE_HEADER
#else
#define app_remote_configure app_remote_configure_default
#endif
#undef BIND_AXIS
#endif

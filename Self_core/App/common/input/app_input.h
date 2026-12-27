/** @file app_input.h  供控制层使用的遥控指令和键盘接口。 */
#ifndef BNGU_CONTROL_SYSTEM_APP_INPUT_H
#define BNGU_CONTROL_SYSTEM_APP_INPUT_H

#include "Drv/Drv_dbus/drv_dbus.h"

enum {
    APP_KEY_W     = 1U << 0,
    APP_KEY_S     = 1U << 1,
    APP_KEY_A     = 1U << 2,
    APP_KEY_D     = 1U << 3,
};

typedef enum {
    APP_INPUT_SOURCE_NONE = 0,
    APP_INPUT_SOURCE_DBUS,
    APP_INPUT_SOURCE_VIDEO_LINK,
} app_input_source_t;

/** 各车组只消费自己支持的来源。零初始化始终代表停止。 */
typedef enum {
    APP_REMOTE_STOP = 0,
    APP_REMOTE_DBUS,
    APP_REMOTE_CAN,
    APP_REMOTE_GAMEPAD,
    APP_REMOTE_AUTO,       /* 装甲车上板的 PC 目标和位置轨迹 */
} app_remote_source_t;

typedef enum {
    APP_REMOTE_FRAME_STOP = 0,
    APP_REMOTE_FRAME_BODY,
    APP_REMOTE_FRAME_WORLD,
    APP_REMOTE_FRAME_HOLD, /* 导航车保持上一次坐标系 */
} app_remote_frame_t;

typedef enum {
    APP_REMOTE_LAUNCHER_OFF = 0,
    APP_REMOTE_LAUNCHER_SPIN,
    APP_REMOTE_LAUNCHER_FEED,
} app_remote_launcher_t;

/** 现有车组共用的指令字段。驱动可直接绑定其他变量。 */
typedef enum {
    APP_REMOTE_VX = 0,
    APP_REMOTE_VY,
    APP_REMOTE_OMEGA,
    APP_REMOTE_YAW,
    APP_REMOTE_PITCH,
    APP_REMOTE_EXTENSION,
    APP_REMOTE_LIFT,
    APP_REMOTE_AXIS_COUNT
} app_remote_axis_t;

typedef struct {
    app_remote_source_t source;
    app_remote_frame_t frame;
    app_remote_launcher_t launcher;
    float axis[APP_REMOTE_AXIS_COUNT]; /* [-1, 1]，物理单位及限速由机构决定 */
    uint16_t keys;                     /* 同一帧的 APP_KEY_* 掩码 */
    uint8_t valid_axes;                /* 区分有效回中和未启用 */
    bool online;                       /* 已收到完整帧，不代表已使能 */
} app_remote_t;

static inline bool app_remote_axis_valid(const app_remote_t *remote, app_remote_axis_t axis)
{
    return remote && (unsigned)axis < APP_REMOTE_AXIS_COUNT
        && (remote->valid_axes & (1U << axis)) != 0U;
}

/** 在 1 kHz 控制调度开始时刷新一次，各机构在本周期共享同一帧。 */
void app_remote_update(void);

/** 仅供控制调度读取，始终非空。指针指向的内容在下次刷新时更新。 */
const app_remote_t *app_remote_get(void);

/** 本周期手动输入，其他控制源或离线时为 NULL。每周期重新获取，直接传给驱动绑定接口。 */
const drv_dbus_data_t *app_remote_manual_data(void);

/**
 * @brief 读取指定输入源的键盘状态，并返回统一的 APP_KEY_* 掩码。
 * @param source 本次要读取的输入源。
 * @return 当前按下的已映射键的位掩码组合。未指定可用输入源、无可用快照，
 *         或没有已映射键按下时返回 0。
 */
uint16_t app_input_read_keys(app_input_source_t source);

/**
 * @brief 将 DBUS 快照中的按键状态转换为统一的 APP_KEY_* 掩码。
 * @return 当前按下的已映射键的位掩码组合。没有可用快照或没有已映射键按下时返回 0。
 */
uint16_t app_input_read_dbus_keys(void);

/**
 * @brief 读取图传链路键鼠数据，转换成统一的 APP_KEY_* 掩码。（还没写）
 * @return 当前按下的已映射键的位掩码组合。没有可用快照或没有已映射键按下时返回 0。
 */
uint16_t app_input_read_video_link_keys(void);
#endif // BNGU_CONTROL_SYSTEM_APP_INPUT_H

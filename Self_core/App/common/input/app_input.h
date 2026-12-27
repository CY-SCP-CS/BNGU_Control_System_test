//
// Created by 33140 on 2026/12/3.
//

#ifndef BNGU_CONTROL_SYSTEM_APP_INPUT_H
#define BNGU_CONTROL_SYSTEM_APP_INPUT_H

#include <stdint.h>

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
} app_input_source_t; //具体源类型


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

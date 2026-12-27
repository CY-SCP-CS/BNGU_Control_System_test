//
// Created by 33140 on 2026/11/25.
//

#ifndef BNGU_CONTROL_SYSTEM_DRV_VIDEO_LINK_H
#define BNGU_CONTROL_SYSTEM_DRV_VIDEO_LINK_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define DRV_VIDEO_LINK_VT03_FRAME_SIZE 21U

/** @brief 图传链路解码后的键鼠数据。 */
typedef struct {
    int32_t mouse_x;           /**< 鼠标横向速度，负值向左。 */
    int32_t mouse_y;           /**< 鼠标纵向速度，保留来源协议的符号。 */
    int32_t mouse_z;           /**< 滚轮速度，负值向后。 */
    bool left_button_down;
    bool right_button_down;
    uint32_t keyboard_value;  /**< 键盘按键位掩码，协议定义 bit 0～15。 */
    bool mid_button_down;
} drv_video_link_keyboard_mouse_t;

/** @brief VT03 串口遥控帧解码后的数据。 */
typedef struct {
    uint16_t channels[4];      /**< 依次为右摇杆横/纵、左摇杆纵/横，中心为 1024。 */
    uint16_t wheel;            /**< 拨轮原始值，中心为 1024。 */
    uint8_t mode_switch;       /**< 档位开关，C=0、N=1、S=2。 */
    bool pause_down;
    bool custom_left_down;
    bool custom_right_down;
    bool trigger_down;
    drv_video_link_keyboard_mouse_t keyboard_mouse;
} drv_video_link_vt03_data_t;

/**
 * @brief 解码一帧完整的 VT03 串口遥控数据。
 * @param frame 从 A9 53 帧头开始的字节数组。
 * @param length 字节数，必须为 DRV_VIDEO_LINK_VT03_FRAME_SIZE。
 * @param data 解码结果。
 * @return 长度、帧头和 CRC 校验通过时返回 true，失败时保留原有结果。
 */
bool drv_video_link_decode_vt03_frame(const uint8_t *frame, size_t length,
                                      drv_video_link_vt03_data_t *data);

/**
 * @brief 解码一条完整的 KeyboardMouseControl Protobuf 消息负载。
 * @param payload 自定义终端消息负载，长度为 0 时允许传 NULL。
 * @param length 负载字节数。
 * @param data 解码结果。未发送的字段取默认值 0 或 false。
 * @return 成功返回 true，失败返回 false，失败时保留原有结果。
 */
bool drv_video_link_decode_keyboard_mouse(const uint8_t *payload, size_t length,
                                          drv_video_link_keyboard_mouse_t *data);

#endif // BNGU_CONTROL_SYSTEM_DRV_VIDEO_LINK_H

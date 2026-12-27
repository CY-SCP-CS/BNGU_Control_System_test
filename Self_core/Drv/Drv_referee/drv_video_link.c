//
// Created by 33140 on 2026/11/25.
//

#include "drv_video_link.h"

/* VT03 官方示例的 CRC16，初值为 0xFFFF，按最低位先计算。 */
static uint16_t calc_vt03_crc16(const uint8_t *data, size_t length)
{
    uint16_t crc = 0xFFFFU;

    while (length--) {
        crc ^= *data++;
        for (unsigned int bit = 0; bit < 8U; ++bit) {
            crc = (crc & 1U) ? (uint16_t)((crc >> 1) ^ 0x8408U) : (uint16_t)(crc >> 1);
        }
    }

    return crc;
}

static uint16_t read_le16(const uint8_t *bytes)
{
    return (uint16_t)((uint16_t)bytes[0] | ((uint16_t)bytes[1] << 8));
}

static int32_t read_signed_le16(const uint8_t *bytes)
{
    const int32_t value = read_le16(bytes);
    return (value > INT16_MAX) ? value - 0x10000 : value;
}

bool drv_video_link_decode_vt03_frame(const uint8_t *frame, size_t length,
                                      drv_video_link_vt03_data_t *data)
{
    if (frame == NULL || data == NULL || length != DRV_VIDEO_LINK_VT03_FRAME_SIZE) {
        return false;
    }

    if (frame[0] != 0xA9U || frame[1] != 0x53U) {
        return false;
    }

    /* 官方校验示例对帧头及数据计算 CRC16，帧尾低字节在前。 */
    const size_t crc_offset = DRV_VIDEO_LINK_VT03_FRAME_SIZE - 2U;
    if (calc_vt03_crc16(frame, crc_offset) != read_le16(frame + crc_offset)) {
        return false;
    }

    /* 把帧头后的 8 字节拼成一个整数，下方位移从帧的第 16 位算起。 */
    uint64_t remote_bits = 0;
    for (unsigned int i = 0; i < 8U; ++i) {
        remote_bits |= (uint64_t)frame[2U + i] << (8U * i);
    }

    *data = (drv_video_link_vt03_data_t){
        .channels = {
            (uint16_t)(remote_bits & 0x7FFU),
            (uint16_t)((remote_bits >> 11) & 0x7FFU),
            (uint16_t)((remote_bits >> 22) & 0x7FFU),
            (uint16_t)((remote_bits >> 33) & 0x7FFU),
        },
        .wheel = (uint16_t)((remote_bits >> 49) & 0x7FFU),
        .mode_switch = (uint8_t)((remote_bits >> 44) & 0x03U),
        .pause_down = ((remote_bits >> 46) & 1U) != 0U,
        .custom_left_down = ((remote_bits >> 47) & 1U) != 0U,
        .custom_right_down = ((remote_bits >> 48) & 1U) != 0U,
        .trigger_down = ((remote_bits >> 60) & 1U) != 0U,
        .keyboard_mouse = {
            .mouse_x = read_signed_le16(frame + 10),
            .mouse_y = read_signed_le16(frame + 12),
            .mouse_z = read_signed_le16(frame + 14),
            .left_button_down = (frame[16] & 0x03U),
            .right_button_down = (frame[16] & 0x0CU),
            .keyboard_value = read_le16(frame + 17),
            .mid_button_down = (frame[16] & 0x30U),
        },
    };

    return true;
}

static bool read_varint(const uint8_t *payload, size_t length, size_t *offset,
                        uint64_t *result)
{
    uint64_t value = 0;

    for (unsigned int shift = 0; shift < 64 && *offset < length; shift += 7) {
        const uint8_t byte = payload[(*offset)++];
        if (shift == 63 && byte > 1U) {return false;}

        value |= (uint64_t)(byte & 0x7FU) << shift;
        if ((byte & 0x80U) == 0U) {
            *result = value;
            return true;
        }
    }

    return false;
}

static bool skip_unknown_field(const uint8_t *payload, size_t length, size_t *offset,
                               uint32_t wire_type)
{
    uint64_t size;

    switch (wire_type) {
    case 0: /* varint 变长整数*/
        return read_varint(payload, length, offset, &size);
    case 1: /* fixed64 */
        size = 8;
        break;
    case 2: /* length-delimited 带长度的数据 */
        if (!read_varint(payload, length, offset, &size)) {
            return false;
        }
        break;
    case 5: /* fixed32 */
        size = 4;
        break;
    default:
        return false;
    }

    if (size > length - *offset) {
        return false;
    }

    *offset += (size_t)size;
    return true;
}

static int32_t decode_int32(uint64_t value)
{
    /* Protobuf int32 uses sign extension for negative values. */
    const uint32_t bits = (uint32_t)value;
    if (bits <= INT32_MAX) {
        return (int32_t)bits;
    }

    return -1 - (int32_t)(UINT32_MAX - bits);
}

bool drv_video_link_decode_keyboard_mouse(const uint8_t *payload, size_t length,
                                          drv_video_link_keyboard_mouse_t *data)
{
    if (data == NULL || (payload == NULL && length != 0U)) {
        return false;
    }

    drv_video_link_keyboard_mouse_t decoded = {0};
    size_t offset = 0;

    while (offset < length) {
        uint64_t tag;
        /* 小于 8 表示字段编号为 0，标签最多占 32 位。 */
        if (!read_varint(payload, length, &offset, &tag) || tag < 8U || tag > UINT32_MAX) {
            return false;
        }

        const uint32_t field_number = (uint32_t)tag >> 3;
        const uint32_t wire_type = (uint32_t)tag & 7U;
        if (field_number > 7U) {
            if (!skip_unknown_field(payload, length, &offset, wire_type)) {
                return false;
            }
            continue;
        }

        uint64_t value;
        if (wire_type != 0U || !read_varint(payload, length, &offset, &value)) {
            return false;
        }

        switch (field_number) {
        case 1:
            decoded.mouse_x = decode_int32(value);
            break;
        case 2:
            decoded.mouse_y = decode_int32(value);
            break;
        case 3:
            decoded.mouse_z = decode_int32(value);
            break;
        case 4:
            decoded.left_button_down = (value != 0U);
            break;
        case 5:
            decoded.right_button_down = (value != 0U);
            break;
        case 6:
            decoded.keyboard_value = (uint32_t)value;
            break;
        case 7:
            decoded.mid_button_down = (value != 0U);
            break;
        }
    }

    *data = decoded;
    return true;
}

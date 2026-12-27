#ifndef DRV_REFEREE_CRC16_H
#define DRV_REFEREE_CRC16_H

#include <stddef.h>
#include <stdint.h>

/* 裁判系统和 VT03 官方校验示例使用的 CRC16，低位先处理。 */
static inline uint16_t drv_referee_crc16(const uint8_t *data, size_t length)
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

#endif

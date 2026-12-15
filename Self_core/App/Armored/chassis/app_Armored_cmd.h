//
// Created by 33140 on 2026/12/3.
//

#ifndef BNGU_CONTROL_SYSTEM_APP_ARMORED_CMD_H
#define BNGU_CONTROL_SYSTEM_APP_ARMORED_CMD_H

#include <stdint.h>

/** 离散请求，只在触发那一拍置位。 */
typedef enum {
    ARMORED_REQ_STAND          = 1U << 0,
    ARMORED_REQ_SIT            = 1U << 1,
    ARMORED_REQ_MIT_START      = 1U << 2,
    ARMORED_REQ_MIT_NEXT       = 1U << 3,
    ARMORED_REQ_TOGGLE_FRAME   = 1U << 4,
    ARMORED_REQ_ATTITUDE_RESET = 1U << 5,
} armored_req_t;

/** 操作手意图，不包含底盘状态。 */
typedef struct {
    uint8_t valid;       // 输入源在线
    float vx;            // m/s，未做斜坡
    float vy;            // m/s
    float wz;            // rad/s
    float height_rate;   // mm/s
    float pitch_rate;    // deg/s
    float roll_rate;     // deg/s
    uint32_t req;        // armored_req_t 组合
} armored_cmd_t;

#endif // BNGU_CONTROL_SYSTEM_APP_ARMORED_CMD_H

//
// Created by 33140 on 2026/11/29.
//

#ifndef BNGU_CONTROL_SYSTEM_APP_ARMORED_EXTENSION_CTRL_H
#define BNGU_CONTROL_SYSTEM_APP_ARMORED_EXTENSION_CTRL_H

#include <stdint.h>
#include "Drv/Drv_motor/drv_motor.h"
#include "Lib/Lib_pid/lib_pid.h"

typedef struct {
    drv_motor_data_t motor_data;
    lib_pid_t speed_loop;
    lib_pid_t position_loop;
    uint16_t feedback_id;
    int16_t send_current;
    float tar_omega_speed;         //rad/s
    int32_t position_count;        // 跨圈展开后的累计计数
    float   position_mm;     // 相对手动零点的滑块位移，伸出为正
    uint8_t encoder_initialized;
    int32_t target_count;          // 本侧电机的位置目标，与 position_count 同方向
} app_extension_motor_t;
void app_armored_extension_init(void);
// 设置升降架非遥控模式的位置目标，仅计算目标，不驱动升降架。
void app_armored_lift_set_target_count(int32_t target_count);
extern void app_armored_extension_1khz(int32_t target_count);
extern app_extension_motor_t motor_left;
extern app_extension_motor_t motor_right;
extern app_extension_motor_t motor_high_l;
extern app_extension_motor_t motor_high_r;
#endif // BNGU_CONTROL_SYSTEM_APP_ARMORED_EXTENSION_CTRL_H

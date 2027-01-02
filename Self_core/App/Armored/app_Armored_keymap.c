//
// Created by 33140 on 2026/12/3.
//

#include "app_Armored_keymap.h"
#include "App/common/input/app_input.h"
#include "Lib/Lib_math/lib_math.h"

#include <math.h>
#include <stddef.h>

#define DBUS_CHASSIS_MAX_MPS   3.0f
#define DBUS_CHASSIS_DEADZONE  15.0f
#define DBUS_GANTRY_DEADZONE   5.0f
#define DBUS_GANTRY_MAX_SPEED_RPM 1000.0f  // 遥控器满杆时伸缩和升降的请求转速
#define DBUS_SERVO_P1_OPEN_US   500U
#define DBUS_SERVO_P1_CLOSE_US     1350U
#define DBUS_SERVO_P2_OPEN_US   800U
#define DBUS_SERVO_P2_CLOSE_US     1550U
#define DBUS_GIMBAL_DEADBAND   5.0f
#define DBUS_YAW_RATE_DPS      175.0f
#define DBUS_PITCH_RATE_DPS    (3500.0f * 360.0f / 8192.0f)

/* 底盘和龙门架均从死区边缘连续映射到满杆。 */
static float linear_stick(uint16_t channel, float deadzone)
{
    const float centered = (float)channel - DRV_DBUS_CHANNEL_CENTER;
    const float magnitude = lib_remap_clamp(fabsf(centered), deadzone,
                                            DRV_DBUS_CHANNEL_RANGE, 0.0f, 1.0f);
    return copysignf(magnitude, centered);
}

/* 云台沿用测试入口的死区和满杆速率。 */
static float gimbal_stick(uint16_t channel)
{
    const float centered = (float)channel - DRV_DBUS_CHANNEL_CENTER;
    return fabsf(centered) <= DBUS_GIMBAL_DEADBAND ? 0.0f
        : lib_clamp(centered / DRV_DBUS_CHANNEL_RANGE, -1.0f, 1.0f);
}

void armored_keymap_dbus_update(const drv_dbus_data_t *dbus, armored_cmd_t *out)
{
    if (out == NULL) {return;}

    /* 每次重建整车命令，避免停用后沿用上一周期的速度或请求。 */
    *out = (armored_cmd_t){0};
    if (dbus == NULL) {return;}
    out->valid = 1U;
    /* 停止优先于小电脑。全零命令请求两轴零电流，舵机不更新。 */
    if ((dbus->rc.s1 == DRV_DBUS_SWITCH_UP && dbus->rc.s2 == DRV_DBUS_SWITCH_UP) ||
        (dbus->rc.s2 != DRV_DBUS_SWITCH_UP && dbus->rc.s2 != DRV_DBUS_SWITCH_MIDDLE &&
         dbus->rc.s2 != DRV_DBUS_SWITCH_DOWN) ||
        (dbus->rc.s1 != DRV_DBUS_SWITCH_UP && dbus->rc.s1 != DRV_DBUS_SWITCH_MIDDLE &&
         dbus->rc.s1 != DRV_DBUS_SWITCH_DOWN)) {
        return;
    }

    /* S1 上挡独占舵机；中、下挡均由遥控器直接给出机构使能。 */
    if (dbus->rc.s1 == DRV_DBUS_SWITCH_UP) {
        const bool open = dbus->rc.s2 == DRV_DBUS_SWITCH_MIDDLE;
        out->servo.enable = 1U;
        out->servo.pulse1_us = open ? DBUS_SERVO_P1_OPEN_US : DBUS_SERVO_P1_CLOSE_US;
        out->servo.pulse2_us = open ? DBUS_SERVO_P2_OPEN_US : DBUS_SERVO_P2_CLOSE_US;
    } else if (dbus->rc.s2 != DRV_DBUS_SWITCH_UP) {
        out->launcher.friction_enable = 1U;
        out->launcher.feeder_enable = dbus->rc.s2 == DRV_DBUS_SWITCH_DOWN;
    }

    /* 左杆在小电脑模式下仍控制底盘平移。 */
    out->chassis.enable = 1U;
    out->chassis.vx = DBUS_CHASSIS_MAX_MPS * linear_stick(dbus->rc.ch[3], DBUS_CHASSIS_DEADZONE);
    out->chassis.vy = -DBUS_CHASSIS_MAX_MPS * linear_stick(dbus->rc.ch[2], DBUS_CHASSIS_DEADZONE);

    if (dbus->rc.s1 == DRV_DBUS_SWITCH_DOWN) {
        out->gimbal.enable = 1U;
        out->source = ARMORED_SOURCE_PC;
        return;
    }

    /* 两个手动档均使能云台与龙门架，未分配右杆的机构以零速保持目标。 */
    out->source = ARMORED_SOURCE_DBUS;
    out->gimbal.enable = 1U;
    out->extension.mode = ARMORED_GANTRY_RATE;
    out->lift.mode = ARMORED_GANTRY_RATE;
    if (dbus->rc.s1 == DRV_DBUS_SWITCH_UP) {
        /* wz 和 follow_gimbal 保持零。CH0 增大伸出，CH1 增大上升。 */
        out->extension.speed_rpm = DBUS_GANTRY_MAX_SPEED_RPM * linear_stick(dbus->rc.ch[0], DBUS_GANTRY_DEADZONE);
        out->lift.speed_rpm = DBUS_GANTRY_MAX_SPEED_RPM * linear_stick(dbus->rc.ch[1], DBUS_GANTRY_DEADZONE);
        return;
    }

    out->chassis.follow_gimbal = 1U;
    out->gimbal.yaw_rate_dps = -DBUS_YAW_RATE_DPS * gimbal_stick(dbus->rc.ch[0]);
    /* 上推仍抬头，对应负的 Pitch 角速度。 */
    out->gimbal.pitch_rate_dps = -DBUS_PITCH_RATE_DPS * gimbal_stick(dbus->rc.ch[1]);
}

void armored_keymap_update(uint16_t keys, armored_cmd_t *out)
{
    const int forward = ((keys & APP_KEY_W) != 0U)
                      - ((keys & APP_KEY_S) != 0U);
    const int left = ((keys & APP_KEY_A) != 0U)
                   - ((keys & APP_KEY_D) != 0U);

    float speed_mps = 1.6f;
    if (forward != 0 && left != 0) {
        speed_mps *= 0.70710678f;
    }

    *out = (armored_cmd_t){
        .chassis = {
            .vx = forward * speed_mps,
            .vy = left * speed_mps,
        },
    };
}

void armored_keymap_read_cmd_tmp(armored_cmd_t *out)
{
    const uint16_t keys = app_input_read_keys(APP_INPUT_SOURCE_DBUS);
    armored_keymap_update(keys, out);
}

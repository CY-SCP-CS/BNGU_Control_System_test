//
// Created by 33140 on 2026/12/3.
//

#ifndef BNGU_CONTROL_SYSTEM_APP_ARMORED_KEYMAP_H
#define BNGU_CONTROL_SYSTEM_APP_ARMORED_KEYMAP_H

#include "app_Armored_cmd.h"
#include "Drv/Drv_dbus/drv_dbus.h"

/**
 * @brief 将一帧 DBUS 快照映射为完整的整车命令（第一版）。
 * @param dbus 驱动层已校验的只读快照，传入 NULL 时清空命令。
 * @param out 待更新的命令实例，传入 NULL 时直接返回。
 * @note valid 仅表示取得 DBUS 快照。双上挡或任一拨杆非法时请求停止，舵机保持原脉宽。
 *       使能时左杆控制车体系平移。S1 上挡右杆控制龙门架，S2 中挡开舵机、下挡关舵机。
 *       S1 中挡右杆控制云台，底盘跟随；S1 下挡由小电脑控制旋转和云台。
 *       S1 中、下挡均不更新舵机，S2 上挡关闭加速轮和拨盘，中挡仅开启加速轮，下挡同时开启两者。
 */
void armored_keymap_dbus_update(const drv_dbus_data_t *dbus, armored_cmd_t *out);

/**
 * @brief 临时的按键读取，换成操作手意图
 * @param out 接收操作手意图结构体
 */
void armored_keymap_read_cmd_tmp(armored_cmd_t *out);

#endif // BNGU_CONTROL_SYSTEM_APP_ARMORED_KEYMAP_H

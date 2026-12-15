//
// Created by 33140 on 2026/12/3.
//

#ifndef BNGU_CONTROL_SYSTEM_APP_ARMORED_KEYMAP_H
#define BNGU_CONTROL_SYSTEM_APP_ARMORED_KEYMAP_H

#include "App/Armored/chassis/app_Armored_cmd.h"

/**
 * @brief 临时的按键读取，换成操作手意图
 * @param out 接收操作手意图结构体
 */
void armored_keymap_read_cmd_tmp(armored_cmd_t *out);

#endif // BNGU_CONTROL_SYSTEM_APP_ARMORED_KEYMAP_H

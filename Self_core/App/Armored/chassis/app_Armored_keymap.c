//
// Created by 33140 on 2026/12/3.
//

#include "app_Armored_keymap.h"
#include "App/common/input/app_input.h"
#include "App/Armored/chassis/app_Armored_cmd.h"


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
        .vx = forward * speed_mps,
        .vy = left * speed_mps,
    };
}

void armored_keymap_read_cmd_tmp(armored_cmd_t *out)
{
    const uint16_t keys = app_input_read_keys(APP_INPUT_SOURCE_DBUS);
    armored_keymap_update(keys, out);
}
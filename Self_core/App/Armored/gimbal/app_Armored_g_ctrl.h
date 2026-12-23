//
// Created by 33140 on 2026/12/18.
//

#ifndef BNGU_CONTROL_SYSTEM_APP_ARNORED_G_CTRL_H
#define BNGU_CONTROL_SYSTEM_APP_ARNORED_G_CTRL_H

#include "Drv/Drv_imu/drv_imu.h"


void app_armored_g_ctrl_init(drv_imu_t *imu);

/** 云台板总控，由系统层每1ms调用一次。 */
void app_armored_g_ctrl_1khz(void);
#endif // BNGU_CONTROL_SYSTEM_APP_ARNORED_G_CTRL_H

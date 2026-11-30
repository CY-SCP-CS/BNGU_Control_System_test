//
// Created by 33140 on 2026/11/29.
//

#include "App/Armored/gimbal/app_Armored_extension_ctrl.h"
#include "App/Armored/Armored_cfg.h"
#include "Bsp/bsp_can.h"

app_extension_motor_t motor_left = {.feedback_id = EXTENSION_MOTOR_L_FEEDBACK_ID};
app_extension_motor_t motor_right = {.feedback_id = EXTENSION_MOTOR_R_FEEDBACK_ID};

static void chassis_feedback(uint32_t std_id, uint8_t *data, uint8_t len)
{
    if (!data || len != 8U) {return;}

    drv_motor_data_t *cur;
    switch (std_id) {
    case EXTENSION_MOTOR_L_FEEDBACK_ID:
        cur = &motor_left.motor_data;break;
    case EXTENSION_MOTOR_R_FEEDBACK_ID:
        cur = &motor_right.motor_data;break;
    default:
        cur = NULL; break;
    }

    if (cur == NULL) return;
    drv_motor_solve_dji(data, cur);
}

static void chassis_pid_init(void)
{
    // 旧工程 RPM 参数换算为 rad/s 参数，积分输出限幅为 0.6 × 360 = 216。
    lib_pid_init(&motor_left.speed_loop,52.52113f,5.729578f,0.0f,0.0f,0.0f,0.0f,0.0f,
                    DRV_MOTOR_M3508_CURRENT_MIN ,DRV_MOTOR_M3508_CURRENT_MAX , 216.0f);
    lib_pid_init(&motor_left.position_loop, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f,
                 DRV_MOTOR_M3508_CURRENT_MIN, DRV_MOTOR_M3508_CURRENT_MAX, 0.0f);
    lib_pid_init(&motor_right.speed_loop,52.52113f,5.729578f,0.0f,0.0f,0.0f,0.0f,0.0f,
                    DRV_MOTOR_M3508_CURRENT_MIN ,DRV_MOTOR_M3508_CURRENT_MAX , 216.0f);
    lib_pid_init(&motor_right.position_loop, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f,
                 DRV_MOTOR_M3508_CURRENT_MIN, DRV_MOTOR_M3508_CURRENT_MAX, 0.0f);
}

static void chassis_can_init(void)
{
    bsp_can_rx_reg(&hcan2,EXTENSION_MOTOR_L_FEEDBACK_ID,chassis_feedback);
    bsp_can_rx_reg(&hcan2,EXTENSION_MOTOR_L_FEEDBACK_ID,chassis_feedback);

}
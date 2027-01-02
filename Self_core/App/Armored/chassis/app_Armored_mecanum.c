//
// Created by 33140 on 2026/10/26.
//

#include "Config/armored/armored_cfg.h"
#include "app_Armored_mecanum.h"
#include "App/Armored/chassis/app_Armored_super_cap.h"
#include "drv_motor.h"
#include "bsp_can.h"
#include "Lib/Lib_math/lib_math.h"
#include "Bsp/bsp_tim.h"

#include <math.h>
#include <string.h>

M3508_wheel_drive MOTOR_DRIVE_FL = {   //前左
    .feedback_id = MOTOR_DRIVE_FL_FEEDBACKID,
};

M3508_wheel_drive MOTOR_DRIVE_RL = {   //后左
    .feedback_id = MOTOR_DRIVE_RL_FEEDBACKID,
};

M3508_wheel_drive MOTOR_DRIVE_FR = {   //前右
    .feedback_id = MOTOR_DRIVE_FR_FEEDBACKID,
};

M3508_wheel_drive MOTOR_DRIVE_RR = {   //后右
    .feedback_id = MOTOR_DRIVE_RR_FEEDBACKID,
};

uint32_t sendcurrent_tx_us;
uint8_t has_send_current;
armored_wheel_power_sample_t armored_submitted_wheel_power;

static uint8_t  s_mecanum_initialized = 0U;

static void mecnum_feedback(uint32_t std_id, uint8_t *data, uint8_t len)
{
    if (!data || len != 8U) {return;}

    M3508_wheel_drive * cur;
    switch (std_id) {
    case MOTOR_DRIVE_FL_FEEDBACKID:
        cur = &MOTOR_DRIVE_FL; break;
    case MOTOR_DRIVE_RL_FEEDBACKID:
        cur = &MOTOR_DRIVE_RL; break;
    case MOTOR_DRIVE_FR_FEEDBACKID:
        cur = &MOTOR_DRIVE_FR; break;
    case MOTOR_DRIVE_RR_FEEDBACKID:
        cur = &MOTOR_DRIVE_RR; break;
    default:
        cur = NULL; break;

    }
    if (cur == NULL) return;
    const uint32_t rx_us = bsp_tim_get_tick_us();
    drv_motor_solve_dji(data, &cur->motor_data);
    cur->feedback_rx_us = rx_us;
    cur->has_feedback = 1U;
}

/** 四轮共用速度环参数，各自维护积分和误差状态。 */
static void mecanum_pid_init(void)
{
    const float kp = 42.0f;
    const float ki = 16.0f;
    const float kd = 0.0f;
    const float max_iout = 500.0f;
    lib_pid_t *const pids[] = {
        &MOTOR_DRIVE_FL.pid, &MOTOR_DRIVE_RL.pid,
        &MOTOR_DRIVE_FR.pid, &MOTOR_DRIVE_RR.pid,
    };

    for (size_t i = 0; i < sizeof(pids) / sizeof(pids[0]); ++i) {
        lib_pid_init(pids[i], kp, ki, kd, 0.0f, 0.0f, 0.0f, 0.0f,
                     DRV_MOTOR_M3508_CURRENT_MIN, DRV_MOTOR_M3508_CURRENT_MAX, max_iout);
    }
}

static void mecanum_can_init(void)
{
    bsp_can_rx_reg(&hcan2,MOTOR_DRIVE_FL_FEEDBACKID,mecnum_feedback);
    bsp_can_rx_reg(&hcan2,MOTOR_DRIVE_RL_FEEDBACKID,mecnum_feedback);
    bsp_can_rx_reg(&hcan2,MOTOR_DRIVE_FR_FEEDBACKID,mecnum_feedback);
    bsp_can_rx_reg(&hcan2,MOTOR_DRIVE_RR_FEEDBACKID,mecnum_feedback);
}

void mecnum_init(void)
{
    s_mecanum_initialized = 0U;

    mecanum_pid_init();
    mecanum_can_init();

    s_mecanum_initialized = 1U;
}

static void mecnum_pid_ctrl(float pitch)
{
    if (!isfinite(MOTOR_DRIVE_FL.tar_omega_speed) || !isfinite(MOTOR_DRIVE_RL.tar_omega_speed)||
        !isfinite(MOTOR_DRIVE_FR.tar_omega_speed) || !isfinite(MOTOR_DRIVE_RR.tar_omega_speed)|| !isfinite(pitch)) {
        lib_pid_reset(&MOTOR_DRIVE_FL.pid); MOTOR_DRIVE_FL.send_current = 0;
        lib_pid_reset(&MOTOR_DRIVE_RL.pid); MOTOR_DRIVE_RL.send_current = 0;
        lib_pid_reset(&MOTOR_DRIVE_FR.pid); MOTOR_DRIVE_FR.send_current = 0;
        lib_pid_reset(&MOTOR_DRIVE_RR.pid); MOTOR_DRIVE_RR.send_current = 0;
        return;}

    float scale_factor = 1 , max_abs; //缩放比例 , 最大速度
    if ((max_abs = lib_max_abs4(MOTOR_DRIVE_FL.tar_omega_speed,MOTOR_DRIVE_RL.tar_omega_speed,
        MOTOR_DRIVE_FR.tar_omega_speed,MOTOR_DRIVE_RR.tar_omega_speed))>DRIVE_MAX_OMEGA_RAD_S) {
        scale_factor = DRIVE_MAX_OMEGA_RAD_S / max_abs;

        MOTOR_DRIVE_FL.tar_omega_speed = scale_factor * MOTOR_DRIVE_FL.tar_omega_speed;
        MOTOR_DRIVE_RL.tar_omega_speed = scale_factor * MOTOR_DRIVE_RL.tar_omega_speed;
        MOTOR_DRIVE_FR.tar_omega_speed = scale_factor * MOTOR_DRIVE_FR.tar_omega_speed;
        MOTOR_DRIVE_RR.tar_omega_speed = scale_factor * MOTOR_DRIVE_RR.tar_omega_speed;
    }

    float ff_g_comp_Force = sinf(lib_deg_to_rad(pitch)); //和真实的力差常数倍
    float ff_g_comp_torque = ff_g_comp_Force * MOTOR_DRIVE_WHEEL_RADIUS*0.001f;  //和真实力矩差常数倍

    MOTOR_DRIVE_FL.send_current = (int16_t)lib_pid_ff_calc(&MOTOR_DRIVE_FL.pid,MOTOR_DRIVE_FL.tar_omega_speed,
        lib_rpm_to_rad_s(MOTOR_DRIVE_FL.motor_data.speed) , ff_g_comp_torque , 0 , 0.004);
    MOTOR_DRIVE_RL.send_current = (int16_t)lib_pid_ff_calc(&MOTOR_DRIVE_RL.pid,MOTOR_DRIVE_RL.tar_omega_speed,
        lib_rpm_to_rad_s(MOTOR_DRIVE_RL.motor_data.speed) , ff_g_comp_torque , 0 , 0.004);
    MOTOR_DRIVE_FR.send_current = (int16_t)lib_pid_ff_calc(&MOTOR_DRIVE_FR.pid,MOTOR_DRIVE_FR.tar_omega_speed,
        lib_rpm_to_rad_s(MOTOR_DRIVE_FR.motor_data.speed) , -ff_g_comp_torque , 0 , 0.004);
    MOTOR_DRIVE_RR.send_current = (int16_t)lib_pid_ff_calc(&MOTOR_DRIVE_RR.pid,MOTOR_DRIVE_RR.tar_omega_speed,
        lib_rpm_to_rad_s(MOTOR_DRIVE_RR.motor_data.speed) , -ff_g_comp_torque , 0 , 0.004);
}

static uint8_t mecnum_current_send(void)
{
    uint8_t frame[8] = {0};
    int16_t current[4] = {0}; // FL、RL、FR、RR
    armored_wheel_power_sample_t estimate = {0};

    if (s_mecanum_initialized){
        current[0] = MOTOR_DRIVE_FL.send_current;
        current[1] = MOTOR_DRIVE_RL.send_current;
        current[2] = MOTOR_DRIVE_FR.send_current;
        current[3] = MOTOR_DRIVE_RR.send_current;

        const M3508_wheel_drive *const wheels[4] = {&MOTOR_DRIVE_FL, &MOTOR_DRIVE_RL, &MOTOR_DRIVE_FR, &MOTOR_DRIVE_RR};
        int16_t speed_rpm[4];
        const uint32_t irq_state = __get_PRIMASK();
        __disable_irq();
        estimate.estimate_us = bsp_tim_get_tick_us();
        estimate.valid = 1U;
        for (unsigned int i = 0; i < 4U; ++i) {
            speed_rpm[i] = wheels[i]->motor_data.speed;
            estimate.valid &= wheels[i]->has_feedback &&(uint32_t)
            (estimate.estimate_us - wheels[i]->feedback_rx_us) < 10000U;
        }
        __set_PRIMASK(irq_state);

        if (estimate.valid) {                //模型限流以及算限流之后用模型估计的功率
            float current_a[4];
            float rotor_speed_rad_s[4];
            for (unsigned int i = 0; i < 4U; ++i) {
                current_a[i] = current[i] * ARMORED_C620_CURRENT_A_PER_LSB;
                rotor_speed_rad_s[i] = lib_rpm_to_rad_s(speed_rpm[i]);
            }
            //const float scale =armored_wheel_power_limit_step(current_a, rotor_speed_rad_s, 5);
            float scale=1;
            for (unsigned int i = 0U; i < 4U; ++i) {
                current[i] = (int16_t)((float)current[i] * scale);
                current_a[i] = current[i] * ARMORED_C620_CURRENT_A_PER_LSB;
            }
            estimate.power_w = app_armored_wheel_power_estimate(current_a, rotor_speed_rad_s);
        }
        else {for (unsigned int i = 0U; i < 4U; ++i) {current[i] =0U;}}

        // 0x1FF 的四个电流槽位依次对应反馈 ID 0x205～0x208。
        drv_motor_set_dji(frame, MOTOR_DRIVE_FL_FEEDBACKID - 0x205U, current[0]);
        drv_motor_set_dji(frame, MOTOR_DRIVE_RL_FEEDBACKID - 0x205U, current[1]);
        drv_motor_set_dji(frame, MOTOR_DRIVE_FR_FEEDBACKID - 0x205U, current[2]);
        drv_motor_set_dji(frame, MOTOR_DRIVE_RR_FEEDBACKID - 0x205U, current[3]);
    }

    const uint8_t state = bsp_can_tx(&hcan2, M3508_SEND_ID, frame);
    if (state == 0U) {
        sendcurrent_tx_us = bsp_tim_get_tick_us();
        MOTOR_DRIVE_FL.submitted_current = current[0];
        MOTOR_DRIVE_RL.submitted_current = current[1];
        MOTOR_DRIVE_FR.submitted_current = current[2];
        MOTOR_DRIVE_RR.submitted_current = current[3];
        armored_submitted_wheel_power = estimate;
        has_send_current = 1U;
    }
    return state;
}

/**
 * @brief 将车体目标 x 和车体目标 y 和大地目标角速度 wz 逆解算成轮速电机目标角速度
 * @param vx 车体 x 方向目标速度（向前为正 m/s）
 * @param vy 车体 y 方向目标速度（向左为正 m/s）
 * @param wz 大地角速度 wz （从上往下看逆时针为正 rad/s）
 */
static void mecanum_inverse_kinematics(float vx , float vy , float wz)
{
    if (!isfinite(vx) || !isfinite(vy) || !isfinite(wz)) {
        MOTOR_DRIVE_FL.tar_omega_speed = 0.0f;
        MOTOR_DRIVE_RL.tar_omega_speed = 0.0f;
        MOTOR_DRIVE_FR.tar_omega_speed = 0.0f;
        MOTOR_DRIVE_RR.tar_omega_speed = 0.0f;
        return;
    }

    float wheel_lin_v1, wheel_lin_v2 ,wheel_omega_speed1 , wheel_omega_speed2 ,
            wz_lin_v1 , wz_lin_v2 , wz_omega_speed1 , wz_omega_speed2;

    wheel_lin_v1 = vx - vy;
    wheel_lin_v2 = vx + vy;

    wz_lin_v1 = -(CHASSIS_ROTATION_COEFF_MM)* wz;
    wz_lin_v2 = (CHASSIS_ROTATION_COEFF_MM)* wz;

    wheel_omega_speed1 = wheel_lin_v1 / MOTOR_DRIVE_WHEEL_RADIUS * 1000 * DRV_MOTOR_M3508_REDUCTION ;
    wheel_omega_speed2 = wheel_lin_v2 / MOTOR_DRIVE_WHEEL_RADIUS * 1000 * DRV_MOTOR_M3508_REDUCTION ;

    wz_omega_speed1 = wz_lin_v1 / MOTOR_DRIVE_WHEEL_RADIUS * DRV_MOTOR_M3508_REDUCTION ;
    wz_omega_speed2 = wz_lin_v2 / MOTOR_DRIVE_WHEEL_RADIUS * DRV_MOTOR_M3508_REDUCTION ;

    float omega_FL = wheel_omega_speed1 + wz_omega_speed1;
    float omega_RL = wheel_omega_speed2 + wz_omega_speed1;
    float omega_FR = - (wheel_omega_speed2 + wz_omega_speed2);
    float omega_RR = - (wheel_omega_speed1 + wz_omega_speed2);

    // 检查平移与旋转叠加后的最终结果，任一路异常时四路目标全部清零。
    if (!isfinite(omega_FL) || !isfinite(omega_RL)|| !isfinite(omega_FR) || !isfinite(omega_RR)) {
        omega_FL = 0.0f;
        omega_RL = 0.0f;
        omega_FR = 0.0f;
        omega_RR = 0.0f;
    }

    MOTOR_DRIVE_FL.tar_omega_speed = omega_FL;
    MOTOR_DRIVE_RL.tar_omega_speed = omega_RL;
    MOTOR_DRIVE_FR.tar_omega_speed = omega_FR;
    MOTOR_DRIVE_RR.tar_omega_speed = omega_RR;

}

/** 世界坐标系转车体坐标系  yaw是度 其他单位与上述相同 */
static void mecanum_world_to_body_velocity(float vx_world,float vy_world,float yaw,
                                            float *vx_body,float *vy_body)
{
    if (!vx_body || !vy_body) {return;}

    *vx_body = 0.0f;
    *vy_body = 0.0f;

    if (!isfinite(vx_world) || !isfinite(vy_world) || !isfinite(yaw)) {return;}

    float c = cosf(lib_deg_to_rad(yaw)); float s = sinf(lib_deg_to_rad(yaw));
    float vx =  vx_world * c + vy_world * s;
    float vy = -vx_world * s + vy_world * c;

    // 防止有限输入在坐标转换中溢出。
    if (!isfinite(vx) || !isfinite(vy)) {return;}

    *vx_body = vx;
    *vy_body = vy;
}

uint8_t mecanum_ctrl_world(float vx_world, float vy_world, float wz,float yaw, float pitch)
{
    if (!isfinite(vx_world) || !isfinite(vy_world) || !isfinite(wz)
        || !isfinite(yaw) || !isfinite(pitch)) {
        lib_pid_reset(&MOTOR_DRIVE_FL.pid);
        lib_pid_reset(&MOTOR_DRIVE_RL.pid);
        lib_pid_reset(&MOTOR_DRIVE_FR.pid);
        lib_pid_reset(&MOTOR_DRIVE_RR.pid);

        MOTOR_DRIVE_FL.tar_omega_speed = 0.0f;
        MOTOR_DRIVE_RL.tar_omega_speed = 0.0f;
        MOTOR_DRIVE_FR.tar_omega_speed = 0.0f;
        MOTOR_DRIVE_RR.tar_omega_speed = 0.0f;

        MOTOR_DRIVE_FL.send_current = 0;
        MOTOR_DRIVE_RL.send_current = 0;
        MOTOR_DRIVE_FR.send_current = 0;
        MOTOR_DRIVE_RR.send_current = 0;
        return mecnum_current_send();
    }

    float vx_car = 0 , vy_car = 0;
    mecanum_world_to_body_velocity(vx_world , vy_world , yaw , &vx_car , & vy_car);
    mecanum_inverse_kinematics(vx_car , vy_car , wz);
    mecnum_pid_ctrl(pitch);
    return mecnum_current_send();

}

uint8_t mecanum_ctrl_body(float vx_body, float vy_body, float wz, float pitch)
{
    if (!isfinite(vx_body) || !isfinite(vy_body) || !isfinite(wz)
        || !isfinite(pitch)) {
        lib_pid_reset(&MOTOR_DRIVE_FL.pid);
        lib_pid_reset(&MOTOR_DRIVE_RL.pid);
        lib_pid_reset(&MOTOR_DRIVE_FR.pid);
        lib_pid_reset(&MOTOR_DRIVE_RR.pid);

        MOTOR_DRIVE_FL.tar_omega_speed = 0.0f;
        MOTOR_DRIVE_RL.tar_omega_speed = 0.0f;
        MOTOR_DRIVE_FR.tar_omega_speed = 0.0f;
        MOTOR_DRIVE_RR.tar_omega_speed = 0.0f;

        MOTOR_DRIVE_FL.send_current = 0;
        MOTOR_DRIVE_RL.send_current = 0;
        MOTOR_DRIVE_FR.send_current = 0;
        MOTOR_DRIVE_RR.send_current = 0;
        return mecnum_current_send();
    }

    mecanum_inverse_kinematics(vx_body , vy_body , wz);
    mecnum_pid_ctrl(pitch);
    return mecnum_current_send();

}

uint8_t mecanum_stop(void)
{
    MOTOR_DRIVE_FL.tar_omega_speed = 0.0f;
    MOTOR_DRIVE_RL.tar_omega_speed = 0.0f;
    MOTOR_DRIVE_FR.tar_omega_speed = 0.0f;
    MOTOR_DRIVE_RR.tar_omega_speed = 0.0f;

    MOTOR_DRIVE_FL.send_current = 0;
    MOTOR_DRIVE_RL.send_current = 0;
    MOTOR_DRIVE_FR.send_current = 0;
    MOTOR_DRIVE_RR.send_current = 0;

    lib_pid_reset(&MOTOR_DRIVE_FL.pid);
    lib_pid_reset(&MOTOR_DRIVE_RL.pid);
    lib_pid_reset(&MOTOR_DRIVE_FR.pid);
    lib_pid_reset(&MOTOR_DRIVE_RR.pid);

    if (!s_mecanum_initialized) {
        return 1U;
    }

    return mecnum_current_send();
}

uint8_t mecanum_feedback_is_fresh(void)
{
    const M3508_wheel_drive *const wheels[4] = {
        &MOTOR_DRIVE_FL, &MOTOR_DRIVE_RL, &MOTOR_DRIVE_FR, &MOTOR_DRIVE_RR
    };
    uint8_t fresh = 1U;

    const uint32_t irq_state = __get_PRIMASK();
    __disable_irq();

    const uint32_t now_us = bsp_tim_get_tick_us();
    for (uint8_t i = 0U; i < 4U; ++i) {
        if (!wheels[i]->has_feedback ||
            (uint32_t)(now_us - wheels[i]->feedback_rx_us) >= 10000U) {
            fresh = 0U;
            break;
            }
    }

    __set_PRIMASK(irq_state);
    return fresh;
}

/** 底盘航向控制参数 */
typedef struct {
    float kp;             // 比例系数，1/s
    float deadzone_deg;   // 角度死区，°
    float max_wz;         // 最大角速度，rad/s
} mecanum_heading_cfg_t;

static volatile mecanum_heading_cfg_t s_heading_cfg = {
    .kp = 3.0f,
    .deadzone_deg = 1.0f,
    .max_wz = 2.0f,
};

float mecanum_heading_ctrl(float error_deg)
{
    if (!isfinite(error_deg)) {
        return 0.0f;
    }

    const float deadzone = s_heading_cfg.deadzone_deg;

    if (fabsf(error_deg) <= deadzone) {return 0.0f;}

    error_deg -= copysignf(deadzone, error_deg);  //**取第一个参数的绝对值，赋予第二个参数的符号。

    const float wz = s_heading_cfg.kp *lib_deg_to_rad(error_deg);

    const float max_wz = s_heading_cfg.max_wz;

    return lib_clamp(wz, -max_wz, max_wz);
}

/**
 * @file    app_init.c
 * @brief   系统初始化
 */
#include "app_init.h"

#include "project_cfg.h"

#include "bsp_cfg.h"
#include "bsp_can.h"
#include "bsp_tim.h"

#include "drv_buzzer.h"
#include "drv_dbus.h"
#include "drv_imu.h"
#include "drv_led.h"
#include "drv_referee.h"
#include "drv_vofa.h"
#include "drv_mag_port.h"
#if CURRENT_BOARD == BOARD_GIMBAL && CURRENT_ROBOT == ROBOT_HERO
#include "Drv/Drv_servo/drv_servo_port.h"
#endif

#include "app_chassis_comm.h"
#include "app_control.h"
#include "app_gimbal_comm.h"
#include "app_sentry_chassis.h"
#include "app_sentry_gimbal.h"
#include "App/Armored/chassis/app_Armored_ui.h"
#include "App/Armored/chassis/app_Armored_ctrl.h"
#include "App/Armored/chassis/app_Armored_super_cap.h"
#include "App/Armored/gimbal/app_Armored_gimbal.h"
#include "App/Navigation/navigation_ctrl.h"

#if CURRENT_BOARD == BOARD_CHASSIS
drv_imu_t app_chassis_imu; //底盘c板的imu实例
static void app_init_chassis_robot(void)
{
    app_chassis_comm_init();
    drv_referee_port_init();
    drv_imu_port_init(&app_chassis_imu);
    drv_imu_set_algorithm(&app_chassis_imu, IMU_AHRS_ALGORITHM);

#if CURRENT_ROBOT == ROBOT_HERO
    bsp_tim_tick_us_start();
    app_control_ui_init();
    app_armored_ctrl_init_temp(&app_chassis_imu); // 临时：麦轮 PID、关节 MIT 调参
    //app_armored_super_cap_init();
#elif CURRENT_ROBOT == ROBOT_INFANTRY
    /* 预留：App/infantry/chassis/app_infantry_chassis_init() */
#elif CURRENT_ROBOT == ROBOT_SENTRY
    app_sentry_chassis_init();
#elif CURRENT_ROBOT == ROBOT_NAVIGATION
    navigation_ctrl_init(&app_chassis_imu);
#endif
}
#elif CURRENT_BOARD == BOARD_GIMBAL
/* 云台板实际使用的 IMU 实例；保留全局符号供 Watch 查看原始传感器数据。 */
drv_imu_t app_gimbal_imu;

static void app_init_gimbal_robot(void)
{
#if CURRENT_ROBOT == ROBOT_HERO
    app_armored_gimbal_yaw_home();
#endif
    drv_imu_port_init(&app_gimbal_imu);//将app_gimbal_imu数据传入
    (void)drv_mag_port_init();
    drv_imu_set_algorithm(&app_gimbal_imu, IMU_AHRS_ALGORITHM);
    app_gimbal_comm_init();

#if CURRENT_ROBOT == ROBOT_HERO
    app_armored_gimbal_init(&app_gimbal_imu);
    drv_servo_port_init();
#elif CURRENT_ROBOT == ROBOT_INFANTRY
    /* 预留：App/infantry/gimbal/app_infantry_gimbal_init(&app_gimbal_imu) */
#elif CURRENT_ROBOT == ROBOT_SENTRY
    app_sentry_gimbal_init(&app_gimbal_imu);
#elif CURRENT_ROBOT == ROBOT_NAVIGATION
    /* 预留：导航车云台初始化。 */
#endif
}
#endif

void app_init(void)
{
    /* Bsp */
    bsp_can_start(&hcan1, 0U, 14U);
    bsp_can_start(&hcan2, 14U, 14U);
    bsp_tim_reg_callback(&htim14, app_control_1khz);
#if CURRENT_BOARD == BOARD_GIMBAL && CURRENT_ROBOT == ROBOT_SENTRY && SENTRY_CAN_TEST_ENABLE
    bsp_tim_tick_us_start();
#endif

    /* Drv */
    drv_led_port_init();
    drv_buzzer_port_init();
#if CURRENT_BOARD == BOARD_GIMBAL
    drv_dbus_port_init();
#endif
    drv_vofa_port_init();

    /* 板型与车组的选择只在 system 层进行。 */
#if CURRENT_BOARD == BOARD_CHASSIS
    app_init_chassis_robot();
#elif CURRENT_BOARD == BOARD_GIMBAL
    app_init_gimbal_robot();
#endif /* CURRENT_BOARD */
#if CURRENT_ROBOT == ROBOT_HERO
    /* 回中和 IMU 初始化完成后再开始接收，避免缓存启动期间的旧命令。 */
    app_armored_comm_init();
#endif
    app_control_init_complete();
}

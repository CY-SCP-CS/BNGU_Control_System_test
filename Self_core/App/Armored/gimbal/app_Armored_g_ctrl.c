//
// Created by 33140 on 2026/12/18.
//

#include <stdint.h>
#include "app_Armored_g_ctrl.h"
#include "App/common/communication/app_gimbal_comm.h"
#include "App/Armored/gimbal/app_Armored_gimbal.h"
#include "App/Armored/gimbal/app_Armored_extension_ctrl.h"
#include "App/Armored/gimbal/app_Armored_launcher.h"
#include "Drv/Drv_servo/drv_servo_port.h"
#include "Drv/Drv_vofa/drv_vofa.h"
#include "Lib/Lib_math/lib_math.h"

/** 云台板接收的控制命令集合 */
typedef struct {
    Armored_gimbal_cmd_t gimbal;
    Armored_extension_cmd_t extension;
    Armored_lift_cmd_t lift;
    Armored_aux_cmd_t aux;
    Armored_pc_cmd_t pc;
    volatile feeder_mode_t feeder;  // 尚未绑定输入，默认 STOP
    volatile float friction_speed_rad_s;  // 尚未绑定输入，默认零电流
} armored_upper_cmd_t;

armored_upper_cmd_t s_gimbal_cmd;

/** 云台控制状态 */
typedef struct {
    Armored_cmd_source_t last_source;
    Armored_gimbal_mode_t last_mode;

    float target_yaw_deg;
    float target_pitch_deg;

    uint8_t target_initialized;
} gimbal_control_t;

/** 云台板任务调度状态 */
typedef struct {
    uint8_t phase_4ms;    // 4ms 周期内的当前相位
    uint8_t servo_ticks;  // 舵机20ms分频计数
    uint8_t attitude_sequence;  // 每个 0x161 发送周期加一，自然回绕
} armored_scheduler_t;

/** 云台板总控 */
typedef struct {
    gimbal_control_t gimbal;
    armored_scheduler_t scheduler;
    // 后续添加自动动作
} armored_upper_ctrl_t;

static armored_upper_ctrl_t s_ctrl;

static gimbal_status_t s_feedback;

void app_armored_g_ctrl_init(drv_imu_t *imu)
{
    s_gimbal_cmd = (armored_upper_cmd_t){0};
    s_ctrl = (armored_upper_ctrl_t){0};
    s_feedback = (gimbal_status_t){0};
    /* 云台初始化 */
    app_armored_gimbal_init(imu);
    /* 伸缩、升降初始化 */
    app_armored_extension_init();
    launcher_init();
    /* 舵机初始化 */
    drv_servo_port_init();
}

/** 读取底盘板下发的各机构控制命令。 */
static void armored_upper_read_cmd(void)
{
    /* 0x150 云台控制 */
    app_gimbal_armored_cmd_rx(&s_gimbal_cmd.gimbal);
    /* 0x152 伸缩控制 */
    app_gimbal_armored_extension_cmd_rx(&s_gimbal_cmd.extension);
    /* 0x153 升降控制 */
    app_gimbal_armored_lift_cmd_rx(&s_gimbal_cmd.lift);
    /* 0x154 辅助机构，统一在全局停止判断后分发。 */
    app_gimbal_armored_aux_cmd_rx(&s_gimbal_cmd.aux);
}

/** 更新云台实际运行状态。 */
static void armored_upper_feedback_update(void)
{
    gimbal_get_status(&s_feedback);
}

/** 通过can1向底盘发送反馈 */
static void armored_chassis_feedback_send(void)
{
    Armored_gimbal_feedback_t feedback = {
        .yaw_relative_deg = s_feedback.yaw_relative_deg,
        .yaw_relative_dps = s_feedback.yaw_relative_dps,
        .yaw_ready = s_feedback.yaw_ready,
        .imu_ready = s_feedback.imu_ready,
    };

    app_gimbal_armored_feedback_tx(&feedback);
}

static void armored_gimbal_pc_control(void)
{
    /* 反馈未就绪 */
    if (!s_feedback.yaw_ready ||!s_feedback.pitch_ready ||
        !s_feedback.imu_ready) {
        s_ctrl.gimbal.target_initialized = 0U;
        app_armored_pc_cmd_clear();
        gimbal_stop();
        return;
        }

    /* 首次进入视觉控制，保持当前位置 */
    if (!s_ctrl.gimbal.target_initialized) {
        s_gimbal_cmd.pc = (Armored_pc_cmd_t){0};
        s_ctrl.gimbal.target_yaw_deg = s_feedback.yaw_world_deg;
        s_ctrl.gimbal.target_pitch_deg = s_feedback.pitch_deg;
        s_ctrl.gimbal.target_initialized = 1U;
    }

    /* 仅收到新的视觉帧时更新目标 */
    if (app_armored_pc_cmd_take(&s_gimbal_cmd.pc)) {
        s_ctrl.gimbal.target_yaw_deg =s_feedback.yaw_world_deg +
            lib_rad_to_deg(s_gimbal_cmd.pc.yaw_delta_rad);

        s_ctrl.gimbal.target_pitch_deg =s_feedback.pitch_deg +
            lib_rad_to_deg(s_gimbal_cmd.pc.pitch_delta_rad);
    }

    /* 每4ms执行一次位置闭环 */
    gimbal_yaw_ctrl_world_angle(s_ctrl.gimbal.target_yaw_deg);
    gimbal_pitch_ctrl_angle(s_ctrl.gimbal.target_pitch_deg);
}

static void armored_pc_attitude_send(void)
{
    const Armored_pc_attitude_t attitude = {
        .yaw_rad = lib_deg_to_rad(s_feedback.imu_yaw_deg),
        .pitch_rad = lib_deg_to_rad(s_feedback.imu_pitch_deg),
        .roll_rad = lib_deg_to_rad(s_feedback.imu_roll_deg),
        .valid = s_feedback.attitude_valid,
        .sequence = s_ctrl.scheduler.attitude_sequence++,
    };
    app_gimbal_armored_pc_attitude_tx(&attitude);
}

/**向小电脑反馈云台姿态数据 */
static void armored_pc_feedback_send(void)
{
    if (!s_feedback.yaw_ready ||!s_feedback.pitch_ready ||
        !s_feedback.imu_ready) {return;}

    Armored_pc_feedback_t feedback = {
        .yaw_rad = lib_deg_to_rad(s_feedback.yaw_world_deg),
        .pitch_rad = lib_deg_to_rad(s_feedback.pitch_deg),
    };

    app_gimbal_armored_pc_feedback_tx(&feedback);
}

static void armored_gimbal_dbus_control(void)
{
    switch (s_gimbal_cmd.gimbal.mode) {

    case ARMORED_GIMBAL_MODE_WORLD_RATE:
        gimbal_yaw_ctrl_world_rate(s_gimbal_cmd.gimbal.yaw_target);
        gimbal_pitch_ctrl_rate(s_gimbal_cmd.gimbal.pitch_target);
        break;

    case ARMORED_GIMBAL_MODE_RELATIVE_RATE:
        gimbal_ctrl_rate(s_gimbal_cmd.gimbal.yaw_target,s_gimbal_cmd.gimbal.pitch_target);
        break;

    case ARMORED_GIMBAL_MODE_WORLD_ANGLE:
        gimbal_yaw_ctrl_world_angle(s_gimbal_cmd.gimbal.yaw_target);
        gimbal_pitch_ctrl_angle(s_gimbal_cmd.gimbal.pitch_target);
        break;

    case ARMORED_GIMBAL_MODE_RELATIVE_ANGLE:
        gimbal_ctrl_angle(s_gimbal_cmd.gimbal.yaw_target,s_gimbal_cmd.gimbal.pitch_target);
        break;

    case ARMORED_GIMBAL_MODE_STOP:
    default:
        gimbal_stop();
        break;
    }
}

static void armored_gimbal_control(void)
{
    /* 控制源或控制模式发生变化 */
    if (s_ctrl.gimbal.last_source != s_gimbal_cmd.gimbal.source ||
        s_ctrl.gimbal.last_mode != s_gimbal_cmd.gimbal.mode) {

        s_ctrl.gimbal.target_initialized = 0U;
        app_armored_pc_cmd_clear();
        }

    s_ctrl.gimbal.last_source = s_gimbal_cmd.gimbal.source;
    s_ctrl.gimbal.last_mode = s_gimbal_cmd.gimbal.mode;

    if (!s_gimbal_cmd.gimbal.enable ||s_gimbal_cmd.gimbal.mode == ARMORED_GIMBAL_MODE_STOP) {
        s_ctrl.gimbal.target_initialized = 0U;
        gimbal_stop();
        return;
        }

    switch (s_gimbal_cmd.gimbal.source) {

    case ARMORED_CMD_SOURCE_DBUS:
        armored_gimbal_dbus_control();
        break;

    case ARMORED_CMD_SOURCE_PC:
        armored_gimbal_pc_control();
        break;

    case ARMORED_CMD_SOURCE_STOP:
    default:
        gimbal_stop();
        break;
    }
}

static void armored_extension_control(void)
{

    switch (s_gimbal_cmd.extension.mode) {
    case ARMORED_GANTRY_MODE_RATE:
        extension_ctrl_rate(s_gimbal_cmd.extension.speed_rpm);
        break;
    case ARMORED_GANTRY_MODE_POSITION:
        extension_ctrl_position(s_gimbal_cmd.extension.target_count,s_gimbal_cmd.extension.max_speed_rpm);
        break;

    case ARMORED_GANTRY_MODE_STOP:
    default:

        extension_stop();
        break;
    }
}

static void armored_lift_control(void)
{
    switch (s_gimbal_cmd.lift.mode) {

    case ARMORED_GANTRY_MODE_RATE:
        lift_ctrl_rate(s_gimbal_cmd.lift.speed_rpm);
        break;

    case ARMORED_GANTRY_MODE_POSITION:
        lift_ctrl_position(s_gimbal_cmd.lift.target_count);
        break;

    case ARMORED_GANTRY_MODE_STOP:
    default:
        lift_stop();
        break;
    }
}

static void armored_launcher_control(void)
{
#if ARMORED_FEEDER_TEST_ENABLE
    /* 0x154 B6 控制拨盘，B7 控制加速轮。 */
    const float feeder_speed = s_gimbal_cmd.aux.feeder_enable == 1U
                             ? launcher_debug.feeder.param.test_speed_rad_s : 0.0f;
    const float friction_speed = s_gimbal_cmd.aux.friction_enable == 1U
                               ? launcher_debug.friction.test_speed_rad_s : 0.0f;
    launcher_speed_test(feeder_speed, friction_speed);
#else
    launcher_ctrl(s_gimbal_cmd.feeder, s_gimbal_cmd.friction_speed_rad_s);
#endif
}

#if !GIMBAL_PITCH_VOFA_ENABLE
/* 每 8 ms 发送最近一次 Pitch 控制周期的角度和电流分量。 */
static void armored_pc_vofa_send(void)
{
    static uint8_t divider;
    if (++divider < 2U) {return;}
    divider = 0U;

    const float data[] = {
        armored_pitch_debug.target_deg,       // CH0 限幅后目标角 (°)
        armored_pitch_debug.actual_deg,       // CH1 实际角度 (°)
        armored_pitch_debug.error_deg,        // CH2 角度误差 (°)
        armored_pitch_debug.cmd_current,      // CH3 待发送电流
        armored_pitch_debug.feedback_current, // CH4 反馈电流
        armored_pitch_debug.p,                // CH5 P
        armored_pitch_debug.i,                // CH6 I
        armored_pitch_debug.d,                // CH7 D
        armored_pitch_debug.gravity,          // CH8 重力前馈
        armored_pitch_debug.assist,           // CH9 静摩擦补偿
    };
    (void)drv_vofa_port_send_n(data, sizeof(data) / sizeof(data[0]));
}
#endif

static void armored_servo_control(void)
{
    if (!s_gimbal_cmd.aux.servo_enable) {return;}
    drv_servo_port_set_pulse(s_gimbal_cmd.aux.pulse1_us, s_gimbal_cmd.aux.pulse2_us);
}

void app_armored_g_ctrl_1khz(void)
{
    /* 更新调度相位 */
    ++s_ctrl.scheduler.phase_4ms;
    /* 读取底盘命令 */
    armored_upper_read_cmd();
    /* 全局停止 */
    if (s_gimbal_cmd.gimbal.source == ARMORED_CMD_SOURCE_STOP) {
        s_gimbal_cmd.extension.mode = ARMORED_GANTRY_MODE_STOP;
        s_gimbal_cmd.lift.mode = ARMORED_GANTRY_MODE_STOP;
        s_gimbal_cmd.aux = (Armored_aux_cmd_t){0};
        s_gimbal_cmd.feeder = FEEDER_STOP;
        s_gimbal_cmd.friction_speed_rad_s = 0.0f;
    }
    /* 每1ms更新IMU，第2ms自动查询Yaw */
    const bool gimbal_due = app_armored_gimbal_tick_1khz();
    /* 更新反馈 */
    armored_upper_feedback_update();
    /* CAN2 电机调度 和 CAN1 通信调度*/
    switch (s_ctrl.scheduler.phase_4ms) {
    case 1:
        armored_pc_attitude_send();
        armored_launcher_control();
        launcher_frame_send_currents();
#if !GIMBAL_PITCH_VOFA_ENABLE
        armored_pc_vofa_send();
#endif
        break;
    case 2:
        armored_pc_feedback_send();
        break;
    case 3:
        armored_extension_control();
        armored_lift_control();
        gantry_frame_send_currents();
        break;
    case 4:
        armored_chassis_feedback_send();
        break;
    default:break;
    }
    /* 每4ms执行云台控制  函数内部计数器控制*/
    if (gimbal_due) {armored_gimbal_control();}
    /* 舵机调度 */
    if (++s_ctrl.scheduler.servo_ticks >= 20U) {
        s_ctrl.scheduler.servo_ticks = 0U;
        armored_servo_control();
    }
    /* 相位复位 */
    if (s_ctrl.scheduler.phase_4ms >= 4U) {
        s_ctrl.scheduler.phase_4ms = 0U;
    }
}

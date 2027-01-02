/**
 * @file    app_sentry_gimbal.c
 * @brief   哨兵云台控制实现：双 yaw 可选 PID/LQR/LQI、pitch 与发射机构控制
 * @note    AHRS、yaw 和 pitch 按 1 kHz 调度；发射机构按 200 Hz 调度。
 *          双 yaw 可选 KF 状态估计、TinyMPC 参考修正和 ESO 扰动补偿。
 *          CAN2 发送本板电机电流，CAN1 交换板间命令和云台状态。
 */
#include "app_sentry_gimbal.h"

#include "lib_filter.h"
#include "lib_math.h"

#include "bsp_can.h"
#include "bsp_tim.h"

#include "drv_imu.h"
#include "drv_mag_port.h"
#include "drv_motor.h"

#include "drv_vofa.h"
#include "bsp_cfg.h"
#include "project_cfg.h"
#ifndef SENTRY_YAW_LQ_CONFIG_HEADER
#if SENTRY_YAW_ALGORITHM != SENTRY_YAW_ALGO_PID
#define SENTRY_YAW_LQ_CONFIG_HEADER "app_sentry_yaw_lq_trial_config.h"
#else
#define SENTRY_YAW_LQ_CONFIG_HEADER "app_sentry_yaw_lq_config.h"
#endif
#endif
#include SENTRY_YAW_LQ_CONFIG_HEADER

#include "app_sentry_common.h"
#include "app_sentry_velocity_ramp.h"
#include "app_gimbal_comm.h"
#include "app_chassis_comm.h"

#include <math.h>
#include <string.h>

volatile app_sentry_gimbal_debug_t app_sentry_gimbal_debug;
/* 诊断掩码：bit0=L_YAW超时, bit1=S_YAW超时, bit2=PITCH超时, bit3=IMU超时, bit4=NaN, bit5=VQF未就绪, bit6=ESTOP。 */
volatile uint32_t g_sentry_gimbal_reset_cause;
volatile app_sentry_gimbal_friction_tune_t g_sentry_friction_tune = {
    .ff_gain = SENTRY_FRICTION_FF_GAIN,
    .ff_limit = SENTRY_FRICTION_FF_LIMIT,
    .fire_load_ff = SENTRY_FRICTION_FIRE_LOAD_FF,
    .impact_drop_threshold = SENTRY_FRICTION_IMPACT_DROP_THRESHOLD,
    .impact_gain = SENTRY_FRICTION_IMPACT_GAIN,
    .impact_limit = SENTRY_FRICTION_IMPACT_LIMIT,
    .impact_decay = SENTRY_FRICTION_IMPACT_DECAY,
};

volatile app_sentry_gimbal_yaw_lat_ff_tune_t g_sentry_yaw_lat_ff_tune = {
    .deadband = SENTRY_YAW_LAT_FF_DEADBAND_G,
    .gain_large = SENTRY_YAW_LAT_FF_GAIN_LARGE,
    .gain_small = SENTRY_YAW_LAT_FF_GAIN_SMALL,
    .limit_large = SENTRY_YAW_LAT_FF_LIMIT_LARGE,
    .limit_small = SENTRY_YAW_LAT_FF_LIMIT_SMALL,
};

static app_sentry_velocity_ramp_t s_remote_chassis_ramp;
static app_sentry_gimbal_motor_state_t s_motor_state;
static app_sentry_gimbal_pose_t s_pose;
static app_sentry_gimbal_sampling_t s_sampling;
static app_sentry_gimbal_pitch_ff_t s_pitch_ff = {
    .bias_lpf = {.cutoff_hz = 0.3f},
    .dynamic_lpf = {.cutoff_hz = 25.0f},
    .deadband = 0.05f,
    .gain = 0.0f,
    .limit = 1200.0f,
};
static app_sentry_gimbal_yaw_lat_ff_t s_yaw_lat_ff = {
    .bias_lpf = {.cutoff_hz = SENTRY_YAW_LAT_FF_BIAS_LPF_HZ},
    .dynamic_lpf = {.cutoff_hz = SENTRY_YAW_LAT_FF_DYNAMIC_LPF_HZ},
    .deadband = SENTRY_YAW_LAT_FF_DEADBAND_G,
    .gain_large = SENTRY_YAW_LAT_FF_GAIN_LARGE,
    .gain_small = SENTRY_YAW_LAT_FF_GAIN_SMALL,
    .limit_large = SENTRY_YAW_LAT_FF_LIMIT_LARGE,
    .limit_small = SENTRY_YAW_LAT_FF_LIMIT_SMALL,
};
static uint16_t s_pitch_ff_mute_ms;
static uint16_t s_yaw_lat_ff_mute_ms;
static uint16_t s_vqf_fire_hold_ms;
static app_sentry_gimbal_command_state_t s_command_state;
static app_sentry_gimbal_chassis_state_t s_chassis_state = {
    .input_source = APP_GIMBAL_INPUT_CAN,
};
static app_sentry_gimbal_startup_t s_startup;
static app_sentry_gimbal_tx_stats_t s_chassis_tx_stats;
static app_sentry_gimbal_chassis_feedback_t s_chassis_feedback = {.timeout_ms = 20U};
static lib_pid_t s_pid_yaw_large;
static lib_pid_t s_pid_yaw_small;
static app_sentry_yaw_lq_state_t s_yaw_lq;
#if SENTRY_YAW_KF_ENABLED
static app_sentry_yaw_kf_t s_yaw_kf;
#endif
static lib_lpf_t s_yaw_small_rate_lpf;
#if SENTRY_YAW_ESO_MODE != SENTRY_YAW_ESO_OFF
#ifndef SENTRY_YAW_ESO_CONFIG_HEADER
#define SENTRY_YAW_ESO_CONFIG_HEADER "app_sentry_yaw_eso_config.h"
#endif
#include SENTRY_YAW_ESO_CONFIG_HEADER
static app_sentry_yaw_eso_t s_yaw_eso;
#endif
static lib_pid_t s_pid_pitch;
static lib_pid_t s_pid_disc;
static lib_pid_t s_pid_fric_l;
static lib_pid_t s_pid_fric_r;

/* 仅供 VOFA 读取。1 kHz 的事件取按位或，避免 200 Hz 抽样漏掉短暂复位。 */
enum {
    PITCH_DIAG_RESET = 1U,
    PITCH_DIAG_SOFT_LIMIT = 2U,
    PITCH_DIAG_RX_TIMEOUT = 4U,
    PITCH_DIAG_I_LIMIT = 8U,
    PITCH_DIAG_TARGET_CLAMP = 16U,
    PITCH_DIAG_SKIPPED = 32U,
    PITCH_DIAG_TX_FAILED = 64U
};
static struct {
    float integral;
    uint32_t events;
    uint32_t max_age_ms;
} s_pitch_vofa;

static void pitch_pid_reset(void)
{
    s_pitch_vofa.events |= PITCH_DIAG_RESET;
    lib_pid_reset(&s_pid_pitch);
}

typedef struct {
    float previous_speed; // 上周期摩擦轮转速绝对值，rad/s。
    float boost;          // 当前掉速冲击补偿电流。
} app_sentry_gimbal_friction_impact_t;

static app_sentry_gimbal_friction_impact_t s_friction_impact[2];
static uint8_t s_fric_ready;
static uint16_t s_fric_stop_delay_ticks;
static app_sentry_launcher_state_t s_launch;
static app_sentry_gimbal_disc_jam_t s_disc_jam;
#if SENTRY_YAW_ID_ENABLE
#include "identification/app_sentry_yaw_experiment.h"
static const yaw_experiment_context_t s_yaw_experiment_context={
    &s_motor_state,&s_pose,&s_sampling,&s_command_state,&s_startup};
#endif
#if SENTRY_YAW_ID_ENABLE || SENTRY_UART1_TX_TEST_ENABLE
#include "identification/app_sentry_yaw_uart.h"
#endif

/* 仅单向发布副本；控制、通信及中断均只访问上面的独立状态。 */
static void gimbal_debug_publish(void)
{
    uint32_t irq_state = __get_PRIMASK();

    /* 仅复制中断共享状态时屏蔽中断。 */
    __disable_irq();
    app_sentry_gimbal_debug.motor = s_motor_state;
    app_sentry_gimbal_debug.chassis = s_chassis_state;
    app_sentry_gimbal_debug.chassis_feedback = s_chassis_feedback;
    __set_PRIMASK(irq_state);

    app_sentry_gimbal_debug.pose = s_pose;
    app_sentry_gimbal_debug.pitch_ff = s_pitch_ff;
    app_sentry_gimbal_debug.yaw_lat_ff = s_yaw_lat_ff;
    app_sentry_gimbal_debug.command = s_command_state;
    app_sentry_gimbal_debug.startup = s_startup;
    app_sentry_gimbal_debug.chassis_tx = s_chassis_tx_stats;
    app_sentry_gimbal_debug.launcher = s_launch;
    app_sentry_gimbal_debug.disc_jam = s_disc_jam;
    app_sentry_gimbal_debug.pid.yaw_large = s_pid_yaw_large;
    app_sentry_gimbal_debug.pid.yaw_small = s_pid_yaw_small;
    app_sentry_gimbal_debug.yaw_lq = s_yaw_lq;
#if SENTRY_YAW_KF_ENABLED
    app_sentry_gimbal_debug.yaw_kf = s_yaw_kf;
#endif
#if SENTRY_YAW_MPC_ENABLED
    app_sentry_gimbal_debug.yaw_mpc = app_sentry_yaw_mpc_debug();
#endif
#if SENTRY_YAW_ESO_MODE != SENTRY_YAW_ESO_OFF
    app_sentry_gimbal_debug.yaw_eso = s_yaw_eso;
#endif
#if SENTRY_YAW_ID_ENABLE
    app_sentry_gimbal_debug.yaw_id = app_sentry_yaw_experiment_state;
#endif
    app_sentry_gimbal_debug.pid.pitch = s_pid_pitch;
    app_sentry_gimbal_debug.pid.disc = s_pid_disc;
    app_sentry_gimbal_debug.pid.fric_l = s_pid_fric_l;
    app_sentry_gimbal_debug.pid.fric_r = s_pid_fric_r;
}

/** 按当前通道配置发送 VOFA 调试数据。 */
static void gimbal_vofa_send(void);
/** 初始化云台、发射机构 PID 及控制滤波器。 */
static void pid_init_all(void);
/** 清零电流和控制目标，复位 PID、滤波及启动状态。 */
static void gimbal_reset(void);
/** 清零发射机构电流并复位拨弹轮、摩擦轮 PID。 */
static void launcher_reset(void);
static void launcher_fault(uint8_t cause);
static void launcher_check_feedback(uint32_t now);
static void launcher_check_can_timeout(uint32_t now);

/** 根据控制源更新云台、底盘和发射机构目标。 */
static void gimbal_update_cmd(const app_gimbal_dbus_input_t *input);
/** 仅应用 updated_mask 标记的新 CAN 指令；rx 为接收数据快照。 */
static void gimbal_apply_can_cmd(const app_gimbal_comm_rx_t *rx,
                                 uint8_t updated_mask);
/** 更新自动巡扫目标，并在 pitch 可达边界处反向。 */
static void gimbal_scan_update(void);

/** 计算相机相对底盘的平面朝向，返回值单位 rad。 */
static float gimbal_coord_trans(void);
/** 通过 CAN1 发送遥控底盘命令或急停；CAN 控制源下跳过。 */
static void gimbal_send_chassis_cmd(void);

/** 根据 IMU 和关节反馈更新控制姿态、角速度及加速度前馈。 */
static void imu_fusion(void);
/** 读取 pitch 编码器相对机械零位的角度，保留电机原始方向，单位 rad。 */
static float pitch_encoder_angle(void);

/** 按 SENTRY_YAW_ALGORITHM 计算双 yaw 电流，并处理小 yaw 机械限位。 */
static void yaw_pid_control(void);
/** 计算 pitch 电流，应用前馈及对地、关节限位。 */
static void pitch_control(void);
/** 根据发射模式计算拨弹轮和摩擦轮电流。 */
static void launch_control(void);

/** 通过 CAN2 发送大 yaw、小 yaw 和 pitch 电机电流。 */
static void gimbal_can2_tx(void);
/** 通过 CAN2 发送摩擦轮和拨弹轮电机电流。 */
static void launcher_can2_tx(void);
/** 通过 CAN1 发送云台角度、角速度及姿态四元数。 */
static void gimbal_can1_tx(void);

/** CAN2 电机反馈回调：解析反馈并更新接收新鲜度。 */
static void on_motor_feedback(uint32_t std_id, uint8_t *data, uint8_t len);
/** CAN1 底盘角速度回调：校验数据并记录接收时间。 */
static void on_chassis_omega_feedback(uint32_t std_id, uint8_t *data, uint8_t len);

/** @brief 启动对齐、急停、反馈丢失及命令源切换时统一清除双 yaw 控制历史。 */
static void yaw_control_reset(void)
{
    lib_pid_reset(&s_pid_yaw_large);
    lib_pid_reset(&s_pid_yaw_small);
    memset(&s_yaw_lq, 0, sizeof(s_yaw_lq));
#if SENTRY_YAW_KF_ENABLED
    memset(&s_yaw_kf, 0, sizeof(s_yaw_kf));
#endif
#if SENTRY_YAW_MPC_ENABLED
    app_sentry_yaw_mpc_reset();
#endif
#if SENTRY_YAW_ESO_MODE != SENTRY_YAW_ESO_OFF
    app_sentry_yaw_eso_reset(&s_yaw_eso);
#endif
}

void app_sentry_gimbal_init(drv_imu_t *imu)
{
#if SENTRY_YAW_ID_ENABLE || SENTRY_YAW_ESO_MODE != SENTRY_YAW_ESO_OFF || SENTRY_YAW_MPC_ENABLED
    bsp_tim_tick_us_start();
#endif
#if SENTRY_YAW_ID_ENABLE || SENTRY_UART1_TX_TEST_ENABLE
    yaw_experiment_uart_init();
#endif
#if SENTRY_YAW_ID_ENABLE
    app_sentry_yaw_experiment_init();
#endif
    s_sampling.instance = imu;
    s_sampling.ahrs_elapsed_s = 0.0f;
    s_sampling.is_valid = 0U;
    s_sampling.ahrs_tick_ms = 0U;
    s_motor_state.rx_valid_mask = 0U;
    memset(&s_launch, 0, sizeof(s_launch));
    memset(&s_disc_jam, 0, sizeof(s_disc_jam));
    s_command_state.can.pose_is_valid = 0U;
    s_command_state.scan.is_active = 0U;
    if (imu) {
        /* 本车的机械安装方向由本模块配置；驱动用坐标旋转补偿 */
        drv_imu_set_mounting(imu, 0.0f, -90.0f, 0.0f);
        /* 云台轴映射依赖此分解约定；不使用驱动的其他欧拉角模式。 */
        drv_imu_set_euler_mode(imu, DRV_IMU_EULER_XYZ);
        drv_imu_mag_config_t mag_config;
        drv_imu_mag_default_config(&mag_config);
        /* DJI C 板参考：IST8310 -> BMI088 原始轴为 (-y, x, z)。
         * 完成实板轴向与硬/软铁标定后，填写参数并将 calibrated 置 1。 */
        mag_config.sensor_to_imu = (drv_imu_quat_t){0.70710678f, 0.0f, 0.0f, 0.70710678f};
        (void)drv_imu_mag_configure(imu, &mag_config);
        /* 闭环云台无标定磁力计时禁用 VQF 在线零偏估计（保留上电 3000 点静态标定）：
         * 避免运动/后坐力污染垂直轴零偏，或闭环跟踪误零偏时触发 rest_detected 自锁导致大 yaw 单向慢漂且 IMU 读数不动。 */
        drv_imu_vqf_config_t vqf_config;
        drv_imu_vqf_default_config(&vqf_config);
        vqf_config.tau_acc = SENTRY_VQF_TAU_ACC_NORMAL;
        vqf_config.motion_bias_enabled = 0U;
        vqf_config.rest_bias_enabled = 0U;
        (void)drv_imu_vqf_configure(imu, &vqf_config);
    }
    pid_init_all();
    gimbal_reset();

    bsp_can_rx_reg(&hcan2, SENTRY_CAN_GIMBAL_L_YAW,
                                 on_motor_feedback);
    bsp_can_rx_reg(&hcan2, SENTRY_CAN_GIMBAL_S_YAW,
                                 on_motor_feedback);
    bsp_can_rx_reg(&hcan2, SENTRY_CAN_GIMBAL_PITCH,
                                 on_motor_feedback);
    bsp_can_rx_reg(&hcan2, SENTRY_CAN_GIMBAL_F1,
                                 on_motor_feedback);
    bsp_can_rx_reg(&hcan2, SENTRY_CAN_GIMBAL_D1,
                                 on_motor_feedback);
    bsp_can_rx_reg(&hcan2, SENTRY_CAN_GIMBAL_F2,
                                 on_motor_feedback);
    bsp_can_rx_reg(&hcan1, APP_CHASSIS_CAN_ID_OMEGA_FEEDBACK,
                                 on_chassis_omega_feedback);
    gimbal_debug_publish();
}

void app_gimbal_ahrs_update(float dt)
{
    uint8_t has_new_snapshot;

    if (!s_sampling.instance || !isfinite(dt) || dt <= 0.0f || dt > 0.1f) {
        return;
    }
    if (s_startup.is_ready && s_command_state.data.fire == APP_SENTRY_FIRE_ON) {
        s_vqf_fire_hold_ms = SENTRY_VQF_FIRE_HOLD_MS;
    } else if (s_vqf_fire_hold_ms > 0U) {
        s_vqf_fire_hold_ms--;
    }
    s_sampling.ahrs_elapsed_s = fminf(s_sampling.ahrs_elapsed_s + dt, 0.1f);
    has_new_snapshot = drv_imu_port_snapshot_update(s_sampling.instance);
    drv_imu_port_async_start();
    if (has_new_snapshot) {
        drv_imu_data_convert(s_sampling.instance);
        if (s_startup.is_ready) {
            drv_imu_real_t body_gyro = {0};
            drv_imu_real_t body_acc = {0};
            drv_imu_get_body_gyro(s_sampling.instance, &body_gyro);
            drv_imu_get_body_acc(s_sampling.instance, &body_acc);
            const float acc_norm = sqrtf(body_acc.x * body_acc.x
                + body_acc.y * body_acc.y + body_acc.z * body_acc.z);
            if ((isfinite(body_gyro.z)
                 && fabsf(body_gyro.z) > SENTRY_VQF_MANEUVER_GYRO_Z_RAD_S)
                || (isfinite(acc_norm)
                    && fabsf(acc_norm - 1.0f) > SENTRY_VQF_MANEUVER_ACC_ERR_G)
                || (s_yaw_lat_ff.dynamic_lpf.initialized
                    && isfinite(s_yaw_lat_ff.dynamic_lpf.out)
                    && fabsf(s_yaw_lat_ff.dynamic_lpf.out) > SENTRY_VQF_MANEUVER_LAT_ACC_G)) {
                s_vqf_fire_hold_ms = SENTRY_VQF_FIRE_HOLD_MS;
            }
        }
        if (s_sampling.instance->algorithm == DRV_IMU_ALGO_VQF) {
            const float target_tau = (s_vqf_fire_hold_ms > 0U)
                ? SENTRY_VQF_TAU_ACC_FIRE : SENTRY_VQF_TAU_ACC_NORMAL;
            if (s_sampling.instance->vqf_config.tau_acc != target_tau) {
                (void)drv_imu_vqf_set_tau_acc(s_sampling.instance, target_tau);
            }
        }
        drv_imu_update(s_sampling.instance, s_sampling.ahrs_elapsed_s);
        drv_mag_snapshot_t mag;
        uint32_t now_ms = bsp_tim_get_tick_ms();
        if (drv_mag_port_read_snapshot(&mag) && mag.online && mag.valid
            && !mag.sample.overrun && !mag.sample.field_interrupt) {
            drv_imu_real_t field = {mag.sample.x_uT, mag.sample.y_uT, mag.sample.z_uT};
            (void)drv_imu_mag_update(s_sampling.instance, &field, mag.last_update_ms, now_ms);
        } else {
            (void)drv_imu_mag_update(s_sampling.instance, NULL, 0U, now_ms);
        }
        s_sampling.is_valid = 1U;
        s_sampling.ahrs_tick_ms = bsp_tim_get_tick_ms();
        s_sampling.ahrs_elapsed_s = 0.0f;
    }
}

void app_sentry_gimbal_ctrl_1khz(void)
{
    s_pitch_vofa.integral = 0.0f;
#if SENTRY_UART1_TX_TEST_ENABLE
    yaw_experiment_uart_test_1khz();
#endif
    app_gimbal_dbus_input_t input = {
        /* 未连接 DBUS 时默认使用 CAN，姿态命令空闲时允许自动巡扫。 */
        .source = APP_GIMBAL_INPUT_CAN,
    };
    uint8_t feedback_is_ready = 1U;
    uint32_t timeout_cause = 0U;
    uint32_t now;
    uint32_t pitch_age;
    uint32_t irq_state = __get_PRIMASK();

    __disable_irq();
    memcpy(s_motor_state.feedback, s_motor_state.rx, sizeof(s_motor_state.feedback));
    now = bsp_tim_get_tick_ms();
    s_launch.sample_ms = now;
    for (uint8_t i = MOTOR_FRIC_L; i < GIMBAL_MOTOR_COUNT; ++i) {
        s_launch.age_ms[i - MOTOR_FRIC_L] = (s_motor_state.rx_valid_mask & (1U << i))
            ? now - s_motor_state.rx_tick_ms[i] : UINT32_MAX;
    }
    pitch_age = (s_motor_state.rx_valid_mask & (1U << MOTOR_PITCH))
        ? now - s_motor_state.rx_tick_ms[MOTOR_PITCH] : 255U;
    for (uint8_t i = 0U; i < GIMBAL_AXIS_COUNT; ++i) {
        if ((s_motor_state.rx_valid_mask & (1U << i)) == 0U
            || (uint32_t)(now - s_motor_state.rx_tick_ms[i])
                >= SENTRY_GIMBAL_FEEDBACK_TIMEOUT_MS) {
            feedback_is_ready = 0U;
            timeout_cause |= (1U << i);
        }
    }
    __set_PRIMASK(irq_state);

    launcher_check_feedback(now);
    if (pitch_age > s_pitch_vofa.max_age_ms) {
        s_pitch_vofa.max_age_ms = pitch_age > 255U ? 255U : pitch_age;
    }
    if (pitch_age >= SENTRY_GIMBAL_FEEDBACK_TIMEOUT_MS) {
        s_pitch_vofa.events |= PITCH_DIAG_RX_TIMEOUT;
    }
    (void)app_gimbal_comm_dbus_rx(&input);
    /* 首帧尚未到达的全零结构体也是有限数，不能据此使能闭环。 */
    if (!feedback_is_ready || !s_sampling.instance
        || !s_sampling.is_valid
        || (uint32_t)(now - s_sampling.ahrs_tick_ms)
            >= SENTRY_GIMBAL_FEEDBACK_TIMEOUT_MS) {
        if (!s_sampling.instance || !s_sampling.is_valid
            || (uint32_t)(now - s_sampling.ahrs_tick_ms)
                >= SENTRY_GIMBAL_FEEDBACK_TIMEOUT_MS) {
            timeout_cause |= (1U << 3);
        }
        g_sentry_gimbal_reset_cause |= timeout_cause;
#if SENTRY_YAW_ID_ENABLE
        app_sentry_yaw_experiment_prepare(&s_yaw_experiment_context,&input, 0U);
#endif
        gimbal_reset();
        gimbal_can2_tx();
        gimbal_debug_publish();
        return;
    }

    s_motor_state.pitch_cur_speed = lib_lpf_update(
        &s_motor_state.pitch_speed_lpf,
        -lib_rpm_to_rad_s((float)s_motor_state.feedback[MOTOR_PITCH].speed),
        0.001f);

    imu_fusion();
#if SENTRY_YAW_ID_ENABLE
    app_sentry_yaw_experiment_prepare(&s_yaw_experiment_context,&input, 1U);
#endif

    if (!isfinite(s_pose.euler.yaw) || !isfinite(s_pose.euler.pitch)
        || !isfinite(s_pose.yaw_rate) || !isfinite(s_motor_state.pitch_cur_speed)) {
        g_sentry_gimbal_reset_cause |= (1U << 4);
        gimbal_reset();

        gimbal_can2_tx();
        gimbal_debug_publish();
        return;
    }
    /* 新鲜采样不等于滤波历史已建立；VQF 启动平均期间只更新姿态，不使能电机。 */
    if (!drv_imu_filter_is_ready(s_sampling.instance)) {
        g_sentry_gimbal_reset_cause |= (1U << 5);
        gimbal_reset();
        gimbal_can2_tx();
        gimbal_debug_publish();
        return;
    }
    if (input.source == APP_GIMBAL_INPUT_ESTOP) {
        g_sentry_gimbal_reset_cause |= (1U << 6);
        gimbal_update_cmd(&input);
        gimbal_reset();
        gimbal_can2_tx();
        gimbal_debug_publish();
        return;
    }
    if (!s_startup.is_ready) {
        s_pitch_vofa.events |= PITCH_DIAG_SKIPPED;
        if (!s_startup.is_settling) {
            s_startup.is_settling = 1U;
            s_startup.ready_tick_ms = now;
        }
        if ((uint32_t)(now - s_startup.ready_tick_ms)
            < SENTRY_GIMBAL_STARTUP_WAIT_MS) {
            gimbal_can2_tx();
            gimbal_debug_publish();
            return;
        }
        s_command_state.yaw_tar_angle = s_pose.euler.yaw;
        s_command_state.pitch_tar_angle = s_pose.euler.pitch;
        yaw_control_reset();
        pitch_pid_reset();
        s_startup.is_ready = 1U;
        /* 与急停恢复相同：先对齐真实姿态，下个周期再接收命令并输出。 */
        gimbal_can2_tx();
        gimbal_debug_publish();
        return;
    }
    gimbal_update_cmd(&input);
#if SENTRY_YAW_ID_ENABLE
    if (app_sentry_yaw_id_holding(&app_sentry_yaw_experiment_state)) {
        s_command_state.yaw_tar_angle = app_sentry_yaw_experiment_state.reference_yaw;
        s_command_state.pitch_tar_angle = app_sentry_yaw_experiment_state.reference_pitch;
        s_command_state.data.yaw_tar_speed = 0.0f;
        s_command_state.data.pitch_tar_speed = 0.0f;
        s_chassis_state.vx_tar_speed = s_chassis_state.vy_tar_speed = s_chassis_state.vw_tar_speed = 0;
    }
#endif

    yaw_pid_control();

    pitch_control();

    gimbal_can2_tx();
    gimbal_debug_publish();
}

uint8_t app_sentry_gimbal_is_ready(void)
{
    return s_startup.is_ready && !s_chassis_state.emergency_stop;
}

void app_sentry_launcher_ctrl_200hz(void)
{
    const uint32_t now = bsp_tim_get_tick_ms();
    s_launch.disc_target = 0.0f;
    /* 沿用控制快照，计入采样至输出的时间，不用新时间戳给旧转速续期。 */
    launcher_check_feedback(now);
    if (s_chassis_state.input_source == APP_GIMBAL_INPUT_CAN) {
        launcher_check_can_timeout(now);
    }
    const uint8_t keep_wheels = s_launch.fault == LAUNCH_POSE_TIMEOUT
        && !s_command_state.can.fire_override && s_command_state.data.fire == APP_SENTRY_FIRE_FIR;
    if (!s_startup.is_ready || s_chassis_state.emergency_stop || SENTRY_YAW_ID_ENABLE
        || !s_launch.fresh || s_launch.zero_pending || (s_launch.fault && !keep_wheels)) {
        launcher_reset();
    } else {
        launch_control();
    }
    /* 1 kHz 收到的停止不能被下一个 200 Hz 周期前的新请求吞掉。 */
    if (s_launch.stop_pending) {
        s_motor_state.current[MOTOR_DISC] = 0;
        lib_pid_reset(&s_pid_disc);
        s_launch.disc_target = 0.0f;
        s_disc_jam.stall_ticks = 0U;
        s_disc_jam.reverse_ticks = 0U;
        s_disc_jam.cooldown_ticks = 0U;
    }
    launcher_can2_tx();

    gimbal_vofa_send();
    gimbal_debug_publish();
}

void app_sentry_gimbal_status_tx_200hz(void)
{
    /* 姿态反馈由固定周期调度，不依赖小电脑/CAN 控制源或发射机构状态。 */
    gimbal_can1_tx();
    gimbal_debug_publish();
}

void app_sentry_gimbal_chassis_tx_200hz(void)
{
    gimbal_send_chassis_cmd();
    gimbal_debug_publish();
}

static void on_motor_feedback(uint32_t std_id, uint8_t *data,
                                      uint8_t len)
{
    if (!data || len != 8U) {
        return;
    }
    int motor_index = -1;
    switch (std_id) {
    case SENTRY_CAN_GIMBAL_L_YAW:  motor_index = MOTOR_YAW_L;   break;
    case SENTRY_CAN_GIMBAL_S_YAW:  motor_index = MOTOR_YAW_S;   break;
    case SENTRY_CAN_GIMBAL_PITCH:  motor_index = MOTOR_PITCH;   break;
    case SENTRY_CAN_GIMBAL_F1:  motor_index = MOTOR_FRIC_L;  break;
    case SENTRY_CAN_GIMBAL_D1:  motor_index = MOTOR_DISC;    break;
    case SENTRY_CAN_GIMBAL_F2:  motor_index = MOTOR_FRIC_R;  break;
    default: return;
    }
    if (motor_index >= 0 && motor_index < GIMBAL_MOTOR_COUNT) {
        uint16_t angle = (uint16_t)((uint16_t)data[0] << 8 | data[1]);
        if (angle >= 8192U) {
            return;
        }
        drv_motor_data_t decoded = {0};
        drv_motor_solve_dji(data, &decoded);
        s_motor_state.rx[motor_index].angle = decoded.angle;
        s_motor_state.rx[motor_index].speed = decoded.speed;
        s_motor_state.rx[motor_index].current = decoded.current;
        s_motor_state.rx_tick_ms[motor_index] = bsp_tim_get_tick_ms();
        s_motor_state.rx_valid_mask |= (uint8_t)(1U << motor_index);
    }
}

static void on_chassis_omega_feedback(uint32_t std_id, uint8_t *data,
                                      uint8_t len)
{
    float omega_z;

    (void)std_id;
    if (!data || len < sizeof(omega_z)) {
        return;
    }
    memcpy(&omega_z, data, sizeof(omega_z));
    if (!isfinite(omega_z)
        || fabsf(omega_z) > SENTRY_CHASSIS_VW_TAR_SPEED_MAX * 1.5f) {
        return;
    }

    s_chassis_feedback.vw_cur_speed = omega_z;
    s_chassis_feedback.vw_rx_tick_ms = bsp_tim_get_tick_ms();
    s_chassis_feedback.vw_is_valid = 1U;
}

/* 私有函数实现。 */

static void pid_init_all(void)
{
    s_pitch_ff.current = 0.0f;
    s_yaw_lat_ff.current_large = 0.0f;
    s_yaw_lat_ff.current_small = 0.0f;
    /* 阶段 1 双 Yaw 独立积分分离 + 速度前馈：大 yaw 放宽至 5°~12° 破滑环静摩擦，小 yaw 加速收敛。 */
    lib_pid_init(&s_pid_yaw_large, SENTRY_GIMBAL_L_YAW_KP, SENTRY_GIMBAL_L_YAW_KI, SENTRY_GIMBAL_L_YAW_KD,
                 0.0f, SENTRY_GIMBAL_L_YAW_KFF_SPEED,
                 0.0f, SENTRY_GIMBAL_L_YAW_MAX_FF_SPEED,
                 DRV_MOTOR_GM6020_CURRENT_MIN, DRV_MOTOR_GM6020_CURRENT_MAX,
                 SENTRY_GIMBAL_L_YAW_MAX_IOUT);
    lib_pid_set_integral_separation(&s_pid_yaw_large, SENTRY_GIMBAL_L_YAW_I_DEADBAND_RAD,
                                    SENTRY_GIMBAL_L_YAW_I_SEP_LOW_RAD, SENTRY_GIMBAL_L_YAW_I_SEP_HIGH_RAD);
    lib_pid_init(&s_pid_yaw_small, SENTRY_GIMBAL_S_YAW_KP, SENTRY_GIMBAL_S_YAW_KI, SENTRY_GIMBAL_S_YAW_KD,
                 0.0f, SENTRY_GIMBAL_S_YAW_KFF_SPEED,
                 0.0f, SENTRY_GIMBAL_S_YAW_MAX_FF_SPEED,
                 DRV_MOTOR_GM6020_CURRENT_MIN, DRV_MOTOR_GM6020_CURRENT_MAX,
                 SENTRY_GIMBAL_S_YAW_MAX_IOUT);
    lib_pid_set_integral_separation(&s_pid_yaw_small, SENTRY_GIMBAL_S_YAW_I_DEADBAND_RAD,
                                    SENTRY_GIMBAL_S_YAW_I_SEP_LOW_RAD, SENTRY_GIMBAL_S_YAW_I_SEP_HIGH_RAD);
    /* 阶段 2B Pitch 校准：15×15 Hz 双级低通 + kp=42000/ki=20000/kd=2200/kff_g=4350/kff_y=1600，
     * 对齐实测重力均衡(4166~4526 中值)、45 Hz 增益 220 < 红线、补齐速度前馈压低扫俯仰滞后。 */
    lib_pid_init(&s_pid_pitch, SENTRY_GIMBAL_PITCH_KP, SENTRY_GIMBAL_PITCH_KI, SENTRY_GIMBAL_PITCH_KD,
                 SENTRY_GIMBAL_PITCH_KFF_G, SENTRY_GIMBAL_PITCH_KFF_SPEED,
                 SENTRY_GIMBAL_PITCH_MAX_FF_G, SENTRY_GIMBAL_PITCH_MAX_FF_SPEED,
                 DRV_MOTOR_GM6020_CURRENT_MIN, DRV_MOTOR_GM6020_CURRENT_MAX,
                 SENTRY_GIMBAL_PITCH_MAX_IOUT);
    lib_pid_set_integral_separation(&s_pid_pitch, SENTRY_GIMBAL_I_DEADBAND_RAD,
                                    SENTRY_GIMBAL_I_SEP_LOW_RAD, SENTRY_GIMBAL_I_SEP_HIGH_RAD);
    lib_lpf_init(&s_pid_pitch.speed_lpf, SENTRY_GIMBAL_PITCH_SPEED_LPF_HZ);
    //kp26000.0f ki1000.0f kd900.0f kff_g3800.0f max_ff_g5000.0f
    /* 阶段 3C 拨弹盘速度环：kp=40/ki=280/ff=1000 + 积分分离 [200, 350] rad/s，脱离 14.4 Hz 半波极限环、消除空转负积分倒灌并稳住满载推力。 */
    lib_pid_init(&s_pid_disc, SENTRY_DISC_KP, SENTRY_DISC_KI, 0.0f,
                 SENTRY_DISC_FF_GAIN, 0.0f,
                 SENTRY_DISC_FF_LIMIT, 0.0f,
                 DRV_MOTOR_M2006_CURRENT_MIN, DRV_MOTOR_M2006_CURRENT_MAX,
                 SENTRY_DISC_MAX_IOUT);
    lib_pid_set_integral_separation(&s_pid_disc, 0.0f,
                                    SENTRY_DISC_I_SEP_LOW, SENTRY_DISC_I_SEP_HIGH);
    lib_pid_init(&s_pid_fric_l, SENTRY_FRICTION_KP, SENTRY_FRICTION_KI, 0.0f,
                 SENTRY_FRICTION_FF_GAIN, 0.0f,
                 SENTRY_FRICTION_FF_LIMIT, 0.0f,
                 -SENTRY_FRICTION_CURRENT_MAX, SENTRY_FRICTION_CURRENT_MAX,
                 SENTRY_FRICTION_MAX_IOUT);
    lib_pid_set_integral_separation(&s_pid_fric_l, 0.0f,
                                    SENTRY_FRICTION_I_SEP_LOW, SENTRY_FRICTION_I_SEP_HIGH);
    lib_pid_init(&s_pid_fric_r, SENTRY_FRICTION_KP, SENTRY_FRICTION_KI, 0.0f,
                 SENTRY_FRICTION_FF_GAIN, 0.0f,
                 SENTRY_FRICTION_FF_LIMIT, 0.0f,
                 -SENTRY_FRICTION_CURRENT_MAX, SENTRY_FRICTION_CURRENT_MAX,
                 SENTRY_FRICTION_MAX_IOUT);
    lib_pid_set_integral_separation(&s_pid_fric_r, 0.0f,
                                    SENTRY_FRICTION_I_SEP_LOW, SENTRY_FRICTION_I_SEP_HIGH);

    lib_lpf_init(&s_sampling.yaw_rate_lpf, 25.0f);
    lib_lpf_init(&s_yaw_small_rate_lpf,25.0f);
    lib_lpf_init(&s_motor_state.pitch_speed_lpf, SENTRY_GIMBAL_PITCH_SPEED_LPF_HZ);
    lib_lpf_init(&s_pitch_ff.bias_lpf, s_pitch_ff.bias_lpf.cutoff_hz);
    lib_lpf_init(&s_pitch_ff.dynamic_lpf, s_pitch_ff.dynamic_lpf.cutoff_hz);
    lib_lpf_init(&s_yaw_lat_ff.bias_lpf, s_yaw_lat_ff.bias_lpf.cutoff_hz);
    lib_lpf_init(&s_yaw_lat_ff.dynamic_lpf, s_yaw_lat_ff.dynamic_lpf.cutoff_hz);
}
static void disc_jam_clear_active(void)
{
    s_disc_jam.stall_ticks = 0U;
    s_disc_jam.reverse_ticks = 0U;
    s_disc_jam.cooldown_ticks = 0U;
}

static void launcher_reset(void)
{
    s_launch.disc_target = 0.0f;
    disc_jam_clear_active();
    memset(s_friction_impact, 0, sizeof(s_friction_impact));
    s_fric_ready = 0U;
    s_fric_stop_delay_ticks = 0U;
    s_motor_state.current[MOTOR_FRIC_L] = 0;
    s_motor_state.current[MOTOR_FRIC_R] = 0;
    s_motor_state.current[MOTOR_DISC] = 0;
    lib_pid_reset(&s_pid_disc);
    lib_pid_reset(&s_pid_fric_l);
    lib_pid_reset(&s_pid_fric_r);
}

static uint8_t disc_requested(uint8_t mode)
{
    return mode == APP_SENTRY_FIRE_ON || mode == APP_SENTRY_FIRE_REVERSE;
}

static void launcher_fault(uint8_t cause)
{
    s_launch.fault |= cause;
    s_launch.history |= cause;
    s_launch.events |= (uint32_t)cause << LAUNCH_FAULT_SHIFT;
    s_launch.stop_pending = 1U;
    /* 仅普通姿态超时保留原预转行为。显式动作失效、冲突、硬件故障直接撤全部输出。 */
    if (s_launch.fault == LAUNCH_POSE_TIMEOUT && !s_command_state.can.fire_override
        && s_command_state.data.fire != APP_SENTRY_FIRE_OFF) {
        s_command_state.data.fire = APP_SENTRY_FIRE_FIR;
        s_motor_state.current[MOTOR_DISC] = 0;
        lib_pid_reset(&s_pid_disc);
        s_launch.disc_target = 0.0f;
    } else {
        s_launch.zero_pending = 1U;
        s_command_state.data.fire = APP_SENTRY_FIRE_OFF;
        launcher_reset();
    }
}

static void launcher_check_feedback(uint32_t now)
{
    const uint32_t elapsed = now - s_launch.sample_ms;
    uint8_t missing = 0U;
    for (uint8_t i = 0U; i < 3U; ++i) {
        if (elapsed >= SENTRY_LAUNCHER_RX_TIMEOUT_MS
            || s_launch.age_ms[i] >= SENTRY_LAUNCHER_RX_TIMEOUT_MS - elapsed) {
            missing |= (uint8_t)(1U << i);
        }
    }
    if (missing) {
        s_launch.fresh = 0U;
        /* 首次等待云台启动时允许电机陆续上线。已就绪后任一失效均闭锁。 */
        if (s_startup.is_ready && (s_launch.fault & missing) != missing) launcher_fault(missing);
    } else if (!s_launch.fresh) {
        s_launch.fresh = 1U;
        s_launch.fresh_since_ms = now;
    }
}

static uint8_t can_pose_fresh(uint32_t now)
{
    return s_command_state.can.pose_is_valid
        && now - s_command_state.can.pose_tick_ms < SENTRY_GIMBAL_CAN_POSE_TIMEOUT_MS;
}

static void launcher_check_can_timeout(uint32_t now)
{
    if (!disc_requested(s_command_state.data.fire)) return;
    uint8_t cause = 0U;
    if (!can_pose_fresh(now) || s_command_state.scan.is_active) cause |= LAUNCH_POSE_TIMEOUT;
    if (s_command_state.can.fire_override
        && now - s_command_state.can.shoot_tick_ms >= SENTRY_CAN_SHOOT_TIMEOUT_MS) {
        cause |= LAUNCH_SHOOT_TIMEOUT;
    }
    if (cause) launcher_fault(cause);
}

/* stop_ack 必须来自当前控制源的新停止指令，不能用超时降级产生的 FIR/OFF 解锁。 */
static void launcher_apply_request(uint32_t now, uint8_t stop_ack)
{
    if (s_launch.fault) {
        if (!stop_ack || s_launch.tx_consecutive || !s_launch.fresh
            || now - s_launch.fresh_since_ms < SENTRY_LAUNCHER_RECOVERY_MS) return;
        s_launch.fault = 0U;
    }
    if (disc_requested(s_command_state.data.fire) && !disc_requested(s_launch.request)) {
        s_launch.stop_pending = 1U;
    }
    s_command_state.data.fire = s_launch.request;
}

static void launcher_clear_source(void)
{
    memset(&s_command_state.can, 0, sizeof(s_command_state.can));
    s_launch.request = APP_SENTRY_FIRE_OFF;
    s_command_state.data.fire = APP_SENTRY_FIRE_OFF;
    s_launch.stop_pending = 1U;
    launcher_reset();
}

static void gimbal_reset(void)
{
    s_pitch_vofa.events |= PITCH_DIAG_SKIPPED;
    s_remote_chassis_ramp = (app_sentry_velocity_ramp_t){0};
    lib_lpf_init(&s_yaw_small_rate_lpf,25.0f);
#if SENTRY_YAW_ID_ENABLE
    app_sentry_yaw_id_abort(&app_sentry_yaw_experiment_state, YAW_ID_GUARD);
#endif
    memset(s_motor_state.current, 0, sizeof(s_motor_state.current));
    s_command_state.data.fire = APP_SENTRY_FIRE_OFF;
    s_command_state.data.yaw_tar_speed = 0.0f;
    s_command_state.data.pitch_tar_speed = 0.0f;
    s_chassis_state.vx_tar_speed = 0;
    s_chassis_state.vy_tar_speed = 0;
    s_chassis_state.vw_tar_speed = 0;
    s_chassis_state.input_source = APP_GIMBAL_INPUT_ESTOP;
    s_chassis_state.emergency_stop = 1U;
    s_startup.is_ready = 0U;
    s_pitch_ff.bias_lpf.initialized = 0U;
    s_pitch_ff.bias_lpf.out = 0.0f;
    s_pitch_ff.dynamic_lpf.initialized = 0U;
    s_pitch_ff.dynamic_lpf.out = 0.0f;
    s_pitch_ff.current = 0.0f;
    s_yaw_lat_ff.bias_lpf.initialized = 0U;
    s_yaw_lat_ff.bias_lpf.out = 0.0f;
    s_yaw_lat_ff.dynamic_lpf.initialized = 0U;
    s_yaw_lat_ff.dynamic_lpf.out = 0.0f;
    s_yaw_lat_ff.current_large = 0.0f;
    s_yaw_lat_ff.current_small = 0.0f;
    s_pitch_ff_mute_ms = 0U;
    s_yaw_lat_ff_mute_ms = 0U;
    s_vqf_fire_hold_ms = 0U;
    if (s_sampling.instance && s_sampling.instance->algorithm == DRV_IMU_ALGO_VQF
        && s_sampling.instance->vqf_config.tau_acc != SENTRY_VQF_TAU_ACC_NORMAL) {
        (void)drv_imu_vqf_set_tau_acc(s_sampling.instance, SENTRY_VQF_TAU_ACC_NORMAL);
    }
    s_startup.is_settling = 0U;
    s_command_state.scan.is_active = 0U;
    yaw_control_reset();
    pitch_pid_reset();
    lib_lpf_init(&s_sampling.yaw_rate_lpf, 25.0f);
    lib_lpf_init(&s_motor_state.pitch_speed_lpf, SENTRY_GIMBAL_PITCH_SPEED_LPF_HZ);
    launcher_clear_source();
}
static void gimbal_update_cmd(const app_gimbal_dbus_input_t *input)
{
    app_gimbal_comm_rx_t can_rx;
    uint8_t updated_mask = 0U;

    if (!input) {
        return;
    }

    /* 非 CAN 模式也清空更新标志，防止切换控制源时执行旧指令。 */
    (void)app_gimbal_comm_read_rx(&can_rx, &updated_mask);

    if (s_chassis_state.input_source != input->source) {
        s_remote_chassis_ramp = (app_sentry_velocity_ramp_t){0};
        /* 丢弃切源前的 CAN 快照，上一来源的许可不能跨源使用。 */
        updated_mask = 0U;
        launcher_clear_source();
        s_command_state.scan.is_active = 0U;
        s_command_state.data.yaw_tar_speed = 0.0f;
        s_command_state.data.pitch_tar_speed = 0.0f;
        s_command_state.yaw_tar_angle = s_pose.euler.yaw;
        s_command_state.pitch_tar_angle = s_pose.euler.pitch;
        yaw_control_reset();
        pitch_pid_reset();
    }
    s_chassis_state.input_source = input->source;
    s_chassis_state.emergency_stop = (input->source == APP_GIMBAL_INPUT_ESTOP);
    if (s_chassis_state.emergency_stop) {
        s_remote_chassis_ramp = (app_sentry_velocity_ramp_t){0};
        s_chassis_state.vx_tar_speed = 0;
        s_chassis_state.vy_tar_speed = 0;
        s_chassis_state.vw_tar_speed = 0;
        return;
    }
    if (input->source == APP_GIMBAL_INPUT_CAN) {
        const uint32_t now = bsp_tim_get_tick_ms();
        /* 先检查旧许可，防止恰在过期边界到达的新 ON 掩盖之前的中断。 */
        launcher_check_can_timeout(now);
        if (now - can_rx.pose_tick_ms >= SENTRY_GIMBAL_CAN_POSE_TIMEOUT_MS) {
            updated_mask &= (uint8_t)~APP_GIMBAL_POSE_MASK;
        }
        s_command_state.data.yaw_tar_speed = 0.0f;
        s_command_state.data.pitch_tar_speed = 0.0f;
        if ((updated_mask & APP_GIMBAL_POSE_MASK) != 0U) {
            /* 增量命令从当前实际姿态接管，不能继续累加巡扫的跟踪误差。 */
            if (s_command_state.scan.is_active) {
                s_command_state.yaw_tar_angle = s_pose.euler.yaw;
                s_command_state.pitch_tar_angle = s_pose.euler.pitch;
                yaw_control_reset();
                pitch_pid_reset();
            }
            s_command_state.can.pose_tick_ms = can_rx.pose_tick_ms;
            s_command_state.can.pose_is_valid = 1U;
            s_command_state.scan.is_active = 0U;
        }
        gimbal_apply_can_cmd(&can_rx, updated_mask);
        launcher_check_can_timeout(now);
        if (!can_pose_fresh(now)) {
            s_command_state.can.pose_is_valid = 0U;
            if (SENTRY_GIMBAL_SCAN_ENABLE && !SENTRY_YAW_ID_ENABLE) {
                gimbal_scan_update();
            }
        }
        return;
    }

    s_command_state.data.mode = APP_SENTRY_GIMBAL_MODE_SPEED;
    s_launch.request = input->launcher_mode;
    launcher_apply_request(bsp_tim_get_tick_ms(), input->launcher_mode == APP_SENTRY_FIRE_OFF);
    s_command_state.data.yaw_tar_speed = -input->yaw_rate_norm * SENTRY_GIMBAL_YAW_TAR_SPEED_MAX;
    s_command_state.data.pitch_tar_speed = -input->pitch_rate_norm * SENTRY_GIMBAL_PITCH_TAR_SPEED_MAX;

    float vx_gimbal_tar_speed = input->chassis_vx_norm * SENTRY_CHASSIS_VX_TAR_SPEED_MAX;
    float vy_gimbal_tar_speed = input->chassis_vy_norm * SENTRY_CHASSIS_VY_TAR_SPEED_MAX;
    app_sentry_velocity_ramp_update_for_motion(&s_remote_chassis_ramp,
        vx_gimbal_tar_speed, vy_gimbal_tar_speed,
        input->chassis_omega_norm * SENTRY_CHASSIS_VW_TAR_SPEED_MAX, 0.001f);
    float vx_chassis_tar_speed;
    float vy_chassis_tar_speed;
    app_sentry_gimbal_velocity_to_chassis(s_remote_chassis_ramp.x, s_remote_chassis_ramp.y,
                                          &vx_chassis_tar_speed, &vy_chassis_tar_speed);
    s_chassis_state.vx_tar_speed = (int16_t)lroundf(vx_chassis_tar_speed);
    s_chassis_state.vy_tar_speed = (int16_t)lroundf(vy_chassis_tar_speed);
    s_chassis_state.vw_tar_speed = (int16_t)lroundf(input->chassis_omega_norm
        * SENTRY_CHASSIS_VW_TAR_SPEED_MAX / APP_CHASSIS_OMEGA_RAD_S_PER_LSB);

    s_command_state.yaw_tar_angle += s_command_state.data.yaw_tar_speed * 0.001f;
    s_command_state.pitch_tar_angle += s_command_state.data.pitch_tar_speed * 0.001f;
    s_command_state.yaw_tar_angle = lib_rad_norm(s_command_state.yaw_tar_angle);
    const float yaw_lead = lib_clamp(
        lib_get_shortest_path(s_command_state.yaw_tar_angle, s_pose.euler.yaw),
        -SENTRY_GIMBAL_YAW_LEAD_MAX_RAD, SENTRY_GIMBAL_YAW_LEAD_MAX_RAD);
    s_command_state.yaw_tar_angle = lib_rad_norm(s_pose.euler.yaw + yaw_lead);
}

static void gimbal_scan_update(void)
{
    if (!s_command_state.scan.is_active) {
        s_command_state.yaw_tar_angle = s_pose.euler.yaw;
        s_command_state.pitch_tar_angle = s_pose.euler.pitch;
        s_command_state.scan.pitch_increasing = 0U;
        s_command_state.scan.is_active = 1U;
        yaw_control_reset();
        pitch_pid_reset();
        return; /* 切入时只对齐目标，下个控制周期再推进。 */
    }

    s_command_state.data.mode = APP_SENTRY_GIMBAL_MODE_SPEED;
    s_command_state.data.yaw_tar_speed = SENTRY_GIMBAL_SCAN_YAW_SPEED;
    s_command_state.yaw_tar_angle = lib_rad_norm(s_command_state.yaw_tar_angle
        + SENTRY_GIMBAL_SCAN_YAW_SPEED * 0.001f);

    float platform_pitch = s_pose.euler.pitch + pitch_encoder_angle();
    float pitch_min = fmaxf(SENTRY_GIMBAL_SCAN_PITCH_MIN,
                            platform_pitch - SENTRY_GIMBAL_PITCH_JOINT_MAX);
    float pitch_max = fminf(SENTRY_GIMBAL_SCAN_PITCH_MAX,
                            platform_pitch - SENTRY_GIMBAL_PITCH_JOINT_MIN);
    if (pitch_min >= pitch_max) {
        /* 对地与关节范围没有交集时，交给 pitch_control 的现有限位处理。 */
        s_command_state.pitch_tar_angle = s_pose.euler.pitch;
        return;
    }

    float pitch_target = s_command_state.pitch_tar_angle
        + (s_command_state.scan.pitch_increasing ? SENTRY_GIMBAL_SCAN_PITCH_SPEED : -SENTRY_GIMBAL_SCAN_PITCH_SPEED) * 0.001f;
    if (pitch_target <= pitch_min) {
        pitch_target = pitch_min;
        s_command_state.scan.pitch_increasing = 1U;
    } else if (pitch_target >= pitch_max) {
        pitch_target = pitch_max;
        s_command_state.scan.pitch_increasing = 0U;
    }
    s_command_state.pitch_tar_angle = pitch_target;
    s_command_state.data.pitch_tar_speed =
        (s_command_state.scan.pitch_increasing ? SENTRY_GIMBAL_SCAN_PITCH_SPEED : -SENTRY_GIMBAL_SCAN_PITCH_SPEED);
}

static void gimbal_apply_can_cmd(const app_gimbal_comm_rx_t *rx,
                                 uint8_t updated_mask)
{
    if (!rx) {
        return;
    }
    if (updated_mask & APP_GIMBAL_COMM_UPDATE_SPEED_NO_SHOOT) {
        s_command_state.yaw_tar_angle = lib_rad_norm(
            s_command_state.yaw_tar_angle + rx->speed_no_shoot.yaw_inc);
        s_command_state.pitch_tar_angle += rx->speed_no_shoot.pitch_inc;
    }
    if (updated_mask & APP_GIMBAL_COMM_UPDATE_SPEED_SHOOT) {
        s_command_state.yaw_tar_angle = lib_rad_norm(
            s_command_state.yaw_tar_angle + rx->speed_shoot.yaw_inc);
        s_command_state.pitch_tar_angle += rx->speed_shoot.pitch_inc;
    }
    if (updated_mask & APP_GIMBAL_COMM_UPDATE_ANGLE_NO_SHOOT) {
        s_command_state.yaw_tar_angle = lib_rad_norm(rx->angle_no_shoot.yaw_abs);
        s_command_state.pitch_tar_angle = rx->angle_no_shoot.pitch_abs;
    }
    if (updated_mask & APP_GIMBAL_COMM_UPDATE_ANGLE_SHOOT) {
        s_command_state.yaw_tar_angle = lib_rad_norm(rx->angle_shoot.yaw_abs);
        s_command_state.pitch_tar_angle = rx->angle_shoot.pitch_abs;
    }
    if (!(updated_mask & (APP_GIMBAL_POSE_MASK | APP_GIMBAL_COMM_UPDATE_SHOOT))) return;
    const uint32_t now = bsp_tim_get_tick_ms();
    s_launch.adopted_ms = now;
    const uint8_t seen = rx->pose_seen | (updated_mask & APP_GIMBAL_COMM_UPDATE_SHOOT);
    s_launch.events |= (uint32_t)(seen >> 1U) << LAUNCH_CMD_SHIFT;
    uint8_t stop_ack = 0U;
    if (updated_mask & APP_GIMBAL_COMM_UPDATE_SHOOT) {
        /* 接管权保持到切源。正反转的许可另按接收时间失效，绝不回落到旧姿态请求。 */
        s_command_state.can.fire_override = 1U;
        s_command_state.can.shoot_tick_ms = rx->shoot_tick_ms;
        const uint8_t sw = rx->shoot.shoot_switch, back = rx->shoot.retreat;
        if (sw == 0xFFU && back == 0U) s_launch.request = APP_SENTRY_FIRE_ON;
        else if (sw == 0xFFU && back == 0xFFU) s_launch.request = APP_SENTRY_FIRE_FIR;
        else if (sw == 0U && back == 0xFFU) s_launch.request = APP_SENTRY_FIRE_REVERSE;
        else s_launch.request = APP_SENTRY_FIRE_OFF;
        stop_ack = (sw == back && (sw == 0U || sw == 0xFFU));
        if (now - rx->shoot_tick_ms >= SENTRY_CAN_SHOOT_TIMEOUT_MS) {
            launcher_fault(LAUNCH_SHOOT_TIMEOUT);
            return;
        }
    } else if (!s_command_state.can.fire_override) {
        stop_ack = (updated_mask & (APP_GIMBAL_COMM_UPDATE_ANGLE_NO_SHOOT
                                  | APP_GIMBAL_COMM_UPDATE_SPEED_NO_SHOOT)) != 0U;
        s_launch.request = stop_ack ? APP_SENTRY_FIRE_FIR : APP_SENTRY_FIRE_ON;
    }
    if (rx->pose_mixed && (updated_mask & APP_GIMBAL_POSE_MASK)) {
        ++s_launch.mixed_count;
        launcher_fault(LAUNCH_MIXED);
        return;
    }
    launcher_apply_request(now, stop_ack);
}

static float gimbal_coord_trans(void)
{
    float large_yaw_cur_angle = lib_get_shortest_path(
        lib_enc_conv((float)s_motor_state.feedback[MOTOR_YAW_L].angle, LIB_ENC13_TO_RAD),
        lib_enc_conv((float)SENTRY_GIMBAL_L_YAW_ZERO, LIB_ENC13_TO_RAD));
    float small_yaw_cur_angle = lib_get_shortest_path(
        lib_enc_conv((float)s_motor_state.feedback[MOTOR_YAW_S].angle, LIB_ENC13_TO_RAD),
        lib_enc_conv((float)SENTRY_GIMBAL_S_YAW_ZERO, LIB_ENC13_TO_RAD));

    return lib_rad_norm(
        -SENTRY_GIMBAL_L_YAW_DIR * large_yaw_cur_angle
        - SENTRY_GIMBAL_S_YAW_DIR * small_yaw_cur_angle);
}

void app_sentry_gimbal_velocity_to_chassis(float vx_gimbal, float vy_gimbal,
                                           float *vx_chassis, float *vy_chassis)
{
    if (!vx_chassis || !vy_chassis) {
        return;
    }

    float yaw_rel = gimbal_coord_trans();
    float cos_yaw = cosf(yaw_rel);
    float sin_yaw = sinf(yaw_rel);
    /* 两个平移轴的实车方向都与命令相反，统一反转转换后的平面速度。 */
    *vx_chassis = -(cos_yaw * vx_gimbal + sin_yaw * vy_gimbal);
    *vy_chassis = -(sin_yaw * vx_gimbal - cos_yaw * vy_gimbal);
}

static void gimbal_send_chassis_cmd(void)
{
    uint8_t data[8] = {0};
    if (s_chassis_state.input_source == APP_GIMBAL_INPUT_CAN) {
        s_chassis_tx_stats.tx_can_skip_count++;
        return;
    }
    int16_t vx = s_chassis_state.emergency_stop ? SENTRY_CHASSIS_ESTOP
                                           : s_chassis_state.vx_tar_speed;

    memcpy(data, &vx, sizeof(vx));
    memcpy(data + 2, &s_chassis_state.vy_tar_speed, sizeof(s_chassis_state.vy_tar_speed));
    memcpy(data + 4, &s_chassis_state.vw_tar_speed, sizeof(s_chassis_state.vw_tar_speed));
    s_chassis_tx_stats.tx_attempt_count++;
    uint8_t result = bsp_can_tx(&hcan1, APP_CHASSIS_CAN_ID_SPEED_CMD, data);
    s_chassis_tx_stats.last_tx_result = result;
    if (result == 0U) {
        s_chassis_tx_stats.tx_accept_count++;
    } else {
        s_chassis_tx_stats.tx_fail_count++;
    }
}

static float pitch_encoder_angle(void)
{
    return lib_enc13_relative_rad(
        s_motor_state.feedback[MOTOR_PITCH].angle, SENTRY_GIMBAL_PITCH_ZERO);
}

static void imu_fusion(void)
{
    if (!s_sampling.instance) {
        return;
    }
    drv_imu_quat_to_euler(s_sampling.instance);

    s_pose.euler.yaw = lib_deg_to_rad(s_sampling.instance->euler.yaw);

    s_pose.euler.pitch = lib_deg_to_rad(s_sampling.instance->euler.roll)
        - pitch_encoder_angle();
    /* 此处 euler 已消除固定竖装角：等效水平 IMU x 对应云台 y，y 对应云台 -x。
     * 默认 IMU 欧拉角分解映射到云台 ZYX 后，roll = -IMU pitch。
     * pitch 按平台倾角减去俯仰关节编码器相对零位角进行补偿。 */
    s_pose.euler.roll = -lib_deg_to_rad(s_sampling.instance->euler.pitch);

    drv_imu_real_t body_gyro;
    drv_imu_get_body_gyro(s_sampling.instance, &body_gyro);
    s_pose.yaw_rate = lib_lpf_update(&s_sampling.yaw_rate_lpf, body_gyro.z, 0.001f);

    if (s_command_state.data.fire == APP_SENTRY_FIRE_ON) {
        s_pitch_ff_mute_ms = SENTRY_PITCH_FF_FIRE_MUTE_MS;
    } else if (s_pitch_ff_mute_ms > 0U) {
        s_pitch_ff_mute_ms--;
    }

    drv_imu_real_t body_acc;
    drv_imu_get_body_acc(s_sampling.instance, &body_acc);
    const float acc_y_raw = body_acc.y;
    if (s_pitch_ff_mute_ms > 0U) {
        /* 连发及余震期间冻结慢基线并屏蔽前馈，防止枪管后坐力激励 pitch 点头。 */
        const float acc_bias = s_pitch_ff.bias_lpf.initialized
            ? s_pitch_ff.bias_lpf.out : acc_y_raw;
        (void)lib_lpf_update(&s_pitch_ff.dynamic_lpf, acc_y_raw - acc_bias, 0.001f);
        s_pitch_ff.current = 0.0f;
    } else {
        const float acc_bias = lib_lpf_update(
            &s_pitch_ff.bias_lpf, acc_y_raw, 0.001f);
        const float acc_dynamic = acc_y_raw - acc_bias;
        const float acc_smoothed = lib_lpf_update(
            &s_pitch_ff.dynamic_lpf, acc_dynamic, 0.001f);

        const float acc_deadband = isfinite(s_pitch_ff.deadband)
            ? lib_clamp(s_pitch_ff.deadband, 0.0f, 1.0f)
            : 0.0f;
        float acc_shaped;
        if (fabsf(acc_smoothed) <= acc_deadband) {
            acc_shaped = 0.0f;
        } else {
            acc_shaped = copysignf(
                fabsf(acc_smoothed) - acc_deadband,
                acc_smoothed);
        }

        const float acc_ff_gain = isfinite(s_pitch_ff.gain)
            ? lib_clamp(s_pitch_ff.gain, -10000.0f, 10000.0f)
            : 0.0f;
        const float acc_ff_limit = isfinite(s_pitch_ff.limit)
            ? lib_clamp(s_pitch_ff.limit, 0.0f, 7000.0f)
            : 0.0f;
        s_pitch_ff.current = lib_clamp(
            acc_ff_gain * acc_shaped,
            -acc_ff_limit, acc_ff_limit);
    }

    const float acc_x_raw = body_acc.x;
    const float acc_norm = sqrtf(body_acc.x * body_acc.x
        + body_acc.y * body_acc.y + body_acc.z * body_acc.z);
    if ((isfinite(body_gyro.z)
         && fabsf(body_gyro.z) > SENTRY_YAW_LAT_FF_MUTE_GYRO_Z_RAD_S)
        || (isfinite(s_command_state.data.yaw_tar_speed)
            && fabsf(s_command_state.data.yaw_tar_speed) > SENTRY_YAW_LAT_FF_MUTE_TAR_SPEED_RAD_S)
        || (isfinite(acc_norm)
            && fabsf(acc_norm - 1.0f) > SENTRY_YAW_LAT_FF_MUTE_ACC_ERR_G)) {
        s_yaw_lat_ff_mute_ms = SENTRY_YAW_LAT_FF_MUTE_HOLD_MS;
    } else if (s_yaw_lat_ff_mute_ms > 0U) {
        s_yaw_lat_ff_mute_ms--;
    }
    if (!isfinite(acc_x_raw)) {
        s_yaw_lat_ff.current_large = 0.0f;
        s_yaw_lat_ff.current_small = 0.0f;
    } else if (s_pitch_ff_mute_ms > 0U || s_yaw_lat_ff_mute_ms > 0U) {
        /* 开火、猛甩头、急反打或撞击期间冻结慢基线并屏蔽前馈，防止正反馈弹射与乒乓反弹。 */
        const float lat_bias = s_yaw_lat_ff.bias_lpf.initialized
            ? s_yaw_lat_ff.bias_lpf.out : acc_x_raw;
        (void)lib_lpf_update(&s_yaw_lat_ff.dynamic_lpf, acc_x_raw - lat_bias, 0.001f);
        s_yaw_lat_ff.current_large = 0.0f;
        s_yaw_lat_ff.current_small = 0.0f;
    } else {
        const float lat_bias = lib_lpf_update(
            &s_yaw_lat_ff.bias_lpf, acc_x_raw, 0.001f);
        const float lat_dynamic = acc_x_raw - lat_bias;
        const float lat_smoothed = lib_lpf_update(
            &s_yaw_lat_ff.dynamic_lpf, lat_dynamic, 0.001f);

        const float lat_deadband = isfinite(g_sentry_yaw_lat_ff_tune.deadband)
            ? lib_clamp(g_sentry_yaw_lat_ff_tune.deadband, 0.0f, 1.0f)
            : 0.0f;
        const float lat_gain_large = isfinite(g_sentry_yaw_lat_ff_tune.gain_large)
            ? lib_clamp(g_sentry_yaw_lat_ff_tune.gain_large, -30000.0f, 30000.0f)
            : 0.0f;
        const float lat_gain_small = isfinite(g_sentry_yaw_lat_ff_tune.gain_small)
            ? lib_clamp(g_sentry_yaw_lat_ff_tune.gain_small, -15000.0f, 15000.0f)
            : 0.0f;
        const float lat_limit_large = isfinite(g_sentry_yaw_lat_ff_tune.limit_large)
            ? lib_clamp(g_sentry_yaw_lat_ff_tune.limit_large, 0.0f, 12000.0f)
            : 0.0f;
        const float lat_limit_small = isfinite(g_sentry_yaw_lat_ff_tune.limit_small)
            ? lib_clamp(g_sentry_yaw_lat_ff_tune.limit_small, 0.0f, 6000.0f)
            : 0.0f;

        s_yaw_lat_ff.deadband = lat_deadband;
        s_yaw_lat_ff.gain_large = lat_gain_large;
        s_yaw_lat_ff.gain_small = lat_gain_small;
        s_yaw_lat_ff.limit_large = lat_limit_large;
        s_yaw_lat_ff.limit_small = lat_limit_small;

        float lat_shaped;
        if (fabsf(lat_smoothed) <= lat_deadband) {
            lat_shaped = 0.0f;
        } else {
            lat_shaped = copysignf(
                fabsf(lat_smoothed) - lat_deadband,
                lat_smoothed);
        }

        s_yaw_lat_ff.current_large = lib_clamp(
            lat_gain_large * lat_shaped,
            -lat_limit_large, lat_limit_large);
        s_yaw_lat_ff.current_small = lib_clamp(
            lat_gain_small * lat_shaped,
            -lat_limit_small, lat_limit_small);
    }

}

/* 参数校验只检查部署格式；稳定性/可控性在离线设计与实车验证中检查。 */
static inline uint8_t yaw_lq_config_valid(const app_sentry_yaw_lq_config_t *cfg)
{
    if (!cfg->gains_ready) return 0U;
    if (!isfinite(cfg->rate_feedforward) || cfg->rate_feedforward < 0.f || cfg->rate_feedforward > 1.f) return 0U;
    for (unsigned i = 0; i < 2; ++i) {
        if (!isfinite(cfg->integral_limit[i]) || cfg->integral_limit[i] <= 0.0f)
            return 0U;
        if (!isfinite(cfg->integral_output_limit[i]) || cfg->integral_output_limit[i] < 0.f) return 0U;
        for (unsigned j = 0; j < 4; ++j)
            if (!isfinite(cfg->k_lqr[i][j])) return 0U;
        for (unsigned j = 0; j < 6; ++j)
            if (!isfinite(cfg->k_lqi[i][j])) return 0U;
    }
    /* 运行时只使用 K；Q/R 是设计记录，不在 MCU 上求解。 */
    return 1U;
}

static inline uint8_t yaw_lq_feedback(const app_sentry_yaw_lq_config_t *cfg,
                               app_sentry_yaw_lq_state_t *state)
{
    for (unsigned j = 0; j < 4; ++j)
        if (!isfinite(state->x[j])) goto fault;
    for (unsigned j = 0; j < 2; ++j)
        if (!isfinite(state->integral[j])) goto fault;
    for (unsigned i = 0; i < 2; ++i) {
        float u = 0.0f;
        for (unsigned j = 0; j < 4; ++j) {
            u -= (state->active_algorithm == SENTRY_YAW_ALGO_LQI
                  ? cfg->k_lqi[i][j] : cfg->k_lqr[i][j]) * state->x[j];
        }
        if (state->active_algorithm == SENTRY_YAW_ALGO_LQI) {
            for (unsigned j = 0; j < 2; ++j)
                u -= cfg->k_lqi[i][4+j] * state->integral[j];
        }
        if (!isfinite(u)) goto fault;
        state->raw[i] = u;
    }
    state->fault = 0U;
    return 1U;
fault:
    memset(state->raw, 0, sizeof(state->raw));
    memset(state->applied, 0, sizeof(state->applied));
    memset(state->integral, 0, sizeof(state->integral));
    state->fault = 1U;
    return 0U;
}

/* 使用 z[k] 计算 u[k]，再更新 z[k+1]，与离线增广模型严格一致。
 * 统一积分律：z'=e+2*inv(Ki)*(u_raw-u_applied)。无停车/运动分支。
 * 未饱和时为标准LQI积分；饱和/软限位时回算，减少积分积累。 */
static void yaw_lq_integrate(const app_sentry_yaw_lq_config_t *cfg,
                              app_sentry_yaw_lq_state_t *state)
{
    state->saturated = fabsf(state->raw[0] - state->applied[0]) > 0.01f
                    || fabsf(state->raw[1] - state->applied[1]) > 0.01f;
    if (state->active_algorithm != SENTRY_YAW_ALGO_LQI) return;
#if SENTRY_YAW_ESO_MODE == SENTRY_YAW_ESO_COMPENSATE
    /* Hand over the old integral bias smoothly; never accumulate against ESO. */
    if (s_yaw_eso.active || fabsf(s_yaw_eso.compensation[0]) > .01f
        || fabsf(s_yaw_eso.compensation[1]) > .01f) {
        state->integral[0] *= .999f; // approximately 1 s decay at 1 kHz
        state->integral[1] *= .999f;
        return;
    }
#endif
    float correction[2]={0,0};
    float a=cfg->k_lqi[0][4],b=cfg->k_lqi[0][5],c=cfg->k_lqi[1][4],d=cfg->k_lqi[1][5];
    float det=a*d-b*c;
    if(fabsf(det)>1e-6f) {
        float du0=state->raw[0]-state->applied[0],du1=state->raw[1]-state->applied[1];
        correction[0]=2.f*(d*du0-b*du1)/det;
        correction[1]=2.f*(-c*du0+a*du1)/det;
    } else if(state->saturated) return;
    for (unsigned i = 0; i < 2; ++i)
        state->integral[i] = lib_clamp(state->integral[i] + 0.001f * (state->x[i]+correction[i]),
                                     -cfg->integral_limit[i], cfg->integral_limit[i]);
    /* Bound the actual coupled integral contribution, not only its coordinates.
     * Uniform scaling preserves direction and the existing state bounds. */
    float scale=1.f;
    for (unsigned i=0;i<2;++i) {
        float contribution=fabsf(cfg->k_lqi[i][4]*state->integral[0]
                              +cfg->k_lqi[i][5]*state->integral[1]);
        float limit=cfg->integral_output_limit[i];
        if (limit>0.f && contribution>limit) scale=fminf(scale,limit/contribution);
    }
    state->integral[0]*=scale;
    state->integral[1]*=scale;
}

#if SENTRY_YAW_ALGORITHM != SENTRY_YAW_ALGO_PID
/** @brief 构造内环误差。滤波和规划只修改控制副本，机械保护及 ESO 仍读取原始反馈。 */
static void yaw_lq_prepare(float yaw, float joint, float joint_rate)
{
    float rate = s_pose.yaw_rate;
    const float target = s_command_state.yaw_tar_angle;
    const float target_rate = s_command_state.data.yaw_tar_speed;
#if SENTRY_YAW_KF_ENABLED
    app_sentry_yaw_kf_update(&s_yaw_kf, yaw, rate, joint, joint_rate);
#if SENTRY_YAW_KF_MODE == SENTRY_YAW_APPLY
    if (s_yaw_kf.ready) {
        yaw = s_yaw_kf.sight.angle;
        rate = s_yaw_kf.sight.rate;
        joint = s_yaw_kf.joint.angle;
        joint_rate = s_yaw_kf.joint.rate;
    }
#endif
#endif
    /* IMU 位于小 yaw。平行竖直轴近似下，视线速度减小关节速度得到大 yaw 对地速度。 */
    s_yaw_lq.x[0] = -lib_get_shortest_path(target, yaw);
    s_yaw_lq.x[1] = joint;
    s_yaw_lq.x[2] = rate - joint_rate - s_yaw_lq_config.rate_feedforward*target_rate;
    s_yaw_lq.x[3] = joint_rate;
#if SENTRY_YAW_MPC_ENABLED
    app_sentry_yaw_mpc_update(&s_yaw_lq_config, s_yaw_lq.x, target, target_rate, bsp_tim_get_tick_us());
#endif
}
#endif

static void yaw_pid_control(void)
{
#if SENTRY_YAW_ID_ENABLE && SENTRY_YAW_FRICTION_ENABLE
    if (app_sentry_yaw_experiment_state.phase==YAW_ID_ABORT) {
        s_motor_state.current[MOTOR_YAW_L]=s_motor_state.current[MOTOR_YAW_S]=0;
        lib_pid_reset(&s_pid_yaw_large);lib_pid_reset(&s_pid_yaw_small);
        return;
    }
#endif
    float yaw_cur_angle = s_pose.euler.yaw;
    float small_yaw_cur_angle = SENTRY_GIMBAL_S_YAW_DIR * lib_enc13_relative_rad(
        s_motor_state.feedback[MOTOR_YAW_S].angle, SENTRY_GIMBAL_S_YAW_ZERO);
    const float small_yaw_err = lib_get_shortest_path(
        s_command_state.yaw_tar_angle, yaw_cur_angle);
    float small_yaw_tar_angle = yaw_cur_angle + small_yaw_err;
    /* 大 yaw 误差 = 视线最短误差 + 小 yaw 机械关节角（不二次绕回 ±π，防止 |small_err + sJ| > 180° 时大 yaw 反向暴走）。 */
    float large_yaw_tar_angle = yaw_cur_angle + small_yaw_err + small_yaw_cur_angle;
    float small_yaw_cur_speed = SENTRY_GIMBAL_S_YAW_DIR * lib_rpm_to_rad_s(
        (float)s_motor_state.feedback[MOTOR_YAW_S].speed);
#if SENTRY_YAW_ALGORITHM != SENTRY_YAW_ALGO_PID
    float small_yaw_filtered_speed=lib_lpf_update(&s_yaw_small_rate_lpf,small_yaw_cur_speed,.001f);
#endif
    float large_yaw_ground_speed;
    float small_yaw_ground_speed;
    float small_yaw_current;
    float large_yaw_current;
    float limit_weight = 0.0f;
    drv_imu_real_t body_gyro = {0};

    drv_imu_get_body_gyro(s_sampling.instance, &body_gyro);

    /*
     * 大小Yaw统一使用IMU实测角速度：
     * 小Yaw平台对地角速度 = IMU Z轴角速度；
     * 大Yaw平台对地角速度 = IMU Z轴角速度 - 小Yaw相对角速度。
     */
    large_yaw_ground_speed =
        body_gyro.z - small_yaw_cur_speed;
    small_yaw_ground_speed =
        body_gyro.z;

    s_yaw_lq.active_algorithm = SENTRY_YAW_ALGO_PID;
    s_yaw_lq.configured = 0U;
    s_yaw_lq.fault = 0U;
#if SENTRY_YAW_ALGORITHM != SENTRY_YAW_ALGO_PID
    s_yaw_lq.configured = yaw_lq_config_valid(&s_yaw_lq_config);
    if (s_yaw_lq.configured) {
        s_yaw_lq.active_algorithm = SENTRY_YAW_ALGORITHM;
        yaw_lq_prepare(yaw_cur_angle, small_yaw_cur_angle, small_yaw_filtered_speed);
        if (!yaw_lq_feedback(&s_yaw_lq_config, &s_yaw_lq)) {
            s_motor_state.current[MOTOR_YAW_L] = 0;
            s_motor_state.current[MOTOR_YAW_S] = 0;
            return;
        }
        large_yaw_current = s_yaw_lq.raw[0];
        small_yaw_current = s_yaw_lq.raw[1];
    } else
#endif
    {
        const float yaw_ff_speed = s_command_state.data.yaw_tar_speed;
        float small_yaw_ff_speed = yaw_ff_speed;
        if ((small_yaw_cur_angle > SENTRY_GIMBAL_S_YAW_LIMIT - SENTRY_GIMBAL_S_YAW_SOFT_ZONE
             && small_yaw_ff_speed > 0.0f)
            || (small_yaw_cur_angle < -SENTRY_GIMBAL_S_YAW_LIMIT + SENTRY_GIMBAL_S_YAW_SOFT_ZONE
                && small_yaw_ff_speed < 0.0f)) {
            /* 小 yaw 进入软限位减速区时屏蔽向外速度前馈，大 yaw 继续前馈跟进。 */
            small_yaw_ff_speed = 0.0f;
        }
        small_yaw_current = lib_pid_pos_calc(
            &s_pid_yaw_small, small_yaw_tar_angle, yaw_cur_angle,
            0.0f, small_yaw_ff_speed, small_yaw_ground_speed, 0.001f);
        large_yaw_current = lib_pid_pos_calc(
            &s_pid_yaw_large, large_yaw_tar_angle, yaw_cur_angle,
            0.0f, yaw_ff_speed, large_yaw_ground_speed, 0.001f);
        if (fabsf(yaw_ff_speed) <= SENTRY_YAW_LAT_FF_MUTE_TAR_SPEED_RAD_S) {
            large_yaw_current += s_yaw_lat_ff.current_large;
            small_yaw_current += s_yaw_lat_ff.current_small;
        }
        s_yaw_lq.raw[0] = large_yaw_current;
        s_yaw_lq.raw[1] = small_yaw_current;
    }
#if SENTRY_YAW_ID_ENABLE
    app_sentry_yaw_experiment_state.baseline[0] = large_yaw_current;
    app_sentry_yaw_experiment_state.baseline[1] = small_yaw_current;
#if SENTRY_YAW_FRICTION_ENABLE
    if (app_sentry_yaw_experiment_state.phase==YAW_ID_RUN) {
        if (app_sentry_yaw_experiment_state.axes==1) {large_yaw_current=0;lib_pid_reset(&s_pid_yaw_large);}
        else {small_yaw_current=0;lib_pid_reset(&s_pid_yaw_small);}
    }
#endif
    large_yaw_current += app_sentry_yaw_experiment_state.excitation[0];
    small_yaw_current += app_sentry_yaw_experiment_state.excitation[1];
    s_yaw_lq.raw[0] = large_yaw_current;
    s_yaw_lq.raw[1] = small_yaw_current;
#endif

#if SENTRY_YAW_ESO_MODE != SENTRY_YAW_ESO_OFF
#if SENTRY_YAW_ALGORITHM != SENTRY_YAW_ALGO_PID
    float eso_small_rate=small_yaw_filtered_speed;
#else
    float eso_small_rate=lib_lpf_update(&s_yaw_small_rate_lpf,small_yaw_cur_speed,.001f);
#endif
    float physical[4] = {yaw_cur_angle, small_yaw_cur_angle,
        s_pose.yaw_rate-eso_small_rate, eso_small_rate};
    uint8_t allow_eso = SENTRY_YAW_ESO_MODE == SENTRY_YAW_ESO_COMPENSATE
        && s_yaw_lq.active_algorithm != SENTRY_YAW_ALGO_PID && !s_yaw_lq.saturated;
    app_sentry_yaw_eso_update(&s_yaw_eso_config, &s_yaw_eso, physical,
        bsp_tim_get_tick_us(), allow_eso);
    large_yaw_current += s_yaw_eso.compensation[0];
    small_yaw_current += s_yaw_eso.compensation[1];
    s_yaw_lq.raw[0] = large_yaw_current;
    s_yaw_lq.raw[1] = small_yaw_current;
#endif

    if (small_yaw_cur_angle > SENTRY_GIMBAL_S_YAW_LIMIT - SENTRY_GIMBAL_S_YAW_SOFT_ZONE) {
        limit_weight = lib_remap_clamp(small_yaw_cur_angle,
            SENTRY_GIMBAL_S_YAW_LIMIT - SENTRY_GIMBAL_S_YAW_SOFT_ZONE,
            SENTRY_GIMBAL_S_YAW_LIMIT, 0.0f, 1.0f);
        if (small_yaw_current > 0.0f) {
            small_yaw_current *= 1.0f - limit_weight;
            s_pid_yaw_small.integral = 0.0f;
        }
        if (small_yaw_cur_speed > 0.0f) {
            small_yaw_current -= SENTRY_GIMBAL_S_YAW_BRAKE_GAIN
                               * limit_weight * small_yaw_cur_speed;
            s_pid_yaw_small.integral = 0.0f;
        }
    } else if (small_yaw_cur_angle < -SENTRY_GIMBAL_S_YAW_LIMIT + SENTRY_GIMBAL_S_YAW_SOFT_ZONE) {
        limit_weight = lib_remap_clamp(small_yaw_cur_angle,
            -SENTRY_GIMBAL_S_YAW_LIMIT,
            -SENTRY_GIMBAL_S_YAW_LIMIT + SENTRY_GIMBAL_S_YAW_SOFT_ZONE, 1.0f, 0.0f);
        if (small_yaw_current < 0.0f) {
            small_yaw_current *= 1.0f - limit_weight;
            s_pid_yaw_small.integral = 0.0f;
        }
        if (small_yaw_cur_speed < 0.0f) {
            small_yaw_current -= SENTRY_GIMBAL_S_YAW_BRAKE_GAIN
                               * limit_weight * small_yaw_cur_speed;
            s_pid_yaw_small.integral = 0.0f;
        }
    }

#if SENTRY_YAW_ALGORITHM != SENTRY_YAW_ALGO_PID
    if (s_yaw_lq.active_algorithm != SENTRY_YAW_ALGO_PID) {
        large_yaw_current=lib_clamp(large_yaw_current,-(float)SENTRY_YAW_LQ_L_LIMIT,(float)SENTRY_YAW_LQ_L_LIMIT);
        small_yaw_current=lib_clamp(small_yaw_current,-(float)SENTRY_YAW_LQ_S_LIMIT,(float)SENTRY_YAW_LQ_S_LIMIT);
    }
#endif
    small_yaw_current = lib_clamp(small_yaw_current,
        DRV_MOTOR_GM6020_CURRENT_MIN, DRV_MOTOR_GM6020_CURRENT_MAX);
    large_yaw_current = lib_clamp(large_yaw_current,
        DRV_MOTOR_GM6020_CURRENT_MIN, DRV_MOTOR_GM6020_CURRENT_MAX);
    s_yaw_lq.applied[0] = large_yaw_current;
    s_yaw_lq.applied[1] = small_yaw_current;
    yaw_lq_integrate(&s_yaw_lq_config, &s_yaw_lq);
#if SENTRY_YAW_ID_ENABLE
    if (s_yaw_lq.saturated) app_sentry_yaw_experiment_state.flags |= YAW_ID_CLIPPED;
#endif
    s_motor_state.current[MOTOR_YAW_L] = (int16_t)(
        SENTRY_GIMBAL_L_YAW_DIR * large_yaw_current);
    s_pid_yaw_small.out = small_yaw_current;
    s_motor_state.current[MOTOR_YAW_S] = (int16_t)(
        SENTRY_GIMBAL_S_YAW_DIR * small_yaw_current);
}
static void pitch_control(void)
{
    float pitch_cur_angle = s_pose.euler.pitch;
    float pitch_joint_angle = pitch_encoder_angle();
    float platform_pitch = pitch_cur_angle + pitch_joint_angle;
    float pitch_tar_angle;
    float pitch_current;

    const float raw_pitch_tar = s_command_state.pitch_tar_angle;
    s_command_state.pitch_tar_angle = lib_clamp(s_command_state.pitch_tar_angle,
        SENTRY_GIMBAL_PITCH_MIN, SENTRY_GIMBAL_PITCH_MAX);
    /* pitch = 平台倾角 - 编码器角；编码器上限对应 pitch 下限。 */
    pitch_tar_angle = lib_clamp(s_command_state.pitch_tar_angle,
        platform_pitch - SENTRY_GIMBAL_PITCH_JOINT_MAX,
        platform_pitch - SENTRY_GIMBAL_PITCH_JOINT_MIN);
    /* 目标触及对地或关节限位时关闭速度前馈，防止按住摇杆顶限位把枪管推出边界。 */
    const float pitch_ff_speed = (pitch_tar_angle != raw_pitch_tar)
        ? 0.0f : s_command_state.data.pitch_tar_speed;

    /* 位置环输出反向映射到电机电流；重力前馈与目标速度前馈均保持对应方向。 */
    const float gravity_cos = cosf(pitch_cur_angle);
    pitch_current = -lib_pid_pos_calc(
        &s_pid_pitch, pitch_tar_angle, pitch_cur_angle,
        -gravity_cos, pitch_ff_speed,
        s_motor_state.pitch_cur_speed, 0.001f);

    /* 在软限位可能清空积分前读取，符号与电机电流一致。 */
    s_pitch_vofa.integral = -s_pid_pitch.ki * s_pid_pitch.integral;
    if (fabsf(s_pitch_vofa.integral) >= fabsf(s_pid_pitch.max_iout) - 0.001f) {
        s_pitch_vofa.events |= PITCH_DIAG_I_LIMIT;
    }
    if (pitch_tar_angle != s_command_state.pitch_tar_angle) {
        s_pitch_vofa.events |= PITCH_DIAG_TARGET_CLAMP;
    }

    pitch_current = lib_clamp(
        pitch_current + s_pitch_ff.current,
        DRV_MOTOR_GM6020_CURRENT_MIN, DRV_MOTOR_GM6020_CURRENT_MAX);

    /* 机械软限位只看关节角；仅削减继续向外的电流，保留向内恢复能力。 */
    if (pitch_current > 0.0f
        && pitch_joint_angle > SENTRY_GIMBAL_PITCH_JOINT_MAX - SENTRY_GIMBAL_PITCH_SOFT_ZONE) {
        pitch_current *= lib_remap_clamp(pitch_joint_angle,
            SENTRY_GIMBAL_PITCH_JOINT_MAX - SENTRY_GIMBAL_PITCH_SOFT_ZONE,
            SENTRY_GIMBAL_PITCH_JOINT_MAX, 1.0f, 0.0f);
        s_pid_pitch.integral = 0.0f;
        s_pitch_vofa.events |= PITCH_DIAG_SOFT_LIMIT;
    } else if (pitch_current < 0.0f
               && pitch_joint_angle < SENTRY_GIMBAL_PITCH_JOINT_MIN + SENTRY_GIMBAL_PITCH_SOFT_ZONE) {
        pitch_current *= lib_remap_clamp(pitch_joint_angle,
            SENTRY_GIMBAL_PITCH_JOINT_MIN,
            SENTRY_GIMBAL_PITCH_JOINT_MIN + SENTRY_GIMBAL_PITCH_SOFT_ZONE, 0.0f, 1.0f);
        s_pid_pitch.integral = 0.0f;
        s_pitch_vofa.events |= PITCH_DIAG_SOFT_LIMIT;
    }

    s_pid_pitch.out = pitch_current;
    s_motor_state.current[MOTOR_PITCH] = (int16_t)pitch_current;
}

static float friction_tune_clamp(float value, float min, float max, float fallback)
{
    return isfinite(value) ? lib_clamp(value, min, max) : fallback;
}

static void friction_apply_tune(void)
{
    const float ff_gain = friction_tune_clamp(
        g_sentry_friction_tune.ff_gain, 0.0f, 1000.0f, 0.0f);
    const float ff_limit = friction_tune_clamp(
        g_sentry_friction_tune.ff_limit,
        0.0f, DRV_MOTOR_M3508_CURRENT_MAX, 0.0f);

    s_pid_fric_l.kff_g = ff_gain;
    s_pid_fric_r.kff_g = ff_gain;
    s_pid_fric_l.max_ff_g = ff_limit;
    s_pid_fric_r.max_ff_g = ff_limit;
}

static float friction_impact_compensate(uint8_t index, float target_speed,
                                        float measured_speed)
{
    const float target_abs = fabsf(target_speed);
    const float measured_abs = fabsf(measured_speed);
    app_sentry_gimbal_friction_impact_t *state = &s_friction_impact[index];
    const float drop = state->previous_speed - measured_abs;
    const float drop_threshold = friction_tune_clamp(
        g_sentry_friction_tune.impact_drop_threshold,
        0.0f, target_abs, target_abs);
    const float impact_gain = friction_tune_clamp(
        g_sentry_friction_tune.impact_gain, 0.0f, 1000.0f, 0.0f);
    const float impact_limit = friction_tune_clamp(
        g_sentry_friction_tune.impact_limit,
        0.0f, DRV_MOTOR_M3508_CURRENT_MAX, 0.0f);
    const float decay = friction_tune_clamp(
        g_sentry_friction_tune.impact_decay, 0.0f, 1.0f, 0.0f);

    state->previous_speed = measured_abs;
    if (measured_abs >= target_abs) {
        /* 转速已达/超过目标时立即清除残余冲击补偿，避免将轮速顶过红线。 */
        state->boost = 0.0f;
        return 0.0f;
    }
    state->boost *= decay;

    if (measured_abs > target_abs * 0.75f
        && measured_abs < target_abs
        && drop > drop_threshold) {
        const float detected_boost = lib_clamp(
            drop * impact_gain, 0.0f, impact_limit);
        state->boost = fmaxf(state->boost, detected_boost);
    }

    if (state->boost < 1.0f) {
        state->boost = 0.0f;
    }
    return copysignf(state->boost, target_speed);
}

static uint8_t friction_update_ready(float w_l, float w_r)
{
    const float w_ref = SENTRY_FRICTION_TAR_SPEED;
    const float min_ratio = s_fric_ready
        ? SENTRY_FRICTION_READY_HOLD_MIN : SENTRY_FRICTION_READY_ENTER_MIN;
    const float max_ratio = s_fric_ready
        ? SENTRY_FRICTION_READY_HOLD_MAX : SENTRY_FRICTION_READY_ENTER_MAX;
    const float max_diff = s_fric_ready
        ? SENTRY_FRICTION_READY_HOLD_DIFF : SENTRY_FRICTION_READY_ENTER_DIFF;
    const uint8_t l_ok = isfinite(w_l)
        && w_l >= min_ratio * w_ref && w_l <= max_ratio * w_ref;
    const uint8_t r_ok = isfinite(w_r)
        && w_r >= min_ratio * w_ref && w_r <= max_ratio * w_ref;
    const uint8_t diff_ok = isfinite(w_l) && isfinite(w_r)
        && fabsf(w_l - w_r) <= max_diff;

    s_fric_ready = (l_ok && r_ok && diff_ok) ? 1U : 0U;
    return s_fric_ready;
}

static void launch_control(void)
{
    friction_apply_tune();

    switch (s_command_state.data.fire) {
    case APP_SENTRY_FIRE_OFF:
    {
        memset(s_friction_impact, 0, sizeof(s_friction_impact));
        s_fric_ready = 0U;
        disc_jam_clear_active();
        s_motor_state.current[MOTOR_DISC] = 0;
        lib_pid_reset(&s_pid_disc);
        if (s_fric_stop_delay_ticks > 0U) {
            /* 停火后先停拨盘，维持摩擦轮运转 200 ms 排空余弹，消灭低速尾弹。 */
            s_fric_stop_delay_ticks--;
            s_motor_state.current[MOTOR_FRIC_L] = (int16_t)lib_pid_ff_calc(
                &s_pid_fric_l, SENTRY_FRICTION_TAR_SPEED,
                lib_rpm_to_rad_s((float)s_motor_state.feedback[MOTOR_FRIC_L].speed),
                SENTRY_FRICTION_TAR_SPEED, 0.0f, 0.005f);
            s_motor_state.current[MOTOR_FRIC_R] = (int16_t)lib_pid_ff_calc(
                &s_pid_fric_r, -SENTRY_FRICTION_TAR_SPEED,
                lib_rpm_to_rad_s((float)s_motor_state.feedback[MOTOR_FRIC_R].speed),
                -SENTRY_FRICTION_TAR_SPEED, 0.0f, 0.005f);
        } else {
            /* 延时结束后限流主动刹车：快速停轮，同时限制双 M3508 再生反灌峰值防抖动。 */
            s_pid_fric_l.integral = 0.0f;
            s_pid_fric_r.integral = 0.0f;
            const float fric_l_brake = lib_pid_calc(
                &s_pid_fric_l, 0.0f,
                lib_rpm_to_rad_s((float)s_motor_state.feedback[MOTOR_FRIC_L].speed), 0.005f);
            const float fric_r_brake = lib_pid_calc(
                &s_pid_fric_r, 0.0f,
                lib_rpm_to_rad_s((float)s_motor_state.feedback[MOTOR_FRIC_R].speed), 0.005f);
            s_motor_state.current[MOTOR_FRIC_L] = (int16_t)lib_clamp(
                fric_l_brake, -SENTRY_FRICTION_BRAKE_CURRENT_MAX, SENTRY_FRICTION_BRAKE_CURRENT_MAX);
            s_motor_state.current[MOTOR_FRIC_R] = (int16_t)lib_clamp(
                fric_r_brake, -SENTRY_FRICTION_BRAKE_CURRENT_MAX, SENTRY_FRICTION_BRAKE_CURRENT_MAX);
        }
        break;
    }
    default:
        launcher_reset();

        break;

    case APP_SENTRY_FIRE_ON:
    {
        const float fric_l_speed = lib_rpm_to_rad_s(
            (float)s_motor_state.feedback[MOTOR_FRIC_L].speed);
        const float fric_r_speed = lib_rpm_to_rad_s(
            (float)s_motor_state.feedback[MOTOR_FRIC_R].speed);
        float fric_l_current = lib_pid_ff_calc(
            &s_pid_fric_l, SENTRY_FRICTION_TAR_SPEED,
            fric_l_speed, SENTRY_FRICTION_TAR_SPEED, 0.0f, 0.005f);
        float fric_r_current = lib_pid_ff_calc(
            &s_pid_fric_r, -SENTRY_FRICTION_TAR_SPEED,
            fric_r_speed, -SENTRY_FRICTION_TAR_SPEED, 0.0f, 0.005f);

        s_fric_stop_delay_ticks = SENTRY_FRICTION_STOP_DELAY_TICKS;
        fric_l_current += friction_impact_compensate(
            0U, SENTRY_FRICTION_TAR_SPEED, fric_l_speed);
        fric_r_current += friction_impact_compensate(
            1U, -SENTRY_FRICTION_TAR_SPEED, fric_r_speed);
        const float fire_load_ff = friction_tune_clamp(
            g_sentry_friction_tune.fire_load_ff,
            0.0f, DRV_MOTOR_M3508_CURRENT_MAX, 0.0f);
        if (fire_load_ff > 0.0f) {
            if (fabsf(fric_l_speed) < SENTRY_FRICTION_TAR_SPEED) {
                fric_l_current += fire_load_ff;
            }
            if (fabsf(fric_r_speed) < SENTRY_FRICTION_TAR_SPEED) {
                fric_r_current -= fire_load_ff;
            }
        }
        s_motor_state.current[MOTOR_FRIC_L] = (int16_t)lib_clamp(
            fric_l_current,
            -SENTRY_FRICTION_CURRENT_MAX,
            SENTRY_FRICTION_CURRENT_MAX);
        s_motor_state.current[MOTOR_FRIC_R] = (int16_t)lib_clamp(
            fric_r_current,
            -SENTRY_FRICTION_CURRENT_MAX,
            SENTRY_FRICTION_CURRENT_MAX);
        if (friction_update_ready(fric_l_speed, -fric_r_speed)) {
            const float disc_speed = lib_rpm_to_rad_s(
                (float)s_motor_state.feedback[MOTOR_DISC].speed);
            if (s_disc_jam.reverse_ticks > 0U) {
                s_launch.disc_target = -SENTRY_DISC_JAM_REV_SPEED;
                s_motor_state.current[MOTOR_DISC] = (int16_t)lib_pid_ff_calc(
                    &s_pid_disc, -SENTRY_DISC_JAM_REV_SPEED, disc_speed,
                    -SENTRY_DISC_JAM_REV_FF, 0.0f, 0.005f);
                s_disc_jam.reverse_ticks--;
                if (s_disc_jam.reverse_ticks == 0U) {
                    lib_pid_reset(&s_pid_disc);
                    s_disc_jam.cooldown_ticks = SENTRY_DISC_JAM_COOLDOWN_TICKS;
                }
            } else {
                s_launch.disc_target = SENTRY_DISC_TAR_SPEED;
                const float disc_cmd = lib_clamp(
                    lib_pid_ff_calc(&s_pid_disc, SENTRY_DISC_TAR_SPEED, disc_speed,
                                    SENTRY_DISC_FF_CURRENT, 0.0f, 0.005f),
                    0.0f, DRV_MOTOR_M2006_CURRENT_MAX);
                s_motor_state.current[MOTOR_DISC] = (int16_t)disc_cmd;
                if (s_disc_jam.cooldown_ticks > 0U) {
                    s_disc_jam.cooldown_ticks--;
                    s_disc_jam.stall_ticks = 0U;
                } else if (disc_speed < SENTRY_DISC_JAM_SPEED_THRESHOLD
                           && disc_cmd > SENTRY_DISC_JAM_CURRENT_THRESHOLD) {
                    s_disc_jam.stall_ticks++;
                    if (s_disc_jam.stall_ticks >= SENTRY_DISC_JAM_STALL_TICKS) {
                        s_disc_jam.stall_ticks = 0U;
                        s_disc_jam.reverse_ticks = SENTRY_DISC_JAM_REV_TICKS;
                        s_disc_jam.jam_count++;
                        lib_pid_reset(&s_pid_disc);
                    }
                } else {
                    s_disc_jam.stall_ticks = 0U;
                }
            }
        } else {
            disc_jam_clear_active();
            s_motor_state.current[MOTOR_DISC] = 0;
            lib_pid_reset(&s_pid_disc);
        }
        break;
    }

    case APP_SENTRY_FIRE_FIR:
        memset(s_friction_impact, 0, sizeof(s_friction_impact));
        s_fric_ready = 0U;
        disc_jam_clear_active();
        if (s_fric_stop_delay_ticks > 0U) {
            s_fric_stop_delay_ticks--;
        }
        s_motor_state.current[MOTOR_FRIC_L] = (int16_t)lib_pid_ff_calc(
            &s_pid_fric_l, SENTRY_FRICTION_TAR_SPEED,
            lib_rpm_to_rad_s((float)s_motor_state.feedback[MOTOR_FRIC_L].speed),
            SENTRY_FRICTION_TAR_SPEED, 0.0f, 0.005f);
        s_motor_state.current[MOTOR_FRIC_R] = (int16_t)lib_pid_ff_calc(
            &s_pid_fric_r, -SENTRY_FRICTION_TAR_SPEED,
            lib_rpm_to_rad_s((float)s_motor_state.feedback[MOTOR_FRIC_R].speed),
            -SENTRY_FRICTION_TAR_SPEED, 0.0f, 0.005f);
        s_motor_state.current[MOTOR_DISC] = 0;
        lib_pid_reset(&s_pid_disc);
        break;

    case APP_SENTRY_FIRE_REVERSE:
    {
        s_fric_ready = 0U;
        s_fric_stop_delay_ticks = 0U;
        disc_jam_clear_active();
        const float fric_l_speed = lib_rpm_to_rad_s(
            (float)s_motor_state.feedback[MOTOR_FRIC_L].speed);
        const float fric_r_speed = lib_rpm_to_rad_s(
            (float)s_motor_state.feedback[MOTOR_FRIC_R].speed);
        float fric_l_current = lib_pid_ff_calc(
            &s_pid_fric_l, SENTRY_FRICTION_TAR_SPEED,
            fric_l_speed, SENTRY_FRICTION_TAR_SPEED, 0.0f, 0.005f);
        float fric_r_current = lib_pid_ff_calc(
            &s_pid_fric_r, -SENTRY_FRICTION_TAR_SPEED,
            fric_r_speed, -SENTRY_FRICTION_TAR_SPEED, 0.0f, 0.005f);

        fric_l_current += friction_impact_compensate(
            0U, SENTRY_FRICTION_TAR_SPEED, fric_l_speed);
        fric_r_current += friction_impact_compensate(
            1U, -SENTRY_FRICTION_TAR_SPEED, fric_r_speed);
        s_motor_state.current[MOTOR_FRIC_L] = (int16_t)lib_clamp(
            fric_l_current,
            -SENTRY_FRICTION_CURRENT_MAX,
            SENTRY_FRICTION_CURRENT_MAX);
        s_motor_state.current[MOTOR_FRIC_R] = (int16_t)lib_clamp(
            fric_r_current,
            -SENTRY_FRICTION_CURRENT_MAX,
            SENTRY_FRICTION_CURRENT_MAX);
        s_launch.disc_target = -SENTRY_DISC_TAR_SPEED;
        s_motor_state.current[MOTOR_DISC] = (int16_t)lib_pid_ff_calc(
            &s_pid_disc, -SENTRY_DISC_TAR_SPEED,
            lib_rpm_to_rad_s((float)s_motor_state.feedback[MOTOR_DISC].speed),
            -SENTRY_DISC_FF_CURRENT, 0.0f, 0.005f);
        break;
    }

    }
}

static void gimbal_can2_tx(void)
{
    uint8_t frame[8];

    /* 0x1FE: [YL_H,YL_L, YS_H,YS_L, P_H,P_L, 0,0] */
    memset(frame, 0, sizeof(frame));
    frame[0] = LIB_HI_BYTE(s_motor_state.current[MOTOR_YAW_L]);
    frame[1] = LIB_LO_BYTE(s_motor_state.current[MOTOR_YAW_L]);
    frame[2] = LIB_HI_BYTE(s_motor_state.current[MOTOR_YAW_S]);
    frame[3] = LIB_LO_BYTE(s_motor_state.current[MOTOR_YAW_S]);
    frame[4] = LIB_HI_BYTE(s_motor_state.current[MOTOR_PITCH]);
    frame[5] = LIB_LO_BYTE(s_motor_state.current[MOTOR_PITCH]);
    uint8_t rejected = bsp_can_tx(&hcan2, SENTRY_CAN_GIMBAL_TX_YAW, frame);
#if SENTRY_YAW_MPC_ENABLED
    if (rejected) app_sentry_yaw_mpc_reset();
#endif
#if SENTRY_YAW_ESO_MODE != SENTRY_YAW_ESO_OFF
    app_sentry_yaw_eso_commit(&s_yaw_eso,
        SENTRY_GIMBAL_L_YAW_DIR*s_motor_state.current[MOTOR_YAW_L],
        SENTRY_GIMBAL_S_YAW_DIR*s_motor_state.current[MOTOR_YAW_S], !rejected);
#endif
#if SENTRY_YAW_ID_ENABLE
    if (rejected) app_sentry_yaw_id_abort(&app_sentry_yaw_experiment_state, YAW_ID_CAN_REJECT);
    app_sentry_yaw_experiment_send(&s_yaw_experiment_context,rejected);
#else
    (void)rejected;
#endif
}

static void launcher_can2_tx(void)
{
    uint8_t frame[8];

    /* 0x200: [FL_H,FL_L, DL_H,DL_L, FR_H,FR_L, 0,0] */
    memset(frame, 0, sizeof(frame));
    frame[0] = LIB_HI_BYTE(s_motor_state.current[MOTOR_FRIC_L]);
    frame[1] = LIB_LO_BYTE(s_motor_state.current[MOTOR_FRIC_L]);
    frame[2] = LIB_HI_BYTE(s_motor_state.current[MOTOR_DISC]);
    frame[3] = LIB_LO_BYTE(s_motor_state.current[MOTOR_DISC]);
    frame[4] = LIB_HI_BYTE(s_motor_state.current[MOTOR_FRIC_R]);
    frame[5] = LIB_LO_BYTE(s_motor_state.current[MOTOR_FRIC_R]);
    if (bsp_can_tx(&hcan2, SENTRY_CAN_GIMBAL_TX_LAUNCH, frame)) {
        ++s_launch.tx_reject;
        if (s_launch.tx_consecutive != UINT32_MAX) ++s_launch.tx_consecutive;
        /* 拒发后丢弃旧命令，后续调度只尝试零帧，直至接受并确认停止。 */
        launcher_fault(LAUNCH_TX_REJECT);
    } else {
        ++s_launch.tx_accept;
        s_launch.last_accept_ms = bsp_tim_get_tick_ms();
        s_launch.tx_consecutive = 0U;
        s_launch.stop_pending = 0U;
        s_launch.zero_pending = 0U;
    }
}

static void gimbal_can1_tx(void)
{
    const float yaw = s_pose.euler.yaw;
    const float pitch = s_pose.euler.pitch;
    const float roll = s_pose.euler.roll;
    drv_imu_quat_t *control_quat = &s_pose.quat;

    if (!s_sampling.instance || !isfinite(yaw) || !isfinite(pitch) || !isfinite(roll)) {
        return;
    }

    /* 用控制反馈的同一组角度重建云台到世界的四元数。
     * ZYX：q = qz(yaw) * qy(pitch) * qx(roll)，标量在前。
     * 不直接发送传感器四元数：它不含 pitch 关节编码器补偿。 */
    const float cy = cosf(yaw * 0.5f), sy = sinf(yaw * 0.5f);
    const float cp = cosf(pitch * 0.5f), sp = sinf(pitch * 0.5f);
    const float cr = cosf(roll * 0.5f), sr = sinf(roll * 0.5f);
    control_quat->q0 = cy * cp * cr + sy * sp * sr;
    control_quat->q1 = cy * cp * sr - sy * sp * cr;
    control_quat->q2 = cy * sp * cr + sy * cp * sr;
    control_quat->q3 = sy * cp * cr - cy * sp * sr;

    /* 0x122：发送 yaw/pitch 角速度，单位 rad/s。 */
    app_gimbal_comm_gyro_tx(
        s_pose.yaw_rate,
        s_motor_state.pitch_cur_speed);

    /* 0x124：发送 yaw/pitch 当前角度，单位 rad。 */
    app_gimbal_comm_angle_tx(
        yaw,
        pitch);

    app_gimbal_comm_quat_tx(
        (int16_t)(control_quat->q0 * 30000.0f), (int16_t)(control_quat->q1 * 30000.0f),
        (int16_t)(control_quat->q2 * 30000.0f), (int16_t)(control_quat->q3 * 30000.0f));

    /* 0x139 与 0x124、PID 使用完全相同的 yaw/pitch，仅单位改为度。 */
    app_gimbal_comm_fused_yaw_pitch_tx(
        lib_rad_to_deg(yaw),
        lib_rad_to_deg(pitch));
}

static void gimbal_vofa_send(void)
{
#if !SENTRY_YAW_ID_ENABLE && !SENTRY_UART1_TX_TEST_ENABLE
#if SENTRY_YAW_CONTROL_REVIEW_LOG_ENABLE
    static uint8_t review_divider;
    if (++review_divider<4U) return;
    review_divider=0U;
    float small_angle=SENTRY_GIMBAL_S_YAW_DIR*lib_enc13_relative_rad(
        s_motor_state.feedback[MOTOR_YAW_S].angle,SENTRY_GIMBAL_S_YAW_ZERO);
    unsigned status=0x6000U|s_yaw_lq.active_algorithm
        |((unsigned)s_yaw_lq.configured<<8)|((unsigned)s_yaw_lq.fault<<9)
        |((unsigned)s_yaw_lq.saturated<<10);
    float review_small_rate=SENTRY_GIMBAL_S_YAW_DIR*lib_rpm_to_rad_s(
        (float)s_motor_state.feedback[MOTOR_YAW_S].speed);
#if SENTRY_YAW_ALGORITHM != SENTRY_YAW_ALGO_PID
    review_small_rate=s_yaw_small_rate_lpf.out;
#endif
    float review[16]={bsp_tim_get_tick_ms()*.001f,s_command_state.yaw_tar_angle,
        s_pose.euler.yaw,small_angle,s_pose.yaw_rate,review_small_rate,
        SENTRY_GIMBAL_L_YAW_DIR*s_motor_state.current[MOTOR_YAW_L],
        SENTRY_GIMBAL_S_YAW_DIR*s_motor_state.current[MOTOR_YAW_S],(float)status};
#if SENTRY_YAW_ESO_MODE != SENTRY_YAW_ESO_OFF
    review[9]=s_yaw_eso.estimate[4];review[10]=s_yaw_eso.estimate[5];
    review[11]=s_yaw_eso.compensation[0];review[12]=s_yaw_eso.compensation[1];
    review[13]=s_yaw_eso.innovation[0];review[14]=s_yaw_eso.innovation[1];
    review[15]=(float)(s_yaw_eso.configured|(s_yaw_eso.active<<1)|(s_yaw_eso.fault<<2));
#endif
    (void)drv_vofa_port_send_n(review,16U);
    return;
#elif SENTRY_YAW_ESO_MODE == SENTRY_YAW_ESO_COMPENSATE
    static uint8_t eso_log_divider;
    if (++eso_log_divider<4U) return; /* 50Hz, same load as normal yaw telemetry. */
    eso_log_divider=0U;
    float data[DRV_VOFA_CHANNEL_COUNT] = {
        s_yaw_eso.estimate[4], s_yaw_eso.estimate[5],
        s_yaw_eso.compensation[0], s_yaw_eso.compensation[1],
        s_yaw_eso.innovation[0], s_yaw_eso.innovation[1],
        (float)s_yaw_eso.active, (float)s_yaw_eso.fault, (float)s_yaw_eso.configured};
#elif SENTRY_YAW_ALGORITHM != SENTRY_YAW_ALGO_PID
    /* 50Hz, nine JustFloat channels; keep MCU time and an explicit schema tag.
     * Only read telemetry, never accept serial gain writes in this mode. */
    static uint8_t yaw_log_divider;
    if (++yaw_log_divider<4) return;
    yaw_log_divider=0;
    float small_angle=SENTRY_GIMBAL_S_YAW_DIR*lib_enc13_relative_rad(
        s_motor_state.feedback[MOTOR_YAW_S].angle,SENTRY_GIMBAL_S_YAW_ZERO);
    float small_rate=s_yaw_small_rate_lpf.out;
    unsigned status=0x5000U | s_yaw_lq.active_algorithm
        | ((unsigned)s_yaw_lq.configured<<8) | ((unsigned)s_yaw_lq.fault<<9)
        | ((unsigned)s_yaw_lq.saturated<<10);
    float data[DRV_VOFA_CHANNEL_COUNT]={bsp_tim_get_tick_ms()*.001f,
        s_command_state.yaw_tar_angle,s_pose.euler.yaw,small_angle,s_pose.yaw_rate,small_rate,
        SENTRY_GIMBAL_L_YAW_DIR*s_motor_state.current[MOTOR_YAW_L],
        SENTRY_GIMBAL_S_YAW_DIR*s_motor_state.current[MOTOR_YAW_S],(float)status};
#else
    /* 115200 8N1，200 Hz 保持 9 通道。序号和相对毫秒按 24 位回绕。 */
    float data[DRV_VOFA_CHANNEL_COUNT] = {0};
    ++s_launch.vofa_seq;
#if SENTRY_GIMBAL_VOFA_MODE >= 5 && SENTRY_GIMBAL_VOFA_MODE <= 7
    const uint32_t now = bsp_tim_get_tick_ms();
    data[0] = (float)(s_launch.vofa_seq & 0xFFFFFFU);
    data[1] = (float)(now & 0xFFFFFFU);
#if SENTRY_GIMBAL_VOFA_MODE == 7
    drv_imu_real_t acc = {0}, gyro = {0};
    if (s_sampling.instance) {
        drv_imu_get_body_acc(s_sampling.instance, &acc);
        drv_imu_get_body_gyro(s_sampling.instance, &gyro);
        data[2] = s_sampling.instance->euler.roll;
        data[7] = s_sampling.instance->vqf_config.tau_acc;
    }
    data[3] = lib_rad_to_deg(pitch_encoder_angle());
    data[4] = lib_rad_to_deg(s_pose.euler.pitch);
    data[5] = gyro.z;
    data[6] = sqrtf(acc.x * acc.x + acc.y * acc.y + acc.z * acc.z);
    data[8] = (float)(s_pitch_vofa.events | (s_pitch_ff_mute_ms ? 128U : 0U));
#else
    uint32_t status = s_launch.events | ((uint32_t)s_launch.fault << LAUNCH_FAULT_SHIFT)
        | ((uint32_t)s_chassis_state.input_source << LAUNCH_SOURCE_SHIFT)
        | ((uint32_t)(s_launch.request & 7U) << LAUNCH_REQUEST_SHIFT);
    if (s_command_state.can.fire_override) status |= LAUNCH_OVERRIDE;
    if (s_command_state.scan.is_active) status |= LAUNCH_SCAN;
    if (s_fric_ready) status |= LAUNCH_READY;
    if (s_launch.disc_target != 0.0f) status |= LAUNCH_ALLOWED;
    if (s_chassis_state.emergency_stop) status |= LAUNCH_ESTOP;
    if (s_launch.fault) status |= LAUNCH_LOCKED;
    data[2] = (float)status;
#if SENTRY_GIMBAL_VOFA_MODE == 5
    const uint32_t pose_age = now - s_command_state.can.pose_tick_ms;
    const uint32_t shoot_age = now - s_command_state.can.shoot_tick_ms;
    data[3] = s_command_state.can.pose_is_valid ? (float)(pose_age > 65535U ? 65535U : pose_age) : -1.0f;
    data[4] = s_command_state.can.fire_override ? (float)(shoot_age > 65535U ? 65535U : shoot_age) : -1.0f;
    uint32_t ages = 0U;
    for (unsigned i = 0U; i < 3U; ++i) {
        const uint32_t age = s_launch.age_ms[i];
        ages |= (age > 255U ? 255U : age) << (8U * i);
    }
    data[5] = (float)ages;
    data[6] = (float)s_motor_state.current[MOTOR_DISC];
    data[7] = lib_rpm_to_rad_s((float)s_motor_state.feedback[MOTOR_DISC].speed);
    data[8] = (float)(s_launch.tx_reject & 0xFFFFFFU);
#else
    data[3] = lib_rpm_to_rad_s((float)s_motor_state.feedback[MOTOR_FRIC_L].speed);
    data[4] = -lib_rpm_to_rad_s((float)s_motor_state.feedback[MOTOR_FRIC_R].speed);
    data[5] = s_launch.disc_target;
    data[6] = lib_rpm_to_rad_s((float)s_motor_state.feedback[MOTOR_DISC].speed);
    data[7] = (float)s_motor_state.current[MOTOR_DISC];
    data[8] = (float)s_motor_state.feedback[MOTOR_DISC].current;
#endif
#endif
#elif SENTRY_GIMBAL_VOFA_MODE == 1
    drv_imu_real_t acc = {0};
    drv_imu_real_t gyro = {0};
    float vqf_tau_acc = 0.0f;
    if (s_sampling.instance) {
        drv_imu_get_body_acc(s_sampling.instance, &acc);
        drv_imu_get_body_gyro(s_sampling.instance, &gyro);
        vqf_tau_acc = s_sampling.instance->vqf_config.tau_acc;
    }
    data[0] = lib_rad_to_deg(s_command_state.pitch_tar_angle);                      // I0: Pitch 目标角 (°)
    data[1] = lib_rad_to_deg(s_pose.euler.pitch);                                   // I1: Pitch 实际角 (°)
    data[2] = lib_rad_to_deg(s_command_state.pitch_tar_angle - s_pose.euler.pitch); // I2: Pitch 误差 (°)
    data[3] = s_pitch_vofa.integral;                                                // I3: Pitch 积分电流
    data[4] = vqf_tau_acc;                                                          // I4: VQF 当前 tau_acc (3 或 30 s)
    data[5] = gyro.z;                                                               // I5: IMU Yaw 角速度 (rad/s)
    data[6] = (float)s_motor_state.current[MOTOR_PITCH];                            // I6: Pitch 命令电流
    data[7] = sqrtf(acc.x * acc.x + acc.y * acc.y + acc.z * acc.z);                 // I7: IMU 加速度模长 (g)
    data[8] = s_motor_state.pitch_cur_speed;                                        // I8: Pitch 滤波关节角速度 (rad/s)
#elif SENTRY_GIMBAL_VOFA_MODE == 2
    const float small_yaw_rad = SENTRY_GIMBAL_S_YAW_DIR * lib_enc13_relative_rad(
        s_motor_state.feedback[MOTOR_YAW_S].angle, SENTRY_GIMBAL_S_YAW_ZERO);
    drv_imu_real_t body_acc = {0};
    if (s_sampling.instance) {
        drv_imu_get_body_acc(s_sampling.instance, &body_acc);
    }
    data[0] = lib_rad_to_deg(s_command_state.yaw_tar_angle);            // I0: 目标对地 Yaw (°)
    data[1] = lib_rad_to_deg(s_pose.euler.yaw);                         // I1: 实际对地 Yaw (IMU, °)
    data[2] = lib_rad_to_deg(lib_get_shortest_path(
        s_command_state.yaw_tar_angle, s_pose.euler.yaw));              // I2: 小 Yaw 对地误差 (°)
    data[3] = lib_rad_to_deg(small_yaw_rad);                            // I3: 小 Yaw 相对大 Yaw 关节角 (°)
    data[4] = s_pid_yaw_large.ki * s_pid_yaw_large.integral;            // I4: 大 Yaw 积分电流
    data[5] = s_pid_yaw_small.ki * s_pid_yaw_small.integral;            // I5: 小 Yaw 积分电流
    data[6] = (float)s_motor_state.current[MOTOR_YAW_L];                // I6: 大 Yaw 命令电流
    data[7] = (float)s_motor_state.current[MOTOR_YAW_S];                // I7: 小 Yaw 命令电流
    data[8] = body_acc.x;                                               // I8: 横向加速度 body_acc.x (g)
#elif SENTRY_GIMBAL_VOFA_MODE == 3
    data[0] = (s_command_state.data.fire == APP_SENTRY_FIRE_OFF
               && s_fric_stop_delay_ticks == 0U) ? 0.0f : SENTRY_FRICTION_TAR_SPEED;
    data[1] = lib_rpm_to_rad_s((float)s_motor_state.feedback[MOTOR_FRIC_L].speed);
    data[2] = -lib_rpm_to_rad_s((float)s_motor_state.feedback[MOTOR_FRIC_R].speed);
    data[3] = (float)s_motor_state.current[MOTOR_FRIC_L];
    data[4] = (float)s_motor_state.current[MOTOR_FRIC_R];
    data[5] = s_pid_fric_l.ki * s_pid_fric_l.integral;
    data[6] = s_pid_fric_r.ki * s_pid_fric_r.integral;
    data[7] = lib_rpm_to_rad_s((float)s_motor_state.feedback[MOTOR_DISC].speed);
    data[8] = (float)s_fric_ready;
#elif SENTRY_GIMBAL_VOFA_MODE == 4
    const float small_yaw_rad = SENTRY_GIMBAL_S_YAW_DIR * lib_enc13_relative_rad(
        s_motor_state.feedback[MOTOR_YAW_S].angle, SENTRY_GIMBAL_S_YAW_ZERO);
    data[0] = lib_rad_to_deg(s_command_state.yaw_tar_angle);            // I0: Yaw 目标角 (°)
    data[1] = lib_rad_to_deg(s_pose.euler.yaw);                         // I1: Yaw 实际角 (IMU, °)
    data[2] = lib_rad_to_deg(small_yaw_rad);                            // I2: 小 Yaw 相对大 Yaw 关节角 (°)
    data[3] = lib_rad_to_deg(s_command_state.pitch_tar_angle);          // I3: Pitch 目标角 (°)
    data[4] = lib_rad_to_deg(s_pose.euler.pitch);                       // I4: Pitch 实际角 (°)
    data[5] = (s_command_state.data.fire == APP_SENTRY_FIRE_OFF
               && s_fric_stop_delay_ticks == 0U) ? 0.0f : SENTRY_FRICTION_TAR_SPEED; // I5: 摩擦轮目标转速 (rad/s)
    data[6] = lib_rpm_to_rad_s((float)s_motor_state.feedback[MOTOR_FRIC_L].speed);   // I6: 左摩擦轮转速 (rad/s)
    data[7] = -lib_rpm_to_rad_s((float)s_motor_state.feedback[MOTOR_FRIC_R].speed);  // I7: 右摩擦轮转速 (rad/s)
    data[8] = lib_rpm_to_rad_s((float)s_motor_state.feedback[MOTOR_DISC].speed);     // I8: 拨弹盘转速 (rad/s)
#elif SENTRY_GIMBAL_VOFA_MODE == 0
    const float pitch = s_pose.euler.pitch;
    data[0] = lib_rad_to_deg(s_command_state.pitch_tar_angle); // 关节限幅前的目标
    data[1] = lib_rad_to_deg(pitch);                           // 对地反馈
    data[2] = lib_rad_to_deg(s_pid_pitch.err);                 // PID 实际使用的目标减反馈
    data[3] = s_pitch_vofa.integral;                           // 积分电流分量
    data[4] = (float)s_motor_state.feedback[MOTOR_PITCH].angle; // 编码器原始计数
    /* 低 8 位为最大反馈年龄(ms)，高位为事件掩码。整数可由 float 精确表示。 */
    data[5] = (float)(s_pitch_vofa.events * 256U + s_pitch_vofa.max_age_ms);
    data[6] = (float)s_motor_state.current[MOTOR_PITCH];        // 最终电流指令
    data[7] = (float)s_motor_state.feedback[MOTOR_PITCH].current;
    data[8] = lib_rad_to_deg(s_motor_state.pitch_cur_speed);   // 滤波后的关节速度
#else
#error "Unsupported SENTRY_GIMBAL_VOFA_MODE"
#endif
    const drv_vofa_status_t result = drv_vofa_port_send(data);
    if (result == DRV_VOFA_OK) {
        s_launch.events = 0U;
        s_pitch_vofa.events = 0U;
        s_pitch_vofa.max_age_ms = 0U;
    } else {
        if (result == DRV_VOFA_ERR_BUSY) ++s_launch.vofa_busy;
        else ++s_launch.vofa_error;
        s_launch.events |= LAUNCH_VOFA_LOST;
        s_pitch_vofa.events |= PITCH_DIAG_TX_FAILED;
    }
    return;
#endif
#if !SENTRY_YAW_CONTROL_REVIEW_LOG_ENABLE
    (void)drv_vofa_port_send(data);
#endif
#endif
}

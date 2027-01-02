/**
 * @file    app_Armored_ctrl.c
 * @brief   重装底盘状态机、目标生成及关节与麦轮协调控制。
 */
#include "app_Armored_ctrl.h"
#include "../app_Armored_cmd.h"
#include "drv_imu.h"
#include "Drv/Drv_dbus/drv_dbus.h"
#include "Drv/Drv_game_controller/drv_game_controller.h"
#include "Drv/Drv_power_measure/drv_power_measure.h"
#include "App/Armored/chassis/app_Armored_joint.h"
#include "App/Armored/chassis/app_Armored_mecanum.h"
#include "App/common/communication/app_gimbal_comm.h"
#include "Config/armored/armored_cfg.h"
#include "App/Armored/chassis/app_Armored_super_cap.h"
#include "../app_Armored_keymap.h"
#include "Bsp/bsp_tim.h"
#include "Lib/Lib_math/lib_math.h"
#include "drv_vofa.h"

#include <math.h>

#define STANDING_TIME_MAX 15000 //站立最长等待时间

/** 麦轮底盘控制坐标系。 */
typedef enum {
    DRIVE_MODE_BODY = 0, // 车体坐标系
    DRIVE_MODE_WORLD,    // 世界坐标系
} drive_mode_t;

/** 关节控制模式。 */
typedef enum {
    JOINT_MODE_VMC = 0,   // VMC 高度及姿态控制
    JOINT_MODE_MIT,      // MIT 多阶段动作
    JOINT_MODE_MIT_HOLD, // MIT 定角支撑
    JOINT_MODE_VMC_HOLD, // VMC 持续站立
} joint_normal_mode_t;

/** VMC 关节控制子状态。 */
typedef enum {
    JOINT_VMC_REST = 0,  // 休息：零扭矩
    JOINT_VMC_RISING,    // 起立：平滑升至站立高度
    JOINT_VMC_STANDING,  // 站立：VMC 支撑和姿态控制
    JOINT_VMC_LOWERING,  // 坐下：平滑降至休息高度
} normal_vmc_state_t;

/** 整车行为。 */
typedef enum {
    ARMORED_NORMAL = 0,
    ARMORED_ACTION,
} armored_behavior_t;

/** NORMAL 下的 MIT 定角支撑及连贯动作。 */
typedef enum {
    NORMAL_MIT_WAIT_FEEDBACK = 0, // 等待关节反馈
    NORMAL_MIT_DAMPING,          // 仅阻尼
    NORMAL_MIT_HOLD,             // 定角支撑
    NORMAL_MIT_FRONT_LIFT,       // 抬前腿，后腿同步回到 0 rad
    NORMAL_MIT_FRONT_REAR_FOLD,  // 收前腿和后腿
    NORMAL_MIT_REAR_LIFT,        // 前后腿到最后一步目标
    NORMAL_MIT_DONE,           // 完成后切回 VMC 并恢复正常高度
} normal_mit_state_t;

/** 额外动作类型。 */
typedef enum {
    ACTION_VMC_SHOW = 0,
    ACTION_MIT_SHOW,
} armored_action_t;

typedef struct {
    joint_normal_mode_t joint_mode;
    normal_vmc_state_t vmc_state;
    normal_mit_state_t mit_state;
}normal_mode_t; //正常模式的集合

typedef struct {
    armored_action_t arem_action;
}action_mode_t;

typedef struct {
    normal_mode_t normal_mode;
    action_mode_t action_mode;
}behavior_state_t;

/** NORMAL VMC 的姿态目标及休息高度。 */
typedef struct {
    float target_height_mm;
    float rest_height_mm;
    float target_pitch_deg;
    float target_roll_deg;
} normal_vmc_control_t;

/** NORMAL MIT 单步参数，角度顺序为 FL、RL、FR、RR。 */
typedef struct {
    joint_motor_id_t motor_mask;
    float target_pos[4];      // rad，只有 motor_mask 选中的目标参与更新
    float duration_s;         // 平滑时间，s
    float tolerance_rad;      // 到位容差，rad
    uint8_t configured;      // 目标角度等参数确认后才置 1；未配置步骤不得启动
} normal_mit_step_config_t;

/** NORMAL MIT 三步参数及执行标志；DONE 负责切回 VMC，不对应参数项。 */
typedef struct {
    normal_mit_step_config_t steps[NORMAL_MIT_DONE - NORMAL_MIT_FRONT_LIFT];
    uint8_t step_started;     // 当前步骤的平滑请求是否已成功提交
    uint8_t return_to_hold;   // 从 VMC 持续站立进入的动作，结束后恢复持续站立
} normal_mit_control_t;

/* 按键盘的斜坡速度管理 */
typedef struct {
    float vx;  // 斜坡输出的前向速度，m/s
    float vy;  // 斜坡输出的左向速度，m/s
} armored_speed_ramp_t;

/** 底盘任务调度状态 */
typedef struct {
    uint8_t can1_phase;     // CAN1 4ms 调度相位
    uint8_t aux_ticks;    // 辅助机构 20ms 分频计数

    /* CAN2 调度 */
    uint8_t can2_phase;       // CAN2 4ms 调度相位
    uint8_t joint_send_count; // 关节左右交替发送计数
} armored_scheduler_t;

typedef struct {
    float kp;
    float kd;
    float pos_rad[4];  // FL、RL、FR、RR
} mit_hold_cfg_t;

static volatile mit_hold_cfg_t s_mit_hold_cfg = {
    .kp = 100.0f,
    .kd = 3.0f,
    .pos_rad = {-0.8f, 0.8f, 0.8f, -0.8f},
};

#define ARMORED_MIT_HOLD_MOVE_DURATION_S 1.0f
#define ARMORED_PC_WZ_TIMEOUT_MS 100U
#define ARMORED_PC_MAX_WZ_RAD_S  2.0f

/** 上层控制状态及公共目标。 */
typedef struct {
    armored_control_source_t source;      // 当前控制源

    armored_behavior_t behavior; // 当前执行 NORMAL 或 ACTION

    normal_mode_t normal_mode;   // NORMAL 的模式和子状态
    action_mode_t action_mode;   // ACTION 的动作状态

    drive_mode_t drive_mode;

    float target_vx;             // m/s
    float target_vy;             // m/s
    float target_wz;             // rad/s
    uint8_t pc_rotation_active;
    armored_speed_ramp_t speed_ramp; //斜坡速度管理实例


    normal_vmc_control_t normal_vmc;  //如果是这个模式 记录这个模式的状态
    normal_mit_control_t normal_mit;

    uint32_t idle_time_ms;       // 日常站立的连续空闲时间
    uint32_t state_time_ms;      // 当前正在执行的子状态耗时

    armored_scheduler_t scheduler;  //底盘can1任务调度
} armored_ctrl_t;

static armored_ctrl_t s_ctrl; //总状态机实例
armored_cmd_t s_cmd;   //接收键盘映射的底盘命令意图
static drv_imu_t *s_imu;
static float s_imu_elapsed_s;
static uint8_t s_imu_ready;
static drv_game_controller_buttons_t game_ctrler;
static const drv_dbus_data_t *dbus;


static void armored_ahrs_init(drv_imu_t *imu)
{
    s_imu = imu;
    s_imu_elapsed_s = 0.0f;
    s_imu_ready = 0U;
    if (imu) {
        drv_imu_set_mounting(imu, 0.0f, 0.0f, 0.0f);
        drv_imu_set_euler_mode(imu, DRV_IMU_EULER_ZYX);
    }
}

/** 每 1 ms 检查 DMA 快照，累计经过时间，有新样本才更新姿态。
 * dt:每次调用过去了多久
 */
static void armored_ahrs_update(float dt)
{
    if (!s_imu || !isfinite(dt) || dt <= 0.0f || dt > 0.1f) {
        return;
    }

    s_imu_elapsed_s = fminf(s_imu_elapsed_s + dt, 0.1f);
    const uint8_t has_new_snapshot = drv_imu_port_snapshot_update(s_imu);
    drv_imu_port_async_start();

    if (has_new_snapshot) {
        drv_imu_data_convert(s_imu);
        drv_imu_update(s_imu, s_imu_elapsed_s);
        drv_imu_quat_to_euler(s_imu);
        s_imu_elapsed_s = 0.0f;
        s_imu_ready = isfinite(s_imu->euler.yaw);
    }
}

static void Armored_read_dbus_data(void)
{
    dbus = drv_dbus_port_get_data();
}

static uint8_t Armored_read_game_controller_data(void)
{
    uint8_t is_valid = drv_game_controller_uart_read(&game_ctrler, 100U);
    return is_valid;
}

/** 正式和临时入口共用，长按只触发一次。 */
static uint8_t armored_gamepad_a_pressed(void)
{
    static uint8_t a_armed = 0U;

    if (!Armored_read_game_controller_data()) {
        a_armed = 0U;  // 恢复连接后，先读到松开再允许触发
        return 0U;
    }

    if (!game_ctrler.a) {
        a_armed = 1U;
        return 0U;
    }

    const uint8_t pressed = a_armed;
    a_armed = 0U;
    return pressed;
}

static void normal_mit_steps_init(void)
{
    // 目标角度顺序为 FL、RL、FR、RR，单位 rad。
    s_ctrl.normal_mit = (normal_mit_control_t){
        .steps = {
            [NORMAL_MIT_FRONT_LIFT - NORMAL_MIT_FRONT_LIFT] = {
                .motor_mask = JOINT_MOTOR_ALL,
                .target_pos = {-2.2814f, 1.6623f, 2.2868f, -1.6394f},
                .duration_s = 2.0f,
                .configured = 1U,
            },
            [NORMAL_MIT_FRONT_REAR_FOLD - NORMAL_MIT_FRONT_LIFT] = {
                .motor_mask = JOINT_MOTOR_ALL,
                .target_pos = {-0.9321f, 0.3511f, 0.9424f, -0.3317f},
                .duration_s = 1.0f,
                .configured = 1U,
            },
            [NORMAL_MIT_REAR_LIFT - NORMAL_MIT_FRONT_LIFT] = {
                .motor_mask = JOINT_MOTOR_ALL,
                .target_pos = {-1.3437f, 1.2751f, 1.3487f, -1.2549f},
                .duration_s = 1.0f,
                .configured = 1U,
            },
        },
        .step_started = 0U,
    };
}

static inline void normal_mit_steps_init2(void)
{
    // 第二套标定角度按照片顺序配置，关节顺序为 FL、RL、FR、RR，单位 rad(倒车入库版)。
    s_ctrl.normal_mit = (normal_mit_control_t){
        .steps = {
            [NORMAL_MIT_FRONT_LIFT - NORMAL_MIT_FRONT_LIFT] = {
                .motor_mask = JOINT_MOTOR_ALL,
                .target_pos = {-2.2814f, 1.6623f, 2.2868f, -1.6394f},
                .duration_s = 1.0f,
                .configured = 1U,
            },
            [NORMAL_MIT_FRONT_REAR_FOLD - NORMAL_MIT_FRONT_LIFT] = {
                .motor_mask = JOINT_MOTOR_ALL,
                .target_pos = {-1.2243f, 0.7940f, 1.1912f, -0.7574f},
                .duration_s = 1.0f,
                .configured = 1U,
            },
            [NORMAL_MIT_REAR_LIFT - NORMAL_MIT_FRONT_LIFT] = {
                .motor_mask = JOINT_MOTOR_ALL,
                .target_pos = {-1.4017f, 1.3193f, 1.3769f, -1.2919f},
                .duration_s = 1.0f,
                .configured = 1U,
            },
        },
        .step_started = 0U,
    };
}

void app_armored_ctrl_init(drv_imu_t *imu)
{
    if (!imu) {return;}
    armored_ahrs_init(imu);
    dbus = NULL;
    s_ctrl.pc_rotation_active = 0U;
    drv_dbus_port_init();
    drv_game_controller_uart_init(&huart1);
    joint_motor_init();
    mecnum_init();
    app_armored_super_cap_init();
    s_ctrl.behavior = ARMORED_NORMAL;
    s_ctrl.normal_mode.joint_mode = JOINT_MODE_MIT_HOLD;
    s_ctrl.normal_mode.vmc_state = JOINT_VMC_REST;
    s_ctrl.normal_mode.mit_state = NORMAL_MIT_WAIT_FEEDBACK;
    s_ctrl.target_vx = 0.0f;
    s_ctrl.target_vy = 0.0f;
    s_ctrl.target_wz = 0.0f;
    s_ctrl.normal_vmc.target_height_mm = 94.75f;
    s_ctrl.normal_vmc.target_pitch_deg = 0.0f;
    s_ctrl.normal_vmc.target_roll_deg = 0.0f;

    s_ctrl.normal_vmc.rest_height_mm = joint_motor_get_height();  //有可能读不到

    normal_mit_steps_init();
}

void normal_vmc_state_execute(uint8_t count)
{
    const bool hold = s_ctrl.normal_mode.joint_mode == JOINT_MODE_VMC_HOLD;
    if (hold) {
        // 停机挡保留关节支撑，麦轮停车和手柄动作权限由上层处理。
        if (!joint_motor_is_enabled() || !s_imu || !s_imu_ready ||
            !isfinite(s_imu->euler.pitch) || !isfinite(s_imu->euler.roll) ||
            !isfinite(joint_motor_get_height()) || !isfinite(s_ctrl.normal_vmc.target_height_mm) ||
            !isfinite(s_ctrl.normal_vmc.target_pitch_deg) || !isfinite(s_ctrl.normal_vmc.target_roll_deg)) {
            joint_motor_height_traj_init();
            s_ctrl.normal_mode.vmc_state = JOINT_VMC_REST;
            joint_motor_zero_torque_ctrl(count);
            return;
        }

        if (s_ctrl.normal_mode.vmc_state == JOINT_VMC_LOWERING) {
            joint_motor_height_traj_init();
            s_ctrl.normal_mode.vmc_state = JOINT_VMC_REST;
        }

        // 新高度等当前轨迹结束后再受理，从实测高度平滑过渡。
        if (s_ctrl.normal_mode.vmc_state != JOINT_VMC_REST &&
            !joint_motor_height_is_busy() &&
            s_ctrl.normal_vmc.target_height_mm != joint_motor_get_height_ref() &&
            joint_motor_height_move_request(JOINT_SMOOTH_HEIGHT, 1.0f)) {
            s_ctrl.normal_mode.vmc_state = JOINT_VMC_RISING;
            s_ctrl.state_time_ms = 0U;
        }
    }

    switch (s_ctrl.normal_mode.vmc_state) {
    case JOINT_VMC_REST:
        joint_motor_zero_torque_ctrl(count);
        if (hold || s_ctrl.target_vx || s_ctrl.target_vy || s_ctrl.target_wz) {
            if (joint_motor_height_move_request(JOINT_SMOOTH_HEIGHT, 1.0f)) {
                s_ctrl.normal_mode.vmc_state = JOINT_VMC_RISING;
                s_ctrl.state_time_ms = 0U;
            }
        }
        break;

    case JOINT_VMC_RISING:
        joint_motor_vmc_mode_ctrl(count, s_imu->euler.pitch, s_imu->euler.roll,
                                 s_ctrl.normal_vmc.target_height_mm, s_ctrl.normal_vmc.target_pitch_deg,
                                 s_ctrl.normal_vmc.target_roll_deg, GRAVITY_ARMORED);
        if (fabsf(s_ctrl.normal_vmc.target_height_mm - joint_motor_get_height()) <= 7.0f && !joint_motor_height_is_busy()) {
            s_ctrl.normal_mode.vmc_state = JOINT_VMC_STANDING;
            s_ctrl.state_time_ms = 0U;
        }
        break;

    case JOINT_VMC_STANDING:
        joint_motor_vmc_mode_ctrl(count, s_imu->euler.pitch, s_imu->euler.roll,
                                 s_ctrl.normal_vmc.target_height_mm, s_ctrl.normal_vmc.target_pitch_deg,
                                 s_ctrl.normal_vmc.target_roll_deg, GRAVITY_ARMORED);
        if (hold || s_ctrl.target_vx || s_ctrl.target_vy || s_ctrl.target_wz) {
            s_ctrl.idle_time_ms = 0U;
        }
        if (!hold && s_ctrl.idle_time_ms >= STANDING_TIME_MAX) {
            if (joint_motor_height_move_request(JOINT_SMOOTH_HEIGHT, 1.0f)) {
                s_ctrl.normal_mode.vmc_state = JOINT_VMC_LOWERING;
                s_ctrl.state_time_ms = 0U;
            }
        }
        break;

    case JOINT_VMC_LOWERING:
        joint_motor_vmc_mode_ctrl(count, s_imu->euler.pitch, s_imu->euler.roll,
                                 s_ctrl.normal_vmc.rest_height_mm, s_ctrl.normal_vmc.target_pitch_deg,
                                 s_ctrl.normal_vmc.target_roll_deg, GRAVITY_ARMORED);
        if (fabsf(s_ctrl.normal_vmc.rest_height_mm - joint_motor_get_height()) <= 5 && !joint_motor_height_is_busy()) {
            s_ctrl.normal_mode.vmc_state = JOINT_VMC_REST;
            s_ctrl.state_time_ms = 0U;
            break;
        }
        break;
    }
}

typedef enum {
    MIT_STEP_SELECT_SEQUENTIAL, //顺序切换
    MIT_STEP_SELECT_DIRECT //指定切换
} MIT_set_step_mode_t;

static uint8_t normal_mit_set_step(MIT_set_step_mode_t mode, normal_mit_state_t next)
{
    if (joint_motor_MIT_is_busy()) {return 0U;}

    if (mode == MIT_STEP_SELECT_SEQUENTIAL) {
        const normal_mit_state_t current = s_ctrl.normal_mode.mit_state;
        if (s_ctrl.normal_mode.joint_mode != JOINT_MODE_MIT || !s_ctrl.normal_mit.step_started ||
            current < NORMAL_MIT_FRONT_LIFT || current >= NORMAL_MIT_DONE) {
            return 0U;
        }
        next = (normal_mit_state_t)(current + 1U);
    } else if (mode != MIT_STEP_SELECT_DIRECT) {
        return 0U;
    } else if (s_ctrl.normal_mode.joint_mode == JOINT_MODE_VMC_HOLD) {
        if (next != NORMAL_MIT_FRONT_LIFT || s_ctrl.normal_mode.vmc_state != JOINT_VMC_STANDING ||
            joint_motor_height_is_busy()) {return 0U;}
    } else if (s_ctrl.normal_mode.joint_mode != JOINT_MODE_MIT &&
               s_ctrl.normal_mode.joint_mode != JOINT_MODE_MIT_HOLD) {
        return 0U;
    }

    // 只有三个动作状态对应 steps[]，DONE 仅负责切回 VMC。
    if (next < NORMAL_MIT_FRONT_LIFT || next > NORMAL_MIT_DONE ||
        (next != NORMAL_MIT_DONE && !s_ctrl.normal_mit.steps[next - NORMAL_MIT_FRONT_LIFT].configured)) {
        return 0U;
    }

    if (s_ctrl.normal_mode.joint_mode != JOINT_MODE_MIT) {
        s_ctrl.normal_mit.return_to_hold = s_ctrl.normal_mode.joint_mode == JOINT_MODE_VMC_HOLD;
    }
    s_ctrl.normal_mode.joint_mode = JOINT_MODE_MIT;
    s_ctrl.normal_mode.mit_state = next;
    s_ctrl.normal_mit.step_started = 0U;
    s_ctrl.state_time_ms = 0U;
    return 1U;
}

extern dm_joint_motor joint_FL, joint_RL, joint_FR, joint_RR;
static dm_joint_motor *const s_hold_joints[4] = {&joint_FL, &joint_RL, &joint_FR, &joint_RR};

static void armored_mit_set_gains(float kp, float kd)
{
    for (uint8_t i = 0U; i < 4U; ++i) {
        s_hold_joints[i]->MIT_kp = isfinite(kp) && kp > 0.0f ? kp : 0.0f;
        s_hold_joints[i]->MIT_kd = isfinite(kd) && kd > 0.0f ? kd : 0.0f;
    }
}

/** 正式与临时入口共用 MIT 状态机；定角目标顺序为 FL、RL、FR、RR。 */
static void normal_MIT_state_execute(uint8_t count, const mit_hold_cfg_t *cfg, float duration_s)
{
    armored_mit_set_gains(cfg->kp, cfg->kd);
    const bool hold = s_ctrl.normal_mode.joint_mode == JOINT_MODE_MIT_HOLD;
    normal_mit_state_t state = s_ctrl.normal_mode.mit_state;
    if (!joint_motor_is_enabled()) {
        // 动作中断时保留步号，恢复后从实际角度重新申请本步。
        if (hold) {s_ctrl.normal_mode.mit_state = NORMAL_MIT_WAIT_FEEDBACK;}
        s_ctrl.normal_mit.step_started = 0U;
        (void)joint_motor_zero_torque_ctrl(count);
        return;
    }

    if (hold) {
        const float *targets = cfg->pos_rad;
        state = s_hold_joints[0]->MIT_kp > 0.0f ? NORMAL_MIT_HOLD : NORMAL_MIT_DAMPING;
        if (state != s_ctrl.normal_mode.mit_state) {
            if (!joint_motor_MIT_mode_enter()) {
                (void)joint_motor_zero_torque_ctrl(count);
                return;
            }
            s_ctrl.normal_mode.mit_state = state;
            s_ctrl.normal_mit.step_started = 0U;
        }
        if (duration_s == 0.0f) {
            (void)joint_motor_MIT_mode_ctrl(count, JOINT_MOTOR_ALL,
                targets[0], targets[1], targets[2], targets[3]);
            return;
        }

        joint_motor_id_t mask = 0;
        if (state == NORMAL_MIT_HOLD && !joint_motor_MIT_is_busy()) {
            for (uint8_t i = 0U; i < 4U; ++i) {
                if (isfinite(targets[i]) && targets[i] != s_hold_joints[i]->MIT_target_POS &&
                    isfinite(s_hold_joints[i]->dm_motor.feedback.POS)) {
                    mask |= 1U << i;
                }
            }
            if (mask && !joint_motor_MIT_move_request(mask, duration_s)) {
                mask = 0;
            }
        }

        // 忙碌时用空掩码推进已受理的轨迹，结束后再受理最新目标。
        (void)joint_motor_MIT_mode_ctrl(count, mask, targets[0], targets[1], targets[2], targets[3]);
        return;
    }

    // 直接进入多阶段模式时从第一步开始，后续由外部显式切步。
    if (state < NORMAL_MIT_FRONT_LIFT) {
        state = NORMAL_MIT_FRONT_LIFT;
        s_ctrl.normal_mode.mit_state = state;
        s_ctrl.normal_mit.step_started = 0U;
    }
    if (state == NORMAL_MIT_DONE && !joint_motor_MIT_is_busy() &&
        s_imu && isfinite(s_imu->euler.pitch) && isfinite(s_imu->euler.roll) &&
        isfinite(joint_motor_get_height()) &&
        isfinite(s_ctrl.normal_vmc.target_height_mm) &&
        isfinite(s_ctrl.normal_vmc.target_pitch_deg) &&
        isfinite(s_ctrl.normal_vmc.target_roll_deg) &&
        joint_motor_height_move_request(JOINT_SMOOTH_HEIGHT, 1.0f)) {
        s_ctrl.normal_mit.step_started = 0U;
        s_ctrl.idle_time_ms = 0U;
        s_ctrl.state_time_ms = 0U;
        s_ctrl.normal_mode.vmc_state = JOINT_VMC_RISING;
        s_ctrl.normal_mode.joint_mode = s_ctrl.normal_mit.return_to_hold ? JOINT_MODE_VMC_HOLD : JOINT_MODE_VMC;
        s_ctrl.normal_mit.return_to_hold = 0U;
        normal_vmc_state_execute(count);
        return;
    }

    // DONE 等待切换期间沿用 MIT 目标，继续推进尚未结束的轨迹。
    if ((unsigned int)state >= (unsigned int)NORMAL_MIT_DONE) {
        joint_motor_MIT_mode_ctrl(
            count, (joint_motor_id_t)0, 0.0f, 0.0f, 0.0f, 0.0f);
        return;
    }

    const normal_mit_step_config_t *step = &s_ctrl.normal_mit.steps[state - NORMAL_MIT_FRONT_LIFT];

    // 参数已配置且本步尚未启动时，尝试提交一次平滑请求。
    if (!s_ctrl.normal_mit.step_started && step->configured) {
        if (!joint_motor_MIT_mode_enter()) {
            (void)joint_motor_zero_torque_ctrl(count);
            return;
        }
        if (joint_motor_MIT_move_request(step->motor_mask, step->duration_s)) {
            s_ctrl.normal_mit.step_started = 1U;
            s_ctrl.state_time_ms = 0U;
        }
    }

    // 请求未成功时保持旧目标，不直接写入新角度。
    if (!s_ctrl.normal_mit.step_started) {
        joint_motor_MIT_mode_ctrl(
            count, (joint_motor_id_t)0, 0.0f, 0.0f, 0.0f, 0.0f);
        return;
    }

    // 持续执行本步；轨迹结束后保持目标，步骤切换由外部控制。
    joint_motor_MIT_mode_ctrl(
        count, step->motor_mask,
        step->target_pos[0], step->target_pos[1],
        step->target_pos[2], step->target_pos[3]);
}

/** 速度斜坡目标每拍更新 */
static void armored_speed_ramp_update(float dt)
{
    const float accel_limit = 3.0f;  // 测试用加速度上限，m/s²
    const float max_step = accel_limit * dt;

    const float dx = s_ctrl.target_vx - s_ctrl.speed_ramp.vx;
    const float dy = s_ctrl.target_vy - s_ctrl.speed_ramp.vy;
    const float distance = sqrtf(dx * dx + dy * dy);

    if (distance <= max_step) {
        s_ctrl.speed_ramp.vx = s_ctrl.target_vx;
        s_ctrl.speed_ramp.vy = s_ctrl.target_vy;
        return;
    }

    const float scale = max_step / distance;
    s_ctrl.speed_ramp.vx += dx * scale;
    s_ctrl.speed_ramp.vy += dy * scale;
}

static void armored_input_update(void)
{
    Armored_read_dbus_data();
    armored_keymap_dbus_update(dbus, &s_cmd);

    /* 进出 PC 档均丢弃旧帧，重新授权后只接受新命令。 */
    const uint8_t active = s_cmd.valid && s_cmd.chassis.enable && s_cmd.source == ARMORED_SOURCE_PC;
    if (active != s_ctrl.pc_rotation_active) {
        app_armored_pc_cmd_clear();
        s_ctrl.pc_rotation_active = active;
    }
    if (active) {
        /* 左杆仍决定 vx、vy，PC 只接管旋转。 */
        const float wz = app_armored_pc_chassis_wz(ARMORED_PC_WZ_TIMEOUT_MS);
        s_cmd.chassis.wz = lib_clamp(wz, -ARMORED_PC_MAX_WZ_RAD_S, ARMORED_PC_MAX_WZ_RAD_S);
    }
}

/**
 * @brief 根据云台反馈更新底盘跟随角速度。
 * @return 底盘目标角速度，单位 rad/s，反馈无效时返回 0。
 */
static float armored_follow_gimbal_update(void)
{
    Armored_gimbal_feedback_t feedback = {0};

    if (!app_chassis_armored_gimbal_feedback_rx(&feedback)) {return 0.0f;}

    if (!feedback.yaw_ready || !feedback.imu_ready) {return 0.0f;}

    return mecanum_heading_ctrl(feedback.yaw_relative_deg);
}

/** 更新底盘运动目标 */
static void armored_chassis_target_update(void)
{
    if (!s_cmd.valid ||!s_cmd.chassis.enable ||
        s_cmd.source == ARMORED_SOURCE_STOP) {

        s_ctrl.target_vx = 0.0f;
        s_ctrl.target_vy = 0.0f;
        s_ctrl.target_wz = 0.0f;

        s_ctrl.speed_ramp = (armored_speed_ramp_t){0};
        return;
        }

    s_ctrl.target_vx = s_cmd.chassis.vx;
    s_ctrl.target_vy = s_cmd.chassis.vy;

    if (s_cmd.chassis.follow_gimbal) {
        s_ctrl.target_wz = armored_follow_gimbal_update();
    } else {
        s_ctrl.target_wz = s_cmd.chassis.wz;
    }
}

static void armored_gimbal_cmd_send(void)
{
    Armored_gimbal_cmd_t cmd = {0};

    if (s_cmd.valid) {
        switch (s_cmd.source) {
        case ARMORED_SOURCE_DBUS:
            cmd.source = ARMORED_CMD_SOURCE_DBUS;
            cmd.enable = s_cmd.gimbal.enable;
            cmd.mode = ARMORED_GIMBAL_MODE_WORLD_RATE;
            cmd.yaw_target = s_cmd.gimbal.yaw_rate_dps;
            cmd.pitch_target = s_cmd.gimbal.pitch_rate_dps;
            break;

        case ARMORED_SOURCE_PC:
            cmd.source = ARMORED_CMD_SOURCE_PC;
            cmd.enable = s_cmd.gimbal.enable;
            cmd.mode = ARMORED_GIMBAL_MODE_WORLD_ANGLE;
            break;

        case ARMORED_SOURCE_STOP:
        default:
            break;
        }
    }

    app_chassis_armored_gimbal_cmd_tx(&cmd);
}

static Armored_gantry_mode_t armored_gantry_mode_convert(
    armored_gantry_mode_t mode)
{
    switch (mode) {
    case ARMORED_GANTRY_RATE:
        return ARMORED_GANTRY_MODE_RATE;

    case ARMORED_GANTRY_POSITION:
        return ARMORED_GANTRY_MODE_POSITION;

    case ARMORED_GANTRY_STOP:
    default:
        return ARMORED_GANTRY_MODE_STOP;
    }
}

static void armored_extension_cmd_send(void)
{
    Armored_extension_cmd_t cmd = {0};

    if (s_cmd.valid &&(s_cmd.source == ARMORED_SOURCE_DBUS ||s_cmd.source == ARMORED_SOURCE_PC)) {
        cmd.mode = armored_gantry_mode_convert(s_cmd.extension.mode);
        cmd.speed_rpm = s_cmd.extension.speed_rpm;
        cmd.target_count = s_cmd.extension.target_count;
        cmd.max_speed_rpm = s_cmd.extension.max_speed_rpm;
    }

    app_chassis_armored_extension_cmd_tx(&cmd);
}

static void armored_lift_cmd_send(void)
{
    Armored_lift_cmd_t cmd = {0};

    if (s_cmd.valid &&(s_cmd.source == ARMORED_SOURCE_DBUS ||s_cmd.source == ARMORED_SOURCE_PC)) {
        cmd.mode = armored_gantry_mode_convert(s_cmd.lift.mode);
        cmd.speed_rpm = s_cmd.lift.speed_rpm;
        cmd.target_count = s_cmd.lift.target_count;
    }

    app_chassis_armored_lift_cmd_tx(&cmd);
}

static void armored_aux_cmd_send(void)
{
    Armored_aux_cmd_t cmd = {0};

    if (s_cmd.valid &&(s_cmd.source == ARMORED_SOURCE_DBUS ||s_cmd.source == ARMORED_SOURCE_PC)) {
        cmd.servo_enable = s_cmd.servo.enable;
        cmd.pulse1_us = s_cmd.servo.pulse1_us;
        cmd.pulse2_us = s_cmd.servo.pulse2_us;
        cmd.feeder_enable = s_cmd.launcher.feeder_enable;
        cmd.friction_enable = s_cmd.launcher.friction_enable;
    }

    app_chassis_armored_aux_cmd_tx(&cmd);
}

/** CAN1 板间通信错峰调度，每 1ms 调用一次。 */
static void armored_can1_schedule_1khz(void)
{
    ++s_ctrl.scheduler.can1_phase;
    ++s_ctrl.scheduler.aux_ticks;

    switch (s_ctrl.scheduler.can1_phase) {
    case 1:
        armored_gimbal_cmd_send();
        break;

    case 2:
        armored_extension_cmd_send();
        break;

    case 3:
        armored_lift_cmd_send();
        break;

    case 4:
        if (s_ctrl.scheduler.aux_ticks >= 20U) {
            s_ctrl.scheduler.aux_ticks = 0U;
            armored_aux_cmd_send();
        }
        break;

    default:
        break;
    }

    /* 4ms 调度周期复位 */
    if (s_ctrl.scheduler.can1_phase >= 4U) {
        s_ctrl.scheduler.can1_phase = 0U;
    }
}

/** 底盘日常模式关节控制 */
static void armored_joint_control(uint8_t count)
{
    // 每拍都读 A 键，忙碌或停止期间的按下不留到下一步。
    const uint8_t a_pressed = armored_gamepad_a_pressed();
    const bool enabled = s_cmd.valid && s_cmd.chassis.enable && s_cmd.source != ARMORED_SOURCE_STOP;
    if (s_ctrl.normal_mode.joint_mode == JOINT_MODE_MIT && !enabled) {
        // 停机时取消 MIT 动作，持续站立模式从实测姿态平滑恢复支撑。
        s_ctrl.normal_mit.step_started = 0U;
        joint_motor_height_traj_init();
        s_ctrl.normal_mode.vmc_state = JOINT_VMC_REST;
        s_ctrl.normal_mode.joint_mode = s_ctrl.normal_mit.return_to_hold ? JOINT_MODE_VMC_HOLD : JOINT_MODE_VMC;
        if (s_ctrl.normal_mit.return_to_hold && joint_motor_height_move_request(JOINT_SMOOTH_ALL, 1.0f)) {
            s_ctrl.normal_mode.vmc_state = JOINT_VMC_RISING;
            s_ctrl.state_time_ms = 0U;
        }
        s_ctrl.normal_mit.return_to_hold = 0U;
    }

    if (a_pressed && enabled && joint_motor_is_enabled() && !joint_motor_MIT_is_busy()) {
        if (s_ctrl.normal_mode.joint_mode == JOINT_MODE_VMC_HOLD &&
            s_imu && s_imu_ready && isfinite(s_imu->euler.pitch) && isfinite(s_imu->euler.roll) &&
            isfinite(joint_motor_get_height()) && s_ctrl.normal_vmc.target_height_mm == joint_motor_get_height_ref()) {
            (void)normal_mit_set_step(MIT_STEP_SELECT_DIRECT, NORMAL_MIT_FRONT_LIFT);
        } else if (s_ctrl.normal_mode.joint_mode == JOINT_MODE_MIT) {
            (void)normal_mit_set_step(MIT_STEP_SELECT_SEQUENTIAL, NORMAL_MIT_DONE);
        }
    }

    switch (s_ctrl.normal_mode.joint_mode) {
    case JOINT_MODE_MIT:
    case JOINT_MODE_MIT_HOLD: {
        const mit_hold_cfg_t cfg = s_mit_hold_cfg;
        normal_MIT_state_execute(count, &cfg, ARMORED_MIT_HOLD_MOVE_DURATION_S);
        break;
    }

    case JOINT_MODE_VMC:
    case JOINT_MODE_VMC_HOLD:
        // 中断动作后清除未完成的 MIT 轨迹，反馈无效时留到下一拍重试。
        if (joint_motor_MIT_is_busy()) {(void)joint_motor_MIT_mode_enter();}
        s_ctrl.normal_mode.mit_state = NORMAL_MIT_WAIT_FEEDBACK;
        normal_vmc_state_execute(count);
        break;

    default:
        joint_motor_zero_torque_ctrl(count);
        break;
    }
}

/**
 * @brief 底盘 CAN2 电机及超级电容错峰调度。
 * @note 每 1ms 调用一次，关节与麦轮控制周期均为 4ms。
 */
static void armored_can2_schedule_1khz(void)
{
    ++s_ctrl.scheduler.can2_phase;

    switch (s_ctrl.scheduler.can2_phase) {
    case 1:
        /* 关节控制，左右交替发送 */
        armored_joint_control(s_ctrl.scheduler.joint_send_count++);
        break;

    case 2:
        /* 更新超级电容控制参数并尝试发送 */
        app_armored_super_cap_update_control(mecanum_feedback_is_fresh(), 1U);
        app_armored_super_cap_tx_step();
        break;

    case 3:
        /* 麦轮控制 */
        mecanum_ctrl_body(s_ctrl.target_vx,s_ctrl.target_vy,s_ctrl.target_wz,0.0f);
        break;

    case 4:
        /* 预留 */
        break;

    default:
        break;
    }

    /* 4ms 调度周期复位 */
    if (s_ctrl.scheduler.can2_phase >= 4U) {
        s_ctrl.scheduler.can2_phase = 0U;
    }
}

void app_armored_ctrl_1khz(void)
{
    /* 更新 IMU */
    armored_ahrs_update(0.001f);
    /* 读取遥控器并生成整车命令 */
    armored_input_update();
    /* 更新底盘控制目标 */
    armored_chassis_target_update();
    /* CAN1 板间通信 */
    armored_can1_schedule_1khz();
    /* CAN2 通信 */
    armored_can2_schedule_1khz();
    // TODO: 更新输入，按 4 ms 节拍执行状态机及关节、麦轮控制。
}




/** 临时调试用 */

/* 临时调参直接复用底层电机实例。 */
extern M3508_wheel_drive MOTOR_DRIVE_FL, MOTOR_DRIVE_RL, MOTOR_DRIVE_FR, MOTOR_DRIVE_RR;

volatile armored_ctrl_temp_t armored_ctrl_temp = {
    .joint_kp = 100.0f,
    .joint_kd = 3.0f,
    .joint_pos = {-1.0f, 1.0f, 1.0f, -1.0f}, // FL、RL、FR、RR，rad
};

// 0 直接使用目标角度作为起立对照；大于 0 启用角度过渡，单位 s。
#define ARMORED_TEMP_MIT_MOVE_DURATION_S 1.0f
#define ARMORED_TEMP_CTRL_PERIOD_MS 4U
#define ARMORED_TEMP_WHEEL_OFFSET_MS 2U
// 临时轮速输入来源，Monitor 模式直接使用手动写入的 vx、vy、wz。
#define ARMORED_TEMP_WHEEL_MONITOR 0
#define ARMORED_TEMP_WHEEL_DBUS 1
#define ARMORED_TEMP_WHEEL_GAMEPAD 2
#define ARMORED_TEMP_WHEEL_DBUS_KEYBROAD 3
#define ARMORED_TEMP_WHEEL_SOURCE ARMORED_TEMP_WHEEL_DBUS
#define ARMORED_TEMP_DBUS_LINEAR_MAX 3.0f  // m/s
#define ARMORED_TEMP_DBUS_ANGULAR_MAX 2.0f // rad/s
#define ARMORED_TEMP_DBUS_DEADZONE 15.0f   // 摇杆原始值


static uint8_t s_temp_divider;
static uint8_t s_temp_send_count;

void app_armored_ctrl_init_temp(drv_imu_t *imu)
{

    armored_ahrs_init(imu);
    drv_dbus_port_init();
    drv_game_controller_uart_init(&huart1);
    mecnum_init();
    /* 四轮默认增益一致，临时入口用左前轮的初值填充 Watch 调参变量。 */
    armored_ctrl_temp.wheel_kp = MOTOR_DRIVE_FL.pid.kp;
    armored_ctrl_temp.wheel_ki = MOTOR_DRIVE_FL.pid.ki;
    armored_ctrl_temp.wheel_kd = MOTOR_DRIVE_FL.pid.kd;
    armored_ctrl_temp.wheel_max_iout = MOTOR_DRIVE_FL.pid.max_iout;
    joint_motor_init();
    app_armored_super_cap_init();
    s_temp_divider = 0U;
    s_temp_send_count = 0U;
    s_ctrl.normal_mode.joint_mode = JOINT_MODE_MIT_HOLD;
    normal_mit_steps_init();
    s_ctrl.normal_mode.mit_state = NORMAL_MIT_WAIT_FEEDBACK;
}


// void app_armored_ctrl_vofa_send_power_model_temp(void)
// {
//     static uint32_t previous_sample_us;
//     static uint64_t elapsed_us;
//     static uint8_t has_previous_sample;
//
//     const M3508_wheel_drive *const wheels[4] = {
//         &MOTOR_DRIVE_FL, &MOTOR_DRIVE_RL, &MOTOR_DRIVE_FR, &MOTOR_DRIVE_RR
//     };
//     struct {
//         int16_t submitted_current;
//         int16_t speed_rpm;
//         int16_t feedback_current;
//         uint32_t feedback_rx_us;
//         uint8_t has_feedback;
//     } wheel_samples[4];
//
//     const uint32_t irq_state = __get_PRIMASK();
//     __disable_irq();
//     const uint32_t now_us = bsp_tim_get_tick_us();
//     const armored_power_meter_sample_t power = s_power_meter1;
//     const uint32_t command_tx_us = sendcurrent_tx_us;
//     const uint8_t has_command = has_send_current;
// #if DRV_VOFA_CHANNEL_COUNT >= 22U
//     const armored_wheel_power_sample_t estimate = armored_submitted_wheel_power;
// #endif
//     for (unsigned int i = 0; i < 4U; ++i) {
//         wheel_samples[i].submitted_current = wheels[i]->submitted_current;
//         wheel_samples[i].speed_rpm = wheels[i]->motor_data.speed;
//         wheel_samples[i].feedback_current = wheels[i]->motor_data.current;
//         wheel_samples[i].feedback_rx_us = wheels[i]->feedback_rx_us;
//         wheel_samples[i].has_feedback = wheels[i]->has_feedback;
//     }
//     __set_PRIMASK(irq_state);
//
//     // 累加相邻采样的无符号时间差，TIM2 回绕时仍能连续记录。
//     if (has_previous_sample) {
//         elapsed_us += (uint32_t)(now_us - previous_sample_us);
//     }
//     previous_sample_us = now_us;
//     has_previous_sample = 1U;
//
//     float data[DRV_VOFA_CHANNEL_COUNT] = {
//         [0] = power.data.power, // 电池侧功率，W
//         [13] = (float)elapsed_us / 1000.0f, // 相对首帧的时间，ms
//         [14] = has_command ? (float)(uint32_t)(now_us - command_tx_us) : -1.0f,
//         [19] = power.has_feedback ? (float)(uint32_t)(now_us - power.rx_us) : -1.0f,
// #if DRV_VOFA_CHANNEL_COUNT >= 22U
//         [20] = estimate.valid ? estimate.power_w : -1.0f,
//         [21] = estimate.valid ? (float)(uint32_t)(now_us - estimate.estimate_us) : -1.0f,
// #endif
//     };
//     for (unsigned int i = 0; i < 4U; ++i) {
//         data[1U + i] = wheel_samples[i].submitted_current * ARMORED_C620_CURRENT_A_PER_LSB;
//         data[5U + i] = lib_rpm_to_rad_s(wheel_samples[i].speed_rpm);
//         data[9U + i] = (float)wheel_samples[i].feedback_current;
//         data[15U + i] = wheel_samples[i].has_feedback
//             ? (float)(uint32_t)(now_us - wheel_samples[i].feedback_rx_us) : -1.0f;
//     }
//     (void)drv_vofa_port_send(data);
// }

void app_armored_ctrl_vofa_send_power_meter_temp(void)
{
    float data[DRV_VOFA_CHANNEL_COUNT] ={0};
    data[0] = s_power_meter1.data.power;
    data[1] = s_power_meter1.data.bat_v * 0.01f;
    data[2] = s_power_meter1.data.bat_i * 0.01f;
    data[3] = s_super_cap.feedback.battery_current;
    data[4] = s_super_cap.feedback.battery_voltage;
        (void)drv_vofa_port_send(data);
}


/** 将 DBUS 摇杆映射到 [-1, 1]，回中死区输出为 0。 */
static float armored_dbus_axis_temp(uint16_t channel)
{
    const float centered = (float)channel - DRV_DBUS_CHANNEL_CENTER;
    const float magnitude = lib_remap_clamp(fabsf(centered), ARMORED_TEMP_DBUS_DEADZONE,
                                            DRV_DBUS_CHANNEL_RANGE, 0.0f, 1.0f);
    return copysignf(magnitude, centered);
}

static void armored_wheel_dbus_ctrl_temp(void)
{
    Armored_read_dbus_data();
    if (!dbus || dbus->rc.s1 != DRV_DBUS_SWITCH_MIDDLE) {
        (void)mecanum_stop();
        return;
    }

    const float vx = ARMORED_TEMP_DBUS_LINEAR_MAX * armored_dbus_axis_temp(dbus->rc.ch[3]);
    const float vy = -ARMORED_TEMP_DBUS_LINEAR_MAX * armored_dbus_axis_temp(dbus->rc.ch[2]);
    const float wz = -ARMORED_TEMP_DBUS_ANGULAR_MAX * armored_dbus_axis_temp(dbus->rc.ch[0]);
    if (dbus->rc.s2 == DRV_DBUS_SWITCH_MIDDLE) {
        (void)mecanum_ctrl_body(vx, vy, wz, 0.0f);
    } else if (dbus->rc.s2 == DRV_DBUS_SWITCH_UP && s_imu_ready && drv_imu_port_is_online(20U)) {
        (void)mecanum_ctrl_world(vx, vy, wz, s_imu->euler.yaw, 0.0f);
    } else {
        (void)mecanum_stop();
    }
}

static float armored_gamepad_axis(float value)
{
    return fabsf(value) <= 0.1f ? 0.0f : value;
}

/** 更新临时车体速度目标，返回 1 表示允许驱动。 */
static uint8_t armored_wheel_gamepad_update_temp(void)
{
    if (!Armored_read_game_controller_data() || !game_ctrler.lb) {
        armored_ctrl_temp.vx = 0.0f;
        armored_ctrl_temp.vy = 0.0f;
        armored_ctrl_temp.wz = 0.0f;
        return 0U;
    }

    armored_ctrl_temp.vx = -1.0f * armored_gamepad_axis(game_ctrler.ly); // m/s
    armored_ctrl_temp.vy = -1.0f * armored_gamepad_axis(game_ctrler.lx); // m/s
    armored_ctrl_temp.wz = -2.0f * armored_gamepad_axis(game_ctrler.rx); // rad/s
    return 1U;
}

void app_armored_ctrl_1khz_temp(void)
{
    armored_ahrs_update(0.001f);

    if (++s_temp_divider == ARMORED_TEMP_CTRL_PERIOD_MS) {
        const bool hold = s_ctrl.normal_mode.joint_mode == JOINT_MODE_MIT_HOLD;
        if (armored_gamepad_a_pressed() && joint_motor_is_enabled() && !joint_motor_MIT_is_busy() &&
            (hold || s_ctrl.normal_mit.step_started)) {
            if (hold) {
                (void)normal_mit_set_step(MIT_STEP_SELECT_DIRECT, NORMAL_MIT_FRONT_LIFT);
            } else if (s_ctrl.normal_mode.mit_state == NORMAL_MIT_REAR_LIFT) {
                s_ctrl.normal_mode.joint_mode = JOINT_MODE_MIT_HOLD;
            } else {
                (void)normal_mit_set_step(MIT_STEP_SELECT_SEQUENTIAL, NORMAL_MIT_DONE);
            }
        }

        const mit_hold_cfg_t cfg = {
            .kp = armored_ctrl_temp.joint_kp,
            .kd = armored_ctrl_temp.joint_kd,
            .pos_rad = {armored_ctrl_temp.joint_pos[0], armored_ctrl_temp.joint_pos[1],
                        armored_ctrl_temp.joint_pos[2], armored_ctrl_temp.joint_pos[3]},
        };
        normal_MIT_state_execute(s_temp_send_count++, &cfg, ARMORED_TEMP_MIT_MOVE_DURATION_S);
    } else if (s_temp_divider == ARMORED_TEMP_CTRL_PERIOD_MS + ARMORED_TEMP_WHEEL_OFFSET_MS) {
        // 此时已进入下一个关节周期 2 ms，保留这段计数。
        s_temp_divider = ARMORED_TEMP_WHEEL_OFFSET_MS;
        M3508_wheel_drive *wheels[4] = {
            &MOTOR_DRIVE_FL, &MOTOR_DRIVE_RL, &MOTOR_DRIVE_FR, &MOTOR_DRIVE_RR
        };
        for (uint8_t i = 0U; i < 4U; ++i) {
            wheels[i]->pid.kp = armored_ctrl_temp.wheel_kp;
            wheels[i]->pid.ki = armored_ctrl_temp.wheel_ki;
            wheels[i]->pid.kd = armored_ctrl_temp.wheel_kd;
            wheels[i]->pid.max_iout = armored_ctrl_temp.wheel_max_iout;
        }
        app_armored_super_cap_update_control(mecanum_feedback_is_fresh(),1);
        if (ARMORED_TEMP_WHEEL_SOURCE == ARMORED_TEMP_WHEEL_DBUS) {
            armored_wheel_dbus_ctrl_temp();
        } else if (ARMORED_TEMP_WHEEL_SOURCE == ARMORED_TEMP_WHEEL_GAMEPAD &&
                   !armored_wheel_gamepad_update_temp()) {
            (void)mecanum_stop();
        } else if (ARMORED_TEMP_WHEEL_SOURCE == ARMORED_TEMP_WHEEL_DBUS_KEYBROAD) {
            armored_keymap_read_cmd_tmp(&s_cmd);
            s_ctrl.target_vx = s_cmd.chassis.vx;
            s_ctrl.target_vy = s_cmd.chassis.vy;
            armored_speed_ramp_update(0.004f);
            mecanum_ctrl_body(s_ctrl.speed_ramp.vx, s_ctrl.speed_ramp.vy,0.0f,0.0f);
        }else {
            if (game_ctrler.rb) {
                (void)mecanum_ctrl_world(armored_ctrl_temp.vx, armored_ctrl_temp.vy, armored_ctrl_temp.wz,s_imu->euler.yaw, 0.0f);
            }
            else{ (void)mecanum_ctrl_body(armored_ctrl_temp.vx, armored_ctrl_temp.vy, armored_ctrl_temp.wz, 0.0f);}

        }
        app_armored_ctrl_vofa_send_power_meter_temp();
        app_armored_super_cap_tx_step();
    }
}

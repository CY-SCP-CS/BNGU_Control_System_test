/**
 * @file    app_gimbal_comm.c
 * @brief   云台CAN通信协议实现
 * @note    0x120 在 200Hz 调度中转发到 0x111 给底盘
 *          CAN RX 回调在中断上下文执行, 只做数据拷贝不调用复杂逻辑
 */
#include "app_gimbal_comm.h"
#include "project_cfg.h"
#include "app_chassis_comm.h"
#include "app_sentry_gimbal.h"

#include "bsp_can.h"
#include "bsp_tim.h"
#include "drv_dbus.h"
#include "lib_math.h"
#include "app_sentry_velocity_ramp.h"

#include <string.h>

#include <math.h>

// ─── 私有接收状态 ────────────────────────────────

static app_gimbal_comm_rx_t s_rx;
static volatile uint8_t s_radar_is_pending;
static volatile uint8_t s_updated_mask;
static uint8_t s_has_radar_command;
static volatile uint32_t s_radar_command_tick_ms;
static app_sentry_velocity_ramp_t s_can_chassis_ramp;
static uint32_t s_test_sequence;
static uint32_t s_test_tx_tick_ms;

/** 0x233 实际提交给 BSP 的帧；保留外部符号供 Keil Watch 核对运行中的固件与字节。
 *  accepted_count 仅表示 BSP 接受，不能作为 CAN 总线 ACK 或上位机收到的证明。
 */
typedef struct {
    const char *build_time;
    int16_t scaled_quat[4];       /* w/x/y/z，乘以 30000 后的有符号整数 */
    uint8_t payload[8];          /* 发送端小端序原始字节，与总线抓包逐字节对比 */
    uint32_t attempt_count;
    uint32_t accepted_count;
    uint8_t last_status;         /* 最近一次 bsp_can_tx：0 接受，1 拒绝 */
} app_gimbal_quat_tx_debug_t;

app_gimbal_quat_tx_debug_t app_gimbal_quat_tx_debug;

static void gimbal_forward_chassis_speed_cmd(const app_gimbal_radar_cmd_t *cmd);

// ─── CAN RX 回调 (中断上下文) ──────────────────────

static void on_radar_cmd(uint32_t std_id, uint8_t *data, uint8_t len)
{
    (void)std_id;
    if (len < 8) {
        return;
    }
    memcpy(&s_rx.radar_speed, data, sizeof(s_rx.radar_speed));
    s_updated_mask |= APP_GIMBAL_COMM_UPDATE_RADAR_SPEED;
    s_radar_command_tick_ms=bsp_tim_get_tick_ms();
    s_radar_is_pending = 1;
}

static void on_speed_no_shoot(uint32_t std_id, uint8_t *data, uint8_t len)
{
    (void)std_id;
    if (!data || len < 8) {
        return;
    }
    app_gimbal_speed_cmd_t cmd;
    memcpy(&cmd, data, sizeof(cmd));
    if (!isfinite(cmd.yaw_inc) || !isfinite(cmd.pitch_inc)) {
        return;
    }
    s_rx.speed_no_shoot = cmd;
    s_updated_mask |= APP_GIMBAL_COMM_UPDATE_SPEED_NO_SHOOT;
}

static void on_angle_no_shoot(uint32_t std_id, uint8_t *data, uint8_t len)
{
    (void)std_id;
    if (!data || len < 8) {
        return;
    }
    app_gimbal_angle_cmd_t cmd;
    memcpy(&cmd, data, sizeof(cmd));
    if (!isfinite(cmd.yaw_abs) || !isfinite(cmd.pitch_abs)) {
        return;
    }
    s_rx.angle_no_shoot = cmd;
    /* 0x123/0x127 共用绝对角度目标，只保留最后收到的有效帧。 */
    s_updated_mask &= (uint8_t)~APP_GIMBAL_COMM_UPDATE_ANGLE_SHOOT;
    s_updated_mask |= APP_GIMBAL_COMM_UPDATE_ANGLE_NO_SHOOT;
}

static void on_speed_shoot(uint32_t std_id, uint8_t *data, uint8_t len)
{
    (void)std_id;
    if (!data || len < 8) {
        return;
    }
    app_gimbal_speed_cmd_t cmd;
    memcpy(&cmd, data, sizeof(cmd));
    if (!isfinite(cmd.yaw_inc) || !isfinite(cmd.pitch_inc)) {
        return;
    }
    s_rx.speed_shoot = cmd;
    s_updated_mask |= APP_GIMBAL_COMM_UPDATE_SPEED_SHOOT;
}

static void on_angle_shoot(uint32_t std_id, uint8_t *data, uint8_t len)
{
    (void)std_id;
    if (!data || len < 8) {
        return;
    }
    app_gimbal_angle_cmd_t cmd;
    memcpy(&cmd, data, sizeof(cmd));
    if (!isfinite(cmd.yaw_abs) || !isfinite(cmd.pitch_abs)) {
        return;
    }
    s_rx.angle_shoot = cmd;
    s_updated_mask &= (uint8_t)~APP_GIMBAL_COMM_UPDATE_ANGLE_NO_SHOOT;
    s_updated_mask |= APP_GIMBAL_COMM_UPDATE_ANGLE_SHOOT;
}

static void on_shoot_cmd(uint32_t std_id, uint8_t *data, uint8_t len)
{
    (void)std_id;
    /* 协议规定 DLC=4 */
    if (len < 4) {
        return;
    }
    s_rx.shoot.shoot_switch = data[0];
    s_rx.shoot.retreat      = data[1];
    s_updated_mask |= APP_GIMBAL_COMM_UPDATE_SHOOT;
}

// ─── 公有接口 ─────────────────────────────────────

void app_gimbal_comm_init(void)
{
    memset(&s_rx, 0, sizeof(s_rx));
    s_radar_is_pending = 0U;
    s_updated_mask = 0U;
    s_has_radar_command = 0U;
    s_can_chassis_ramp = (app_sentry_velocity_ramp_t){0};
    s_test_sequence = 0U;
    s_test_tx_tick_ms = bsp_tim_get_tick_ms();

    bsp_can_rx_reg(&hcan1, APP_GIMBAL_CAN_ID_RADAR_SPEED,
                                 on_radar_cmd);
    bsp_can_rx_reg(&hcan1, APP_GIMBAL_CAN_ID_SPEED_NO_SHOOT,
                                 on_speed_no_shoot);
    bsp_can_rx_reg(&hcan1, APP_GIMBAL_CAN_ID_ANGLE_NO_SHOOT,
                                 on_angle_no_shoot);
    bsp_can_rx_reg(&hcan1, APP_GIMBAL_CAN_ID_SPEED_SHOOT,
                                 on_speed_shoot);
    bsp_can_rx_reg(&hcan1, APP_GIMBAL_CAN_ID_ANGLE_SHOOT,
                                 on_angle_shoot);
    bsp_can_rx_reg(&hcan1, APP_GIMBAL_CAN_ID_SHOOT_CMD,
                                 on_shoot_cmd);
}

uint8_t app_gimbal_comm_read_rx(app_gimbal_comm_rx_t *rx,
                                uint8_t *updated_mask)
{
    uint32_t irq_state;

    if (!rx || !updated_mask) {
        return 0U;
    }
    irq_state = __get_PRIMASK();
    __disable_irq();
    *rx = s_rx;
    *updated_mask = s_updated_mask;
    s_updated_mask = 0U;
    __set_PRIMASK(irq_state);
    return 1U;
}

uint8_t app_gimbal_comm_dbus_rx(app_gimbal_dbus_input_t *input)
{
    const drv_dbus_data_t *dbus;

    if (!input) {
        return 0U;
    }
    dbus = drv_dbus_port_get_data();
    if (!dbus) {
        return 0U;
    }

    input->launcher_mode = dbus->rc.s1;
    input->chassis_vx_norm = lib_clamp(((float)dbus->rc.ch[0] - DRV_DBUS_CHANNEL_CENTER)
                                       / DRV_DBUS_CHANNEL_RANGE, -1.0f, 1.0f);
    input->chassis_vy_norm = lib_clamp(((float)dbus->rc.ch[1] - DRV_DBUS_CHANNEL_CENTER)
                                       / DRV_DBUS_CHANNEL_RANGE, -1.0f, 1.0f);
    input->yaw_rate_norm = lib_clamp(((float)dbus->rc.ch[2] - DRV_DBUS_CHANNEL_CENTER)
                                     / DRV_DBUS_CHANNEL_RANGE, -1.0f, 1.0f);
    input->pitch_rate_norm = lib_clamp(((float)dbus->rc.ch[3] - DRV_DBUS_CHANNEL_CENTER)
                                       / DRV_DBUS_CHANNEL_RANGE, -1.0f, 1.0f);
    input->chassis_omega_norm = lib_clamp(((float)dbus->rc.rolling_wheel
                                           - DRV_DBUS_CHANNEL_CENTER)
                                          / DRV_DBUS_CHANNEL_RANGE, -1.0f, 1.0f);

    if (dbus->rc.s2 == DRV_DBUS_SWITCH_UP) {
        input->source = APP_GIMBAL_INPUT_DBUS;
    } else if (dbus->rc.s2 == DRV_DBUS_SWITCH_MIDDLE) {
        input->source = APP_GIMBAL_INPUT_CAN;
    } else {
        input->source = APP_GIMBAL_INPUT_ESTOP;
    }
    return 1U;
}

void app_gimbal_comm_process(void)
{
    uint32_t irq_state = __get_PRIMASK();
    __disable_irq();
    uint8_t is_pending = s_radar_is_pending;
    app_gimbal_radar_cmd_t cmd = s_rx.radar_speed;
    uint32_t received_ms=s_radar_command_tick_ms;
    s_radar_is_pending = 0;
    __set_PRIMASK(irq_state);
    app_gimbal_dbus_input_t input = {
        .source = APP_GIMBAL_INPUT_CAN,
    };
    (void)app_gimbal_comm_dbus_rx(&input);
    if (input.source != APP_GIMBAL_INPUT_CAN) {
        s_has_radar_command = 0U;
        s_can_chassis_ramp = (app_sentry_velocity_ramp_t){0};
        return;
    }
    /* Re-forwarding an old command must not keep chassis watchdog alive forever. */
    if ((uint32_t)(bsp_tim_get_tick_ms()-received_ms)>=100U) {
        s_has_radar_command=0U;
        s_can_chassis_ramp=(app_sentry_velocity_ramp_t){0};
        return;
    }
    if (is_pending) s_has_radar_command = 1U;
    /* 即使上位机只发送一次速度，也持续推进斜坡并更新坐标变换。 */
    if (s_has_radar_command) {
        gimbal_forward_chassis_speed_cmd(&cmd);
    }
}

static void gimbal_forward_chassis_speed_cmd(const app_gimbal_radar_cmd_t *cmd)
{
    uint8_t data[8];
    float vx_chassis;
    float vy_chassis;
    long vx_rounded;
    long vy_rounded;

    if (!cmd) {
        return;
    }
    memcpy(data, cmd, sizeof(data));

    /* 0x120 的 vx/vy 是云台坐标系；发给底盘前转为底盘坐标系。 */
    app_sentry_velocity_ramp_update_for_motion(&s_can_chassis_ramp,
        lib_clamp((float)cmd->vx, -SENTRY_CHASSIS_VX_TAR_SPEED_MAX, SENTRY_CHASSIS_VX_TAR_SPEED_MAX),
        lib_clamp((float)cmd->vy, -SENTRY_CHASSIS_VY_TAR_SPEED_MAX, SENTRY_CHASSIS_VY_TAR_SPEED_MAX),
        (float)cmd->vz * APP_CHASSIS_OMEGA_RAD_S_PER_LSB, 0.005f);
    app_sentry_gimbal_velocity_to_chassis(s_can_chassis_ramp.x, s_can_chassis_ramp.y,
                                          &vx_chassis, &vy_chassis);
    vx_rounded = lroundf(vx_chassis);
    vy_rounded = lroundf(vy_chassis);
    if (vx_rounded > 32767L) vx_rounded = 32767L;
    if (vx_rounded < -32768L) vx_rounded = -32768L;
    if (vy_rounded > 32767L) vy_rounded = 32767L;
    if (vy_rounded < -32768L) vy_rounded = -32768L;
    int16_t vx = (int16_t)vx_rounded;
    int16_t vy = (int16_t)vy_rounded;
    memcpy(data, &vx, sizeof(vx));
    memcpy(data + sizeof(vx), &vy, sizeof(vy));
    bsp_can_tx(&hcan1, APP_CHASSIS_CAN_ID_SPEED_CMD, data);
}

// ─── 发送接口 ─────────────────────────────────────

void app_gimbal_comm_test_tx(uint32_t interval_ms)
{
    uint32_t now_ms = bsp_tim_get_tick_ms();
    if (interval_ms == 0U
        || (uint32_t)(now_ms - s_test_tx_tick_ms) < interval_ms) {
        return;
    }
    s_test_tx_tick_ms = now_ms;

    uint8_t data[8];
    uint32_t sequence = ++s_test_sequence;
    uint32_t timestamp_us = bsp_tim_get_tick_us();
    memcpy(data, &sequence, sizeof(sequence));
    memcpy(data + 4, &timestamp_us, sizeof(timestamp_us));
    (void)bsp_can_tx(&hcan1, APP_GIMBAL_CAN_ID_TEST, data);
}

void app_gimbal_comm_gyro_tx(float yaw_tar_speed, float pitch_tar_speed)
{
    uint8_t data[8];
    memcpy(data,      &yaw_tar_speed,   sizeof(float));
    memcpy(data + 4,  &pitch_tar_speed, sizeof(float));
    bsp_can_tx(&hcan1, APP_GIMBAL_CAN_ID_SPEED_FEEDBACK, data);
}

void app_gimbal_comm_angle_tx(float yaw_angle, float pitch_angle)
{
    uint8_t data[8];
    memcpy(data,      &yaw_angle,   sizeof(float));
    memcpy(data + 4,  &pitch_angle, sizeof(float));
    bsp_can_tx(&hcan1, APP_GIMBAL_CAN_ID_ANGLE_FEEDBACK, data);
}

void app_gimbal_comm_fused_yaw_pitch_tx(float yaw_deg, float pitch_deg)
{
    uint8_t data[8];
    memcpy(data,     &yaw_deg,   sizeof(float));
    memcpy(data + 4, &pitch_deg, sizeof(float));
    bsp_can_tx(&hcan1, APP_GIMBAL_CAN_ID_FUSED_YAW_PITCH, data);
}

void app_gimbal_comm_angle_tx_v2(uint16_t yaw, uint16_t pitch,
                                            uint16_t roll, uint16_t interval)
{
    uint8_t data[8];
    memcpy(data,      &yaw,      sizeof(uint16_t));
    memcpy(data + 2,  &pitch,    sizeof(uint16_t));
    memcpy(data + 4,  &roll,     sizeof(uint16_t));
    memcpy(data + 6,  &interval, sizeof(uint16_t));
    bsp_can_tx(&hcan1, APP_GIMBAL_CAN_ID_ANGLE_FEEDBACK_V2, data);
}

void app_gimbal_comm_shoot_tx(const uint8_t data[8])
{
    bsp_can_tx(&hcan1, APP_GIMBAL_CAN_ID_SHOOT_FEEDBACK, (uint8_t *)data);
}

void app_gimbal_comm_quat_tx(int16_t q0, int16_t q1,
                                         int16_t q2, int16_t q3)
{
    uint8_t data[8];
    memcpy(data,      &q0, sizeof(int16_t));
    memcpy(data + 2,  &q1, sizeof(int16_t));
    memcpy(data + 4,  &q2, sizeof(int16_t));
    memcpy(data + 6,  &q3, sizeof(int16_t));
    app_gimbal_quat_tx_debug.build_time = __DATE__ " " __TIME__;
    app_gimbal_quat_tx_debug.scaled_quat[0] = q0;
    app_gimbal_quat_tx_debug.scaled_quat[1] = q1;
    app_gimbal_quat_tx_debug.scaled_quat[2] = q2;
    app_gimbal_quat_tx_debug.scaled_quat[3] = q3;
    memcpy(app_gimbal_quat_tx_debug.payload, data, sizeof(data));
    app_gimbal_quat_tx_debug.attempt_count++;
    uint8_t result = bsp_can_tx(&hcan1, APP_GIMBAL_CAN_ID_IMU_QUATERNION, data);
    app_gimbal_quat_tx_debug.last_status = result;
    if (result == 0U) {
        app_gimbal_quat_tx_debug.accepted_count++;
    }
}

/* ============================ Armored ========================== */

static uint8_t s_armored_cmd_frame[8];
uint8_t s_armored_cmd_received;

#if CURRENT_BOARD == BOARD_GIMBAL
static void on_armored_cmd(uint32_t id, uint8_t *data, uint8_t len)
{
    if (id != ARMORED_CAN_ID_GIMBAL_CMD || !data || len != 8U ||
        data[0] > 1U || data[1] > ARMORED_GIMBAL_MODE_RELATIVE_ANGLE ||
        data[6] > ARMORED_CMD_SOURCE_PC) {
        return;
    }
    memcpy(s_armored_cmd_frame, data, 8U);
    s_armored_cmd_received = 1U;
}
#endif

uint8_t app_gimbal_armored_cmd_rx(Armored_gimbal_cmd_t *out)
{
    if (!out) {
        return 0U;
    }
    uint8_t data[8];
    const uint32_t irq_state = __get_PRIMASK();
    __disable_irq();
    const uint8_t received = s_armored_cmd_received;
    memcpy(data, s_armored_cmd_frame, sizeof(data));
    __set_PRIMASK(irq_state);

    *out = (Armored_gimbal_cmd_t){0};
    if (!received) {
        return 0U;
    }
    /* 单独停云台时仍保留来源。整车停止优先于使能和运动模式。 */
    out->source = (Armored_cmd_source_t)data[6];
    if (out->source != ARMORED_CMD_SOURCE_STOP && data[0] && data[1] != ARMORED_GIMBAL_MODE_STOP) {
        out->enable = 1U;
        out->mode = (Armored_gimbal_mode_t)data[1];
        out->yaw_target = (int16_t)(data[2] | (data[3] << 8)) / 100.0f;
        out->pitch_target = (int16_t)(data[4] | (data[5] << 8)) / 100.0f;
    }
    return received;
}

/* 0x150 的两个目标均按百分之一单位量化，以小端序写入。 */
static uint8_t armored_encode_target(float target, uint8_t dst[2])
{
    if (!isfinite(target) || target < -327.68f || target > 327.67f) {
        return 1U;
    }                             //四舍五入
    const uint16_t raw = (uint16_t)lroundf(target * 100.0f);
    dst[0] = (uint8_t)raw;
    dst[1] = (uint8_t)(raw >> 8);
    return 0U;
}

uint8_t app_chassis_armored_gimbal_cmd_tx(const Armored_gimbal_cmd_t *cmd)
{
    if (cmd == NULL || cmd->enable > 1U ||
        (unsigned)cmd->source > ARMORED_CMD_SOURCE_PC ||
        (unsigned)cmd->mode > ARMORED_GIMBAL_MODE_RELATIVE_ANGLE) {
        return 1U;
    }

    uint8_t data[8] = {0};
    data[6] = (uint8_t)cmd->source;
    if (cmd->source != ARMORED_CMD_SOURCE_STOP && cmd->enable && cmd->mode != ARMORED_GIMBAL_MODE_STOP) {
        data[0] = cmd->enable;
        data[1] = (uint8_t)cmd->mode;
        if (armored_encode_target(cmd->yaw_target, &data[2]) ||
            armored_encode_target(cmd->pitch_target, &data[4])) {
            return 1U;
        }
    }
    return bsp_can_tx(&hcan1, ARMORED_CAN_ID_GIMBAL_CMD, data);
}

uint8_t app_gimbal_armored_feedback_tx(const Armored_gimbal_feedback_t *feedback)
{
    if (feedback == NULL) {return 1U;}

    uint8_t data[8] = {0};

    if (feedback->yaw_ready) {
        const float angle = feedback->yaw_relative_deg;
        const float speed = feedback->yaw_relative_dps;

        if (!isfinite(angle) || !isfinite(speed) ||angle < -327.68f || angle > 327.67f ||
            speed < -3276.8f || speed > 3276.7f) {return 1U;}

        const uint16_t angle_raw =(uint16_t)lroundf(angle * 100.0f);

        const uint16_t speed_raw =(uint16_t)lroundf(speed * 10.0f);

        data[0] = (uint8_t)angle_raw;
        data[1] = (uint8_t)(angle_raw >> 8);

        data[2] = (uint8_t)speed_raw;
        data[3] = (uint8_t)(speed_raw >> 8);
    }

    data[4] = feedback->yaw_ready ? 1U : 0U;
    data[5] = feedback->imu_ready ? 1U : 0U;

    return bsp_can_tx(&hcan1,ARMORED_CAN_ID_GIMBAL_FEEDBACK,data);
}

static uint8_t s_armored_feedback_frame[8];
static volatile uint8_t s_armored_feedback_received;

#if CURRENT_BOARD == BOARD_CHASSIS
static void on_armored_feedback(uint32_t id, uint8_t *data, uint8_t len)
{
    if (id != ARMORED_CAN_ID_GIMBAL_FEEDBACK || !data || len != 8U ||
        data[4] > 1U || data[5] > 1U) {
        return;
        }
    memcpy(s_armored_feedback_frame, data, 8U);
    s_armored_feedback_received = 1U;
}
#endif

/* 三种机构命令各自保存最近一帧，浮点换算在读取时完成。 */
typedef struct {
    uint8_t data[8];
    uint8_t received;
    uint32_t last_rx_tick;
} armored_cmd_cache_t;

/* 0x154 每 20 ms 发送一次，超时清除辅助机构命令。 */
#define ARMORED_AUX_CMD_TIMEOUT_MS 60U

static armored_cmd_cache_t s_extension_rx;
static armored_cmd_cache_t s_lift_rx;
static armored_cmd_cache_t s_aux_rx;

static uint16_t armored_read_u16(const uint8_t *p)
{
    return (uint16_t)(p[0] | (p[1] << 8));
}

static void armored_write_u16(uint8_t *p, uint16_t value)
{
    p[0] = (uint8_t)value;
    p[1] = (uint8_t)(value >> 8);
}

static bool armored_pulse_valid(uint16_t pulse)
{
    return pulse >= 500U && pulse <= 1500U;
}

#if CURRENT_BOARD == BOARD_GIMBAL
static void on_armored_mechanism_cmd(uint32_t id, uint8_t *data, uint8_t len)
{
    if (!data || len != 8U) {
        return;
    }
    armored_cmd_cache_t *cache;
    switch (id) {
    case ARMORED_CAN_ID_EXTENSION_CMD:
    case ARMORED_CAN_ID_LIFT_CMD:
        if (data[0] > ARMORED_GANTRY_MODE_POSITION) {
            return;
        }
        if (id == ARMORED_CAN_ID_EXTENSION_CMD && data[0] == ARMORED_GANTRY_MODE_POSITION &&
            (int16_t)armored_read_u16(data + 2) <= 0) {
            return;
        }
        cache = id == ARMORED_CAN_ID_EXTENSION_CMD ? &s_extension_rx : &s_lift_rx;
        break;
    case ARMORED_CAN_ID_AUX_CMD:
        if (data[0] > 1U || data[6] > 1U || data[7] > 1U) return;
        if (data[0] && (!armored_pulse_valid(armored_read_u16(data + 2)) ||
                        !armored_pulse_valid(armored_read_u16(data + 4)))) {
            return;
        }
        cache = &s_aux_rx;
        break;
    default:
        return;
    }
    memcpy(cache->data, data, sizeof(cache->data));
    cache->last_rx_tick = HAL_GetTick();
    cache->received = 1U;
}
#endif

static uint8_t armored_read_snapshot(const armored_cmd_cache_t *cache, uint8_t data[8],
                                     uint32_t timeout_ms)
{
    const uint32_t irq_state = __get_PRIMASK();
    __disable_irq();
    memcpy(data, cache->data, sizeof(cache->data));
    const uint8_t received = cache->received;
    const uint32_t last_rx_tick = cache->last_rx_tick;
    __set_PRIMASK(irq_state);
    return received && (timeout_ms == 0U || HAL_GetTick() - last_rx_tick < timeout_ms);
}

static uint8_t armored_gantry_tx(uint32_t id, Armored_gantry_mode_t mode,
                                 float rpm, int32_t count)
{
    uint8_t data[8] = {0};
    if ((unsigned)mode > ARMORED_GANTRY_MODE_POSITION ||
        !isfinite(rpm) || rpm < -3276.8f || rpm > 3276.7f) {
        return 1U;
    }
    const int16_t raw = (int16_t)lroundf(rpm * 10.0f);
    if (id == ARMORED_CAN_ID_EXTENSION_CMD && mode == ARMORED_GANTRY_MODE_POSITION && raw <= 0) {
        return 1U;
    }
    data[0] = (uint8_t)mode;
    armored_write_u16(data + 2, (uint16_t)raw);
    armored_write_u16(data + 4, (uint16_t)count);
    armored_write_u16(data + 6, (uint16_t)((uint32_t)count >> 16));
    return bsp_can_tx(&hcan1, id, data);
}

uint8_t app_chassis_armored_extension_cmd_tx(const Armored_extension_cmd_t *cmd)
{
    if (!cmd) {
        return 1U;
    }
    const bool position = cmd->mode == ARMORED_GANTRY_MODE_POSITION;
    const float rpm = position ? cmd->max_speed_rpm :
                      (cmd->mode == ARMORED_GANTRY_MODE_RATE ? cmd->speed_rpm : 0.0f);
    return armored_gantry_tx(ARMORED_CAN_ID_EXTENSION_CMD, cmd->mode, rpm,
                             position ? cmd->target_count : 0);
}

uint8_t app_chassis_armored_lift_cmd_tx(const Armored_lift_cmd_t *cmd)
{
    if (!cmd) {return 1U;}
    return armored_gantry_tx(ARMORED_CAN_ID_LIFT_CMD, cmd->mode,
                             cmd->mode == ARMORED_GANTRY_MODE_RATE ? cmd->speed_rpm : 0.0f,
                             cmd->mode == ARMORED_GANTRY_MODE_POSITION ? cmd->target_count : 0);
}

static int32_t armored_read_count(const uint8_t data[8])
{
    return (int32_t)(armored_read_u16(data + 4) | ((uint32_t)armored_read_u16(data + 6) << 16));
}

uint8_t app_gimbal_armored_extension_cmd_rx(Armored_extension_cmd_t *out)
{
    if (!out) {
        return 0U;
    }
    *out = (Armored_extension_cmd_t){0};
    uint8_t data[8];
    if (!armored_read_snapshot(&s_extension_rx, data, 0U)) {
        return 0U;
    }
    out->mode = (Armored_gantry_mode_t)data[0];
    const float rpm = (int16_t)armored_read_u16(data + 2) / 10.0f;
    if (out->mode == ARMORED_GANTRY_MODE_RATE) {
        out->speed_rpm = rpm;
    } else if (out->mode == ARMORED_GANTRY_MODE_POSITION) {
        out->max_speed_rpm = rpm;
        out->target_count = armored_read_count(data);
    }
    return 1U;
}

uint8_t app_gimbal_armored_lift_cmd_rx(Armored_lift_cmd_t *out)
{
    if (!out) {
        return 0U;
    }
    *out = (Armored_lift_cmd_t){0};
    uint8_t data[8];
    if (!armored_read_snapshot(&s_lift_rx, data, 0U)) {
        return 0U;
    }
    out->mode = (Armored_gantry_mode_t)data[0];
    if (out->mode == ARMORED_GANTRY_MODE_RATE) {
        out->speed_rpm = (int16_t)armored_read_u16(data + 2) / 10.0f;
    } else if (out->mode == ARMORED_GANTRY_MODE_POSITION) {
        out->target_count = armored_read_count(data);
    }
    return 1U;
}

uint8_t app_chassis_armored_aux_cmd_tx(const Armored_aux_cmd_t *cmd)
{
    if (!cmd || cmd->servo_enable > 1U || cmd->feeder_enable > 1U || cmd->friction_enable > 1U) {
        return 1U;
    }
    uint8_t data[8] = {0};
    if (cmd->servo_enable) {
        if (!armored_pulse_valid(cmd->pulse1_us) || !armored_pulse_valid(cmd->pulse2_us)) {
            return 1U;
        }
        data[0] = 1U;
        armored_write_u16(data + 2, cmd->pulse1_us);
        armored_write_u16(data + 4, cmd->pulse2_us);
    }
    data[6] = cmd->feeder_enable;
    data[7] = cmd->friction_enable;
    return bsp_can_tx(&hcan1, ARMORED_CAN_ID_AUX_CMD, data);
}

uint8_t app_gimbal_armored_aux_cmd_rx(Armored_aux_cmd_t *out)
{
    if (!out) {
        return 0U;
    }
    *out = (Armored_aux_cmd_t){0};
    uint8_t data[8];
    if (!armored_read_snapshot(&s_aux_rx, data, ARMORED_AUX_CMD_TIMEOUT_MS)) {
        return 0U;
    }
    out->feeder_enable = data[6];
    out->friction_enable = data[7];
    if (data[0]) {
        out->servo_enable = 1U;
        out->pulse1_us = armored_read_u16(data + 2);
        out->pulse2_us = armored_read_u16(data + 4);
    }
    return 1U;
}

static void on_armored_pc_cmd(uint32_t id, uint8_t *data, uint8_t len);

void app_armored_comm_init(void)
{
    /* CAN1 已启动，清空缓存和注册回调期间避免接收中断写入。 */
    const uint32_t irq_state = __get_PRIMASK();
    __disable_irq();
    /* 两块板各自接收同一帧，使用各自的缓存和更新标志。 */
    app_armored_pc_cmd_clear();
    bsp_can_rx_reg(&hcan1, ARMORED_CAN_ID_PC_CMD, on_armored_pc_cmd);
#if CURRENT_BOARD == BOARD_CHASSIS
    s_armored_feedback_received = 0U;
    memset(s_armored_feedback_frame, 0, sizeof(s_armored_feedback_frame));
    bsp_can_rx_reg(&hcan1, ARMORED_CAN_ID_GIMBAL_FEEDBACK, on_armored_feedback);
#elif CURRENT_BOARD == BOARD_GIMBAL
    s_armored_cmd_received = 0U;
    memset(s_armored_cmd_frame, 0, sizeof(s_armored_cmd_frame));
    bsp_can_rx_reg(&hcan1, ARMORED_CAN_ID_GIMBAL_CMD, on_armored_cmd);
    s_extension_rx = (armored_cmd_cache_t){0};
    s_lift_rx = (armored_cmd_cache_t){0};
    s_aux_rx = (armored_cmd_cache_t){0};
    bsp_can_rx_reg(&hcan1, ARMORED_CAN_ID_EXTENSION_CMD, on_armored_mechanism_cmd);
    bsp_can_rx_reg(&hcan1, ARMORED_CAN_ID_LIFT_CMD, on_armored_mechanism_cmd);
    bsp_can_rx_reg(&hcan1, ARMORED_CAN_ID_AUX_CMD, on_armored_mechanism_cmd);
#endif
    __set_PRIMASK(irq_state);
}

uint8_t app_chassis_armored_gimbal_feedback_rx(Armored_gimbal_feedback_t *out)
{
    if (!out) {
        return 0U;
    }
    uint8_t data[8];
    const uint32_t irq_state = __get_PRIMASK();
    __disable_irq();
    const uint8_t received = s_armored_feedback_received;
    memcpy(data, s_armored_feedback_frame, sizeof(data));
    __set_PRIMASK(irq_state);

    *out = (Armored_gimbal_feedback_t){0};
    if (received) {
        out->yaw_ready = data[4];
        out->imu_ready = data[5];
        if (out->yaw_ready) {
            out->yaw_relative_deg = (int16_t)(data[0] | (data[1] << 8)) / 100.0f;
            out->yaw_relative_dps = (int16_t)(data[2] | (data[3] << 8)) / 10.0f;
        }
    }
    return received;
}

/** 小电脑命令接收缓存 */
typedef struct {
    uint8_t data[8];             // CAN 原始数据
    uint8_t updated;             // 新帧更新标志
    uint8_t received;            // 是否收到过有效帧
    uint32_t last_rx_tick_ms;    // 最近一次有效接收时间
} armored_pc_rx_cache_t;

static armored_pc_rx_cache_t s_pc_rx;

static void on_armored_pc_cmd(uint32_t id, uint8_t *data, uint8_t len)
{
    if (id != ARMORED_CAN_ID_PC_CMD || !data || len != sizeof(s_pc_rx.data)) {
        return;
    }
    memcpy(s_pc_rx.data, data, sizeof(s_pc_rx.data));
    s_pc_rx.last_rx_tick_ms = bsp_tim_get_tick_ms();
    s_pc_rx.received = 1U;
    s_pc_rx.updated = 1U;
}

uint8_t app_armored_pc_cmd_take(Armored_pc_cmd_t *out)
{
    if (!out) {return 0U;}

    /* 复制和清除标志必须在同一临界区内，避免漏掉下一帧。 */
    uint8_t data[8];
    const uint32_t irq_state = __get_PRIMASK();
    __disable_irq();
    const uint8_t updated = s_pc_rx.updated;
    if (updated) {
        memcpy(data, s_pc_rx.data, sizeof(data));
        s_pc_rx.updated = 0U;
    }
    __set_PRIMASK(irq_state);
    if (!updated) {
        return 0U;
    }

    out->yaw_delta_rad = (int16_t)armored_read_u16(data) / 1000.0f;
    out->pitch_delta_rad = (int16_t)armored_read_u16(data + 2) / 1000.0f;
    out->chassis_wz = (int16_t)armored_read_u16(data + 4) / 1000.0f;
    return 1U;
}

float app_armored_pc_chassis_wz(uint32_t timeout_ms)
{
    const uint32_t irq_state = __get_PRIMASK();
    __disable_irq();
    if (s_pc_rx.received &&
        (uint32_t)(bsp_tim_get_tick_ms() - s_pc_rx.last_rx_tick_ms) >= timeout_ms) {
        s_pc_rx.received = 0U;
    }
    const int16_t wz_mrad_s = s_pc_rx.received ? (int16_t)armored_read_u16(s_pc_rx.data + 4) : 0;
    __set_PRIMASK(irq_state);
    return wz_mrad_s / 1000.0f;
}

void app_armored_pc_cmd_clear(void)
{
    const uint32_t irq_state = __get_PRIMASK();
    __disable_irq();
    s_pc_rx = (armored_pc_rx_cache_t){0};
    __set_PRIMASK(irq_state);
}

uint8_t app_gimbal_armored_pc_attitude_tx(const Armored_pc_attitude_t *attitude)
{
    if (!attitude) {return 1U;}
    uint8_t data[8] = {0};
    data[7] = attitude->sequence;
    /* 无效时仍发周期帧，避免接收端沿用旧姿态。 */
    if (attitude->valid && isfinite(attitude->yaw_rad) && isfinite(attitude->pitch_rad) &&
        isfinite(attitude->roll_rad) && fabsf(attitude->yaw_rad) <= 3.142f &&
        fabsf(attitude->pitch_rad) <= 1.571f && fabsf(attitude->roll_rad) <= 3.142f) {
        armored_write_u16(data,     (uint16_t)lroundf(attitude->yaw_rad * 1000.0f));
        armored_write_u16(data + 2, (uint16_t)lroundf(attitude->pitch_rad * 1000.0f));
        armored_write_u16(data + 4, (uint16_t)lroundf(attitude->roll_rad * 1000.0f));
        data[6] = 1U;
    }
    return bsp_can_tx(&hcan1, ARMORED_CAN_ID_PC_ATTITUDE, data);
}

uint8_t app_gimbal_armored_pc_feedback_tx(const Armored_pc_feedback_t *feedback)
{
    if (!feedback || !isfinite(feedback->yaw_rad) || !isfinite(feedback->pitch_rad)) {
        return 1U;
    }

    /* 沿用云端 STM32 的小端单精度浮点格式。 */
    uint8_t data[8];
    memcpy(data, &feedback->yaw_rad, 4U);
    memcpy(data + 4, &feedback->pitch_rad, 4U);
    return bsp_can_tx(&hcan1, ARMORED_CAN_ID_PC_FEEDBACK, data);
}

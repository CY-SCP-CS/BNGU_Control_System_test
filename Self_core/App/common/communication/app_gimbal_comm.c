/**
 * @file    app_gimbal_comm.c
 * @brief   云台CAN通信协议实现
 * @note    0x120 在 200Hz 调度中转发到 0x111 给底盘
 *          CAN RX 回调在中断上下文执行, 只做数据拷贝不调用复杂逻辑
 */
#include "app_gimbal_comm.h"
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
static uint32_t s_rx_order;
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

static void record_pose(uint8_t update)
{
    const uint8_t other = (update & APP_GIMBAL_INC_MASK) ? APP_GIMBAL_ABS_MASK : APP_GIMBAL_INC_MASK;
    if (s_updated_mask & other) s_rx.pose_mixed = 1U;
    s_rx.pose_tick_ms = bsp_tim_get_tick_ms();
    s_rx.pose_order = ++s_rx_order;
    s_rx.pose_seen |= update;
    s_updated_mask = (uint8_t)((s_updated_mask & ~APP_GIMBAL_POSE_MASK) | update);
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
    record_pose(APP_GIMBAL_COMM_UPDATE_SPEED_NO_SHOOT);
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
    record_pose(APP_GIMBAL_COMM_UPDATE_ANGLE_NO_SHOOT);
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
    record_pose(APP_GIMBAL_COMM_UPDATE_SPEED_SHOOT);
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
    record_pose(APP_GIMBAL_COMM_UPDATE_ANGLE_SHOOT);
}

static void on_shoot_cmd(uint32_t std_id, uint8_t *data, uint8_t len)
{
    (void)std_id;
    /* 协议规定 DLC=4 */
    if (!data || len < 4) {
        return;
    }
    s_rx.shoot.shoot_switch = data[0];
    s_rx.shoot.retreat      = data[1];
    s_rx.shoot_tick_ms = bsp_tim_get_tick_ms();
    s_rx.shoot_order = ++s_rx_order;
    s_updated_mask |= APP_GIMBAL_COMM_UPDATE_SHOOT;
}

// ─── 公有接口 ─────────────────────────────────────

void app_gimbal_comm_init(void)
{
    memset(&s_rx, 0, sizeof(s_rx));
    s_rx_order = 0U;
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
    s_rx.pose_mixed = 0U;
    s_rx.pose_seen = 0U;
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

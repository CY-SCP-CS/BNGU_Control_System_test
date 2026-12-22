
#include "navigation_ctrl.h"
#include "App/common/communication/app_chassis_comm.h"
#include "App/Navigation/chassis.h"
#include "Drv/Drv_imu/drv_imu.h"
#include "Drv/Drv_dbus/drv_dbus.h"
#include "Drv/Drv_game_controller/drv_game_controller.h"
#include "Lib/Lib_math/lib_math.h"
#include "Config/navigation/navigation_cfg.h"
#include <math.h>

#define NAV_GAME_CONTROLLER_DEADZONE 0.1f
#define NAV_GAME_CONTROLLER_TIMEOUT_MS 100U

typedef enum {
    DBUS_CTRL,
    GAME_CTRLER_CTRL,
    RECEIVE_CAN1_CTRL,
}navigation_ctrl_mode_t; //控制模式‘

typedef enum {
    NAV_FRAME_BODY = 0, // 车体坐标系
    NAV_FRAME_WORLD,    // 世界坐标系
} navigation_frame_t;

typedef struct {
    float vx;  // 向前速度，m/s
    float vy;  // 向左速度，m/s
    float wz;  // 逆时针角速度，rad/s
} navigation_speed_cmd_t;

typedef struct {
    navigation_frame_t frame;
    navigation_speed_cmd_t speed_cmd;
    navigation_ctrl_mode_t mode;
}navigation_state_t; //导航车状态机

//功能选择状态机
typedef enum {
    NAV_FUNC_STOP = 0,
    NAV_REMOTE_CONTROL,        // 遥控控制
    NAV_FUNC_TURN,   // 当前转向+直行流程
    NAV_FUNC_STRAIGHT_5M,   // 直行 5 m
    NAV_FUNC_UTURN_CURVE,   // 贝塞尔曲线掉头
    NAV_FUNC_ROLL
} navigation_func_t;

static navigation_func_t s_active_func = NAV_REMOTE_CONTROL;

typedef enum {
    NAV_STRAIGHT_INIT = 0,
    NAV_STRAIGHT_ACCEL,
    NAV_STRAIGHT_CRUISE,
    NAV_STRAIGHT_DECEL,
    NAV_STRAIGHT_FINISHED,
} navigation_straight_state_t;

typedef struct {
    navigation_straight_state_t state;
    float target_yaw_rad;
    float distance_m;
    float accel_elapsed_s;
    float vx_cmd;
    uint16_t stable_cycles;
} navigation_straight_ctrl_t;

static navigation_straight_ctrl_t s_straight_ctrl = {
    .state = NAV_STRAIGHT_ACCEL
};

typedef enum {
    NAV_UTURN_INIT = 0,
    NAV_UTURN_RUNNING,
    NAV_UTURN_FINISHED,
    NAV_UTURN_FAULT
} navigation_uturn_state_t;

typedef struct {
    navigation_uturn_state_t state;
    float start_yaw_rad;
    float path_u;
    float traveled_m;
    float total_length_m;
    float accel_elapsed_s;
    uint16_t stable_cycles;
} navigation_uturn_ctrl_t;

static navigation_uturn_ctrl_t s_uturn_ctrl = {
    .state = NAV_UTURN_INIT
};

static drv_imu_t *imu;
static float s_imu_elapsed_s;
static uint8_t s_imu_ready; // 已完成至少一次有效姿态
static app_chassis_comm_rx_t rx_command;
static const drv_dbus_data_t *dbus;
static navigation_state_t navigation_state;
lib_pid_t start_yaw_pid;
lib_pid_t distance_pid;
static uint8_t s_start_turn_finished;

//提前加
#define NAV_START_YAW_CTRL_DT_S        0.005f
#define NAV_START_YAW_MAX_WZ_RAD_S     1.5f
#define NAV_START_YAW_STOP_ERROR_DEG   1.0f
#define NAV_START_YAW_STOP_SPEED_RAD_S 0.05f
float yaw_error = 0.0f;
float wz =0;
uint8_t action_started = 0U;
static navigation_auto_state_t s_auto_state = NAV_AUTO_TURN;
static uint8_t s_action_index = 0U;
static float s_turn_angles_deg[2] = {90.0f,-90.0f};
static float s_move_distances_m[2] = {5.4f,5};

#define NAV_STRAIGHT_TARGET_M          5.0f
#define NAV_STRAIGHT_MAX_VX_M_S        1
#define NAV_STRAIGHT_ACCEL_TIME_S      1.5f
#define NAV_STRAIGHT_DECEL_M_S2        1
#define NAV_STRAIGHT_BRAKE_MARGIN_M    1
#define NAV_STRAIGHT_STOP_ERROR_M      0.02f
#define NAV_STRAIGHT_STOP_SPEED_M_S    0.05f

/* Right U-turn cubic Bezier: P0(0,0), P1(7.01,0), P2(7.01,-2), P3(0,-2). */
#define NAV_UTURN_DT_S                 0.005f
#define NAV_UTURN_CONTROL_X_M          7.51
#define NAV_UTURN_LATERAL_M           (-2.0f)
#define NAV_UTURN_MAX_VX_M_S           1.0f
#define NAV_UTURN_ACCEL_TIME_S         1.5f
#define NAV_UTURN_DECEL_M_S2           0.8f
#define NAV_UTURN_MAX_WZ_RAD_S         1
#define NAV_UTURN_WZ_FF_RATIO          0.75f
#define NAV_UTURN_STOP_ERROR_M         0.03f
#define NAV_UTURN_STOP_SPEED_M_S       0.05f
#define NAV_UTURN_STABLE_CYCLES        15U
#define NAV_UTURN_LENGTH_SAMPLES       100U

#define NAV_ROLL_RAMP_DISTANCE_M       0.5f

void navigation_ctrl_init(drv_imu_t *imu_instance)
{
    imu = imu_instance;
    dbus = NULL;
    rx_command = (app_chassis_comm_rx_t){0};
    s_imu_elapsed_s = 0.0f;
    s_imu_ready = 0U;

    if (!imu) {return;}

    drv_imu_set_mounting(imu,0,0,0);
    drv_imu_set_euler_mode(imu,DRV_IMU_EULER_ZYX);
    chassis_init();
    drv_dbus_port_init();
    (void)drv_game_controller_uart_init(&huart1);

    navigation_state.frame = NAV_FRAME_BODY;
    navigation_state.speed_cmd = (navigation_speed_cmd_t){0};
    navigation_state.mode = DBUS_CTRL;

    lib_pid_init(&start_yaw_pid,
                 4.0f, 0.0f, 0,
                 0.0f, 0.0f,
                 0.0f, 0.0f,
                 -1.5f,
                  1.5f,
                 0.0f);
    lib_pid_init(&distance_pid,
             5.0f, 0.0f, 0.5,
             0.0f, 0.0f,
             0.0f, 0.0f,
             -2,
              2,
             0.0f);
}

static float navigation_dbus_channel_map(uint16_t channel, float max_value)
{
    if (!isfinite(max_value) || max_value < 0.0f) {return 0.0f;}

    float value = ((float)channel - DRV_DBUS_CHANNEL_CENTER) / DRV_DBUS_CHANNEL_RANGE;
    return lib_clamp(value, -1.0f, 1.0f) * max_value;
}

/* 驱动已校验摇杆范围 [-1, 1]，沿用原手柄的反向映射，死区外不重缩放。 */
static float navigation_game_controller_map(float value)
{
    return fabsf(value) <= NAV_GAME_CONTROLLER_DEADZONE ? 0.0f : -6.0f * value;
}

/** 将毫米转换为米；同样适用于将 mm/s 转换为 m/s。 */
static float navigation_mm_to_m(float value_mm)
{
    return value_mm * 0.001f;
}

/** 每 1 ms 调用；累计经过时间，仅在取得新采样时更新姿态及欧拉角。 */
static void navigation_ahrs_update(float dt)
{
    if (!imu || !isfinite(dt) || dt <= 0.0f || dt > 0.1f) {
        return;
    }

    s_imu_elapsed_s = fminf(s_imu_elapsed_s + dt, 0.1f);
    uint8_t has_new_snapshot = drv_imu_port_snapshot_update(imu);
    drv_imu_port_async_start();

    if (has_new_snapshot) {
        drv_imu_data_convert(imu);
        drv_imu_update(imu, s_imu_elapsed_s);
        drv_imu_quat_to_euler(imu);
        s_imu_elapsed_s = 0.0f;

        s_imu_ready = isfinite(imu->euler.roll)
               && isfinite(imu->euler.pitch)&& isfinite(imu->euler.yaw);
    }
}

static void navigation_read_dbus_data(void)
{
    dbus = drv_dbus_port_get_data();
}

static void navigation_mode_choose(void)
{
    if (!dbus) {
        navigation_state.speed_cmd = (navigation_speed_cmd_t){0};
        chassis_stop();
        return;
    }

    switch (dbus->rc.s1) {
        case 3:
            navigation_state.mode = DBUS_CTRL; break;
        case 1:
            navigation_state.mode = GAME_CTRLER_CTRL; break;
        case 2:
            navigation_state.mode = RECEIVE_CAN1_CTRL; break;
        default:
             break;
    }

    if (dbus->rc.s1 == 1 || dbus->rc.s1 == 3) {
        switch (dbus->rc.s2) {
        case 3:
            navigation_state.frame = NAV_FRAME_BODY; break;
        case 1:
            navigation_state.frame = NAV_FRAME_WORLD; break;
        default:
            break;
        }
    }

}

static void navigation_set_speed_cmd(void)
{
    navigation_read_dbus_data();
    /* 在导航车的 5 ms 遥控周期内消费串口数据，切档时不积压旧帧。 */
    (void)drv_game_controller_uart_process();
    if (!dbus) {
        navigation_state.speed_cmd = (navigation_speed_cmd_t){0};
        chassis_stop();
        return;
    }

    navigation_mode_choose();
    switch (navigation_state.mode) {
        case DBUS_CTRL:
            navigation_state.speed_cmd.vx =  navigation_dbus_channel_map(dbus->rc.ch[3],6);
            navigation_state.speed_cmd.vy =  -navigation_dbus_channel_map(dbus->rc.ch[2],6);
            navigation_state.speed_cmd.wz =  -navigation_dbus_channel_map(dbus->rc.ch[0],6);
        if (navigation_state.frame == NAV_FRAME_BODY) {
            chassis_ctrl_body(navigation_state.speed_cmd.vx,
                navigation_state.speed_cmd.vy,navigation_state.speed_cmd.wz);}
        else if (navigation_state.frame == NAV_FRAME_WORLD) {
            if (!imu || !s_imu_ready || !drv_imu_port_is_online(20U)) {
                navigation_state.speed_cmd = (navigation_speed_cmd_t){0};
                chassis_stop();
                return;
            }
            chassis_ctrl_world(navigation_state.speed_cmd.vx,
                navigation_state.speed_cmd.vy,navigation_state.speed_cmd.wz,imu->euler.yaw);}
            break;

        case GAME_CTRLER_CTRL: {
            drv_game_controller_buttons_t game_ctrler;
            if (!drv_game_controller_uart_read(&game_ctrler, NAV_GAME_CONTROLLER_TIMEOUT_MS)) {
                navigation_state.speed_cmd = (navigation_speed_cmd_t){0};
                chassis_stop();
                return;
            }
            navigation_state.speed_cmd.vx = navigation_game_controller_map(game_ctrler.ly);
            navigation_state.speed_cmd.vy = navigation_game_controller_map(game_ctrler.lx);
            navigation_state.speed_cmd.wz = navigation_game_controller_map(game_ctrler.rx);
            const navigation_speed_cmd_t cmd = navigation_state.speed_cmd;
            if (navigation_state.frame == NAV_FRAME_BODY) {
                chassis_ctrl_body(cmd.vx, cmd.vy, cmd.wz);
            } else if (navigation_state.frame == NAV_FRAME_WORLD &&
                       imu && s_imu_ready && drv_imu_port_is_online(20U)) {
                chassis_ctrl_world(cmd.vx, cmd.vy, cmd.wz, imu->euler.yaw);
            } else {
                navigation_state.speed_cmd = (navigation_speed_cmd_t){0};
                chassis_stop();
            }
            break;
        }

        case RECEIVE_CAN1_CTRL:
        navigation_state.frame = NAV_FRAME_BODY;
        app_chassis_comm_read_rx(&rx_command);
        navigation_state.speed_cmd.vx =  navigation_mm_to_m(rx_command.speed.vx);
        navigation_state.speed_cmd.vy =  navigation_mm_to_m(rx_command.speed.vy);
        navigation_state.speed_cmd.wz =  rx_command.speed.vz * 0.001f;
        chassis_ctrl_body(navigation_state.speed_cmd.vx,
                navigation_state.speed_cmd.vy,navigation_state.speed_cmd.wz);
    }

}

/**
 * @brief 沿车体 x 轴按轮速积分移动指定距离。
 * @param target_distance_m 目标距离，单位 m；正值前进，负值后退。
 * @return 1 表示稳定到达目标，0 表示仍在运动。
 * @note 必须每 5 ms 调用一次；本函数用于单次启动运动。
 */
uint8_t Distance_control(float target_distance_m)
{
    extern NAV_M3508_wheel_drive NAV_MOTOR_DRIVE_FL;
    extern NAV_M3508_wheel_drive NAV_MOTOR_DRIVE_RL;
    extern NAV_M3508_wheel_drive NAV_MOTOR_DRIVE_FR;
    extern NAV_M3508_wheel_drive NAV_MOTOR_DRIVE_RR;

    static float distance_m = 0.0f;
    static uint16_t stable_cycles = 0U;
	  static float startup_elapsed_s = 0.0f;

		if (!action_started) {
			distance_m = 0.0f;
			stable_cycles = 0U;
			action_started = 1U;
			startup_elapsed_s = 0.0f;
		}

    const float omega_fl = lib_rpm_to_rad_s(
        (float)NAV_MOTOR_DRIVE_FL.motor_data.speed);
    const float omega_rl = lib_rpm_to_rad_s(
        (float)NAV_MOTOR_DRIVE_RL.motor_data.speed);
    const float omega_fr = lib_rpm_to_rad_s(
        (float)NAV_MOTOR_DRIVE_FR.motor_data.speed);
    const float omega_rr = lib_rpm_to_rad_s(
        (float)NAV_MOTOR_DRIVE_RR.motor_data.speed);

    /* 四轮正解前向速度；轮半径由 mm 转成 m。 */
    const float current_vx =
        (NAV_MOTOR_DRIVE_WHEEL_RADIUS * 0.001f)
        * (omega_fl + omega_rl - omega_fr - omega_rr)
        / (4.0f * 0.70710678118f * DRV_MOTOR_M3508_REDUCTION);

    distance_m += current_vx * 0.005;
    const float distance_error = target_distance_m - distance_m;

    if (fabsf(distance_error) < 0.1) {
        if (stable_cycles < 15)
            ++stable_cycles;
    } else stable_cycles = 0U;

    if (stable_cycles > 10) {
        chassis_ctrl_body(0.0f, 0.0f, 0.0f);
        action_started = 0U;
        stable_cycles = 0U;
        return 1U;
    }
    const float vx_cmd = lib_pid_pos_calc(&distance_pid, target_distance_m,
        distance_m,0.0f, 0.0f,current_vx,0.005);

    const float startup_time_s = 1.0f;
		const float cruise_limit_mps = 0.3f;

		startup_elapsed_s += NAV_CHASSIS_CTRL_DT_S;
		const float u = lib_clamp(startup_elapsed_s / startup_time_s, 0.0f, 1.0f);
		const float speed_limit = cruise_limit_mps * u * u * (3.0f - 2.0f * u);

// 距离 PID 给得更慢时，仍按距离 PID 的速度走
		const float vx_ref = lib_clamp(vx_cmd, -speed_limit, speed_limit);

		chassis_ctrl_body(vx_ref, 0.0f, 0.0f);
    return 0U;
}
uint8_t Start_control(float desired_yaw)
{
    static uint16_t stable_cycles = 0U;
    static float target_yaw_rad = 0.0f;
    const float current_yaw = lib_deg_to_rad(imu->euler.yaw);

    if (!action_started) {
        target_yaw_rad = lib_rad_norm(current_yaw - lib_deg_to_rad(desired_yaw));
        stable_cycles = 0U;
        action_started = 1U;
    }
    drv_imu_real_t body_gyro = {0};
    drv_imu_get_body_gyro(imu, &body_gyro);

		yaw_error = lib_get_shortest_path(target_yaw_rad, current_yaw);

    wz = lib_pid_pos_calc(&start_yaw_pid, yaw_error,
    0.0f, 0.0f, 0.0f,body_gyro.z, NAV_START_YAW_CTRL_DT_S);

	  if (fabsf(yaw_error) < lib_deg_to_rad(1.8) && fabsf(body_gyro.z) < 0.5 ){
        if (stable_cycles < 20)
            ++stable_cycles;
	  }
	  else stable_cycles = 0U;
      if(stable_cycles > 15) {
          chassis_ctrl_body(0.0f, 0.0f, 0.0f);
          action_started = 0U;
          stable_cycles = 0U;
          return 1U;
      }
      chassis_ctrl_body(0.0f, 0.0f, wz);
      return 0U;
}

static void navigation_auto_control(void)
{
    switch (s_auto_state) {
    case NAV_AUTO_TURN:
        if (Start_control(
                s_turn_angles_deg[s_action_index])) {
            s_auto_state = NAV_AUTO_MOVE;}
        break;
    case NAV_AUTO_MOVE:
        if (Distance_control(s_move_distances_m[s_action_index])) {
            ++s_action_index;
            if (s_action_index >= 2) s_auto_state = NAV_AUTO_FINISHED;
            else s_auto_state = NAV_AUTO_TURN;
        }
        break;
    case NAV_AUTO_FINISHED:
    default:
        chassis_stop();
        break;
    }
}


/** @brief 锁存当前航向，S 形加速并减速直行 5 m；每 5 ms 调用一次。 */
static void navigation_straight_5m_control(void)
{
    extern NAV_M3508_wheel_drive NAV_MOTOR_DRIVE_FL;
    extern NAV_M3508_wheel_drive NAV_MOTOR_DRIVE_RL;
    extern NAV_M3508_wheel_drive NAV_MOTOR_DRIVE_FR;
    extern NAV_M3508_wheel_drive NAV_MOTOR_DRIVE_RR;


    const float omega_fl = lib_rpm_to_rad_s(
        (float)NAV_MOTOR_DRIVE_FL.motor_data.speed);
    const float omega_rl = lib_rpm_to_rad_s(
        (float)NAV_MOTOR_DRIVE_RL.motor_data.speed);
    const float omega_fr = lib_rpm_to_rad_s(
        (float)NAV_MOTOR_DRIVE_FR.motor_data.speed);
    const float omega_rr = lib_rpm_to_rad_s(
        (float)NAV_MOTOR_DRIVE_RR.motor_data.speed);
    const float current_vx =
        (NAV_MOTOR_DRIVE_WHEEL_RADIUS * 0.001f)
        * (omega_fl + omega_rl - omega_fr - omega_rr)
        / (4.0f * 0.70710678118f * DRV_MOTOR_M3508_REDUCTION);

    s_straight_ctrl.distance_m += current_vx * 0.005f;
    const float remaining_m =5 - s_straight_ctrl.distance_m;
    //计算减速时距离
    const float brake_distance_m =current_vx * current_vx / (2.0f * NAV_STRAIGHT_DECEL_M_S2);

    if (s_straight_ctrl.state != NAV_STRAIGHT_DECEL
        && remaining_m <= brake_distance_m + NAV_STRAIGHT_BRAKE_MARGIN_M) {
        s_straight_ctrl.state = NAV_STRAIGHT_DECEL;
    }

    switch (s_straight_ctrl.state) {
    case NAV_STRAIGHT_ACCEL: {
        s_straight_ctrl.accel_elapsed_s += 0.005;
        float progress = s_straight_ctrl.accel_elapsed_s / NAV_STRAIGHT_ACCEL_TIME_S;
        progress = lib_clamp(progress, 0.0f, 1.0f);
        const float smooth = progress * progress * progress* (10.0f + progress * (-15.0f + 6.0f * progress));
        s_straight_ctrl.vx_cmd = NAV_STRAIGHT_MAX_VX_M_S * smooth;
        if (progress >= 1.0f) {
            s_straight_ctrl.state = NAV_STRAIGHT_CRUISE;
        }
        break;
    }

    case NAV_STRAIGHT_CRUISE:
        s_straight_ctrl.vx_cmd = NAV_STRAIGHT_MAX_VX_M_S;
        break;

    case NAV_STRAIGHT_DECEL: {
        float vx_distance = lib_pid_pos_calc(
            &distance_pid,NAV_STRAIGHT_TARGET_M,s_straight_ctrl.distance_m,
            0.0f,0.0f,current_vx,0.005);
        vx_distance = lib_clamp(vx_distance, 0.0f, NAV_STRAIGHT_MAX_VX_M_S);

        const float vx_brake_limit = remaining_m > 0.0f? sqrtf(2.0f * NAV_STRAIGHT_DECEL_M_S2 * remaining_m): 0.0f;
        s_straight_ctrl.vx_cmd = fminf(vx_distance, vx_brake_limit);

        if (remaining_m <= 0.02&& fabsf(current_vx) <= 0.05) {
            if (s_straight_ctrl.stable_cycles < 20) {
                ++s_straight_ctrl.stable_cycles;
            }
        } else {
            s_straight_ctrl.stable_cycles = 0U;
        }

        if (s_straight_ctrl.stable_cycles >= 15) {
            s_straight_ctrl.state = NAV_STRAIGHT_FINISHED;
            chassis_stop();
            return;
        }
        break;
    }
    default:
        chassis_stop();
        return;
    }

    drv_imu_real_t body_gyro = {0};
    drv_imu_get_body_gyro(imu, &body_gyro);

    const float current_yaw_rad = lib_deg_to_rad(imu->euler.yaw);
    const float straight_yaw_error = lib_get_shortest_path(s_straight_ctrl.target_yaw_rad, current_yaw_rad);
    const float wz_cmd = lib_pid_pos_calc(&start_yaw_pid,straight_yaw_error,0.0f,
        0.0f,0.0f,body_gyro.z,0.005f);

    chassis_ctrl_body(s_straight_ctrl.vx_cmd, 0.0f, wz_cmd);
}

/**
 * @brief 沿三次贝塞尔曲线连续完成右侧掉头。
 * @note 起终点横向相距 2 m，标志物位于中点前方 5 m，中心轨迹留约 0.25 m。
 *       本函数每 5 ms 调用一次，同时输出前进速度 vx 和旋转速度 wz。
 */
static void navigation_uturn_curve_control(void)
{
    extern NAV_M3508_wheel_drive NAV_MOTOR_DRIVE_FL;
    extern NAV_M3508_wheel_drive NAV_MOTOR_DRIVE_RL;
    extern NAV_M3508_wheel_drive NAV_MOTOR_DRIVE_FR;
    extern NAV_M3508_wheel_drive NAV_MOTOR_DRIVE_RR;


    if (s_uturn_ctrl.state == NAV_UTURN_INIT) {
        s_uturn_ctrl.start_yaw_rad = lib_deg_to_rad(imu->euler.yaw);
        s_uturn_ctrl.path_u = 0.0f;
        s_uturn_ctrl.traveled_m = 0.0f;
        s_uturn_ctrl.accel_elapsed_s = 0.0f;
        s_uturn_ctrl.stable_cycles = 0U;
        s_uturn_ctrl.total_length_m = 0.0f;

        float last_x = 0.0f;
        float last_y = 0.0f;
        for (uint16_t i = 1U; i <= NAV_UTURN_LENGTH_SAMPLES; ++i) {
            const float u = (float)i / (float)NAV_UTURN_LENGTH_SAMPLES;
            const float x = 3.0f * NAV_UTURN_CONTROL_X_M * u * (1.0f - u);
            const float y = NAV_UTURN_LATERAL_M * u * u * (3.0f - 2.0f * u);
            const float dx = x - last_x;
            const float dy = y - last_y;
            s_uturn_ctrl.total_length_m += sqrtf(dx * dx + dy * dy);
            last_x = x;
            last_y = y;
        }
        s_uturn_ctrl.state = NAV_UTURN_RUNNING;
        chassis_stop();
        return;
    }

    const float omega_fl = lib_rpm_to_rad_s(
        (float)NAV_MOTOR_DRIVE_FL.motor_data.speed);
    const float omega_rl = lib_rpm_to_rad_s(
        (float)NAV_MOTOR_DRIVE_RL.motor_data.speed);
    const float omega_fr = lib_rpm_to_rad_s(
        (float)NAV_MOTOR_DRIVE_FR.motor_data.speed);
    const float omega_rr = lib_rpm_to_rad_s(
        (float)NAV_MOTOR_DRIVE_RR.motor_data.speed);
    const float current_vx =(NAV_MOTOR_DRIVE_WHEEL_RADIUS * 0.001f)*
        (omega_fl + omega_rl - omega_fr - omega_rr)/ (4.0f * 0.70710678118f * DRV_MOTOR_M3508_REDUCTION);
    const float forward_vx = fmaxf(current_vx, 0.0f);

    const float old_u = s_uturn_ctrl.path_u;
    const float old_dx_du =3.0f * NAV_UTURN_CONTROL_X_M * (1.0f - 2.0f * old_u);
    const float old_dy_du =6.0f * NAV_UTURN_LATERAL_M * old_u * (1.0f - old_u);
    //整体移动距离计算
    const float old_ds_du = sqrtf(old_dx_du * old_dx_du + old_dy_du * old_dy_du);
    if (old_ds_du > 1.0e-5f)
        //整体路程u加了多少
        s_uturn_ctrl.path_u +=forward_vx * 0.005f / old_ds_du;

    s_uturn_ctrl.path_u = lib_clamp(s_uturn_ctrl.path_u, 0.0f, 1.0f);
    s_uturn_ctrl.traveled_m += forward_vx * NAV_UTURN_DT_S;

    const float u = s_uturn_ctrl.path_u;
    const float dx_du =3.0f * NAV_UTURN_CONTROL_X_M * (1.0f - 2.0f * u);
    const float dy_du =6.0f * NAV_UTURN_LATERAL_M * u * (1.0f - u);
    const float d2x_du2 = -6.0f * NAV_UTURN_CONTROL_X_M;
    const float d2y_du2 = 6.0f * NAV_UTURN_LATERAL_M * (1.0f - 2.0f * u);
    //切线长度
    const float tangent_norm_sq = dx_du * dx_du + dy_du * dy_du;
    const float tangent_norm = sqrtf(tangent_norm_sq);
    //曲率计算，用于计算角速度
    const float curvature = tangent_norm_sq > 1.0e-6f? (dx_du * d2y_du2 - dy_du * d2x_du2)
          / (tangent_norm_sq * tangent_norm): 0.0f;

    //初始加速度进程设置
    s_uturn_ctrl.accel_elapsed_s += 0.005f;
    float accel_progress = s_uturn_ctrl.accel_elapsed_s / NAV_UTURN_ACCEL_TIME_S;
    accel_progress = lib_clamp(accel_progress, 0.0f, 1.0f);
    //速度曲线计算公式
    const float accel_smooth = accel_progress * accel_progress * accel_progress
        * (10.0f + accel_progress * (-15.0f + 6.0f * accel_progress));
    const float vx_accel_limit = NAV_UTURN_MAX_VX_M_S * accel_smooth;

    //距离PID计算和
    const float remaining_m = fmaxf(s_uturn_ctrl.total_length_m - s_uturn_ctrl.traveled_m, 0.0f);
    float vx_distance = lib_pid_pos_calc(&distance_pid,s_uturn_ctrl.total_length_m,s_uturn_ctrl.traveled_m,
        0.0f,0.0f,current_vx,0.005);
    //加速度和速度最大值，限幅
    vx_distance = lib_clamp(vx_distance, 0.0f, NAV_UTURN_MAX_VX_M_S);
    //最后为0设置的速度上限
    const float vx_brake_limit = sqrtf(2.0f * NAV_UTURN_DECEL_M_S2 * remaining_m);

    //在曲率很大的请况下适当减速
    const float abs_curvature = fabsf(curvature);
    float vx_curve_limit;
    if (abs_curvature > 1.0e-4f) {
        vx_curve_limit = NAV_UTURN_MAX_WZ_RAD_S* NAV_UTURN_WZ_FF_RATIO/ abs_curvature;
    } else {
        vx_curve_limit = NAV_UTURN_MAX_VX_M_S;
    }
    const float vx_cmd = fminf(vx_accel_limit,fminf(vx_distance, fminf(vx_brake_limit, vx_curve_limit)));

    //yaw角度积分
    const float path_yaw_rad = lib_rad_norm(s_uturn_ctrl.start_yaw_rad + atan2f(dy_du, dx_du));
    const float current_yaw_rad = lib_deg_to_rad(imu->euler.yaw);
    const float path_yaw_error = lib_get_shortest_path(path_yaw_rad, current_yaw_rad);

    drv_imu_real_t body_gyro = {0};
    drv_imu_get_body_gyro(imu, &body_gyro);
    const float wz_feedback = lib_pid_pos_calc(&start_yaw_pid,path_yaw_error,0.0f,
        0.0f,0.0f,body_gyro.z,0.005f);
    const float wz_feedforward = vx_cmd * curvature;
    const float wz_cmd = lib_clamp(wz_feedforward + wz_feedback,-NAV_UTURN_MAX_WZ_RAD_S,NAV_UTURN_MAX_WZ_RAD_S);

    if (remaining_m <= 0.03&& s_uturn_ctrl.path_u >= 0.999f&& fabsf(current_vx) <= 0.05) {
        if (s_uturn_ctrl.stable_cycles < 20)
            ++s_uturn_ctrl.stable_cycles;
    } else {
        s_uturn_ctrl.stable_cycles = 0U;
    }
    if (s_uturn_ctrl.stable_cycles >= 15) {
        s_uturn_ctrl.state = NAV_UTURN_FINISHED;
        chassis_stop();
        return;
    }
    chassis_ctrl_body(vx_cmd, 0.0f, wz_cmd);
}
/*
 * 纯轮速估算位置和朝向，执行指定次数的往返运动。
 *
 * target_wz：
 *     自转目标角速度，单位 rad/s，逆时针为正。
 *
 * target_vx：
 *     启动时车头方向的平移速度分量，单位 m/s。
 *
 * target_vy：
 *     启动时车体左方向的平移速度分量，单位 m/s。
 *
 * target_distance_m：
 *     往返两端的目标距离，单位 m。
 *
 * target_rounds：
 *     要完成的往返次数。
 *
 * 返回值：
 *     0：正在运动
 *     1：已完成并发出停止命令
 */
static uint8_t navigation_roll_control(
    float target_wz,
    float target_vx,
    float target_vy,
    float target_distance_m,
    uint8_t target_rounds)
{
    extern NAV_M3508_wheel_drive NAV_MOTOR_DRIVE_FL;
    extern NAV_M3508_wheel_drive NAV_MOTOR_DRIVE_RL;
    extern NAV_M3508_wheel_drive NAV_MOTOR_DRIVE_FR;
    extern NAV_M3508_wheel_drive NAV_MOTOR_DRIVE_RR;

    static uint8_t initialized = 0U;
    static uint8_t move_to_end = 1U;
    static uint8_t round_count = 0U;
    static uint8_t finished = 0U;

    static float wheel_yaw_rad = 0.0f;
    static float line_angle_rad = 0.0f;

    static float position_m = 0.0f;
    static float lateral_m = 0.0f;
    static float accel_speed_limit = 0.0f;

    const float dt = NAV_CHASSIS_CTRL_DT_S;

    /*
     * vx、vy 合成最大平移速度。
     */
    const float max_speed = sqrtf(
        target_vx * target_vx
        + target_vy * target_vy
    );

    /*
     * 第一次调用时建立固定路线方向。
     */
    if (!initialized) {
        wheel_yaw_rad = 0.0f;

        /*
         * 平移方向相对于启动时车头方向。
         *
         * vx > 0，vy = 0：启动时车头正前方
         * vx = 0，vy > 0：启动时车体左方
         * vx = 0，vy < 0：启动时车体右方
         */
        line_angle_rad = atan2f(target_vy, target_vx);

        position_m = 0.0f;
        lateral_m = 0.0f;
        accel_speed_limit = 0.0f;

        move_to_end = 1U;
        round_count = 0U;
        finished = 0U;

        initialized = 1U;
    }

    /*
     * 完成指定次数后保持停止。
     */
    if (finished) {
        chassis_stop();
        return 1U;
    }

    /*
     * 读取四个电机的实际反馈转速。
     * rpm 转换为电机转子 rad/s。
     */
    const float omega_fl = lib_rpm_to_rad_s(
        (float)NAV_MOTOR_DRIVE_FL.motor_data.speed);

    const float omega_rl = lib_rpm_to_rad_s(
        (float)NAV_MOTOR_DRIVE_RL.motor_data.speed);

    const float omega_fr = lib_rpm_to_rad_s(
        (float)NAV_MOTOR_DRIVE_FR.motor_data.speed);

    const float omega_rr = lib_rpm_to_rad_s(
        (float)NAV_MOTOR_DRIVE_RR.motor_data.speed);

    /*
     * 轮半径和旋转系数由 mm 转为 m。
     */
    const float radius_m =
        NAV_MOTOR_DRIVE_WHEEL_RADIUS * 0.001f;

    const float rotation_coeff_m =
        NAV_CHASSIS_ROTATION_COEFF_MM * 0.001f;

    const float factor =
        radius_m /
        (4.0f * 0.70710678f * DRV_MOTOR_M3508_REDUCTION);

    /*
     * 四轮正解，计算车体坐标系下的实际速度。
     */
    const float vx_body =
        factor * (omega_fl + omega_rl - omega_fr - omega_rr);

    const float vy_body =
        factor * (-omega_fl + omega_rl - omega_fr + omega_rr);

    const float wz_body =
        factor * (-omega_fl - omega_rl - omega_fr - omega_rr)
        / rotation_coeff_m;

    wheel_yaw_rad += wz_body * dt;
    wheel_yaw_rad = lib_rad_norm(wheel_yaw_rad);

    /*
     * 当前车头与固定路线方向之间的角度。
     */
    const float relative_yaw =
        lib_get_shortest_path(wheel_yaw_rad, line_angle_rad);

    const float line_speed =
        vx_body * cosf(relative_yaw)
        - vy_body * sinf(relative_yaw);

    const float lateral_speed =
        vx_body * sinf(relative_yaw)
        + vy_body * cosf(relative_yaw);
    position_m += line_speed * dt;
    lateral_m += lateral_speed * dt;
    float target_position_m;

    if (move_to_end) {
        target_position_m = target_distance_m;
    } else {
        target_position_m = 0.0f;
    }

    const float position_error =
        target_position_m - position_m;
    if (fabsf(position_error) < 0.05f &&
        fabsf(line_speed) < 0.10f) {

        if (move_to_end) {
            /* 到达远端，开始返回 */
            move_to_end = 0U;
            target_position_m = 0.0f;
        } else {
            /* 返回起点，完成一个来回 */
            round_count++;

            if (round_count >= target_rounds) {
                finished = 1U;

                chassis_stop();
                return 1U;
            }

            /* 开始下一次往返 */
            move_to_end = 1U;
            target_position_m = target_distance_m;
        }
        accel_speed_limit = 0.0f;
    }

    /* 按 v² = 2as 计算起步加速度和距终点的减速限速。 */
    const float accel_m_s2 = max_speed * max_speed / (2.0f * NAV_ROLL_RAMP_DISTANCE_M);
    accel_speed_limit = fminf(max_speed, accel_speed_limit + accel_m_s2 * dt);

    const float remaining_m = target_position_m - position_m;
    const float brake_speed_limit = sqrtf(2.0f * accel_m_s2 * fabsf(remaining_m));
    const float line_v_ref = copysignf(fminf(accel_speed_limit, brake_speed_limit), remaining_m);
    const float lateral_v_ref = lib_clamp(
        -1.0f * lateral_m,
        -0.3f,
         0.3f
    );
    const float vx_world =
        line_v_ref * cosf(line_angle_rad)
        - lateral_v_ref * sinf(line_angle_rad);

    const float vy_world = line_v_ref * sinf(line_angle_rad)+ lateral_v_ref * cosf(line_angle_rad);
    const float wheel_yaw_deg =wheel_yaw_rad * 180.0f / 3.1415926f;
    chassis_ctrl_world(
        vx_world,
        vy_world,
        target_wz,
        wheel_yaw_deg
    );

    return 0U;
}
void navigation_ctrl_1khz(uint8_t count)
{
    navigation_ahrs_update(0.001f);
    if (count % 5 == 0) {

        switch (s_active_func) {
        case NAV_REMOTE_CONTROL:
            navigation_set_speed_cmd();
            break;

        case NAV_FUNC_TURN:
            navigation_auto_control();
            break;

        case NAV_FUNC_STRAIGHT_5M:
            navigation_straight_5m_control();
            break;

        case NAV_FUNC_UTURN_CURVE:
            navigation_uturn_curve_control();
            break;
        case NAV_FUNC_ROLL:
            navigation_roll_control(0, 1, 0.0f, 5.0f, 5U);
            break;

        case NAV_FUNC_STOP:
        default:
            chassis_stop();
            break;
        }
//单独直行控制
//        navigation_auto_control();
//遥控器控制
//			        if (!s_start_turn_finished) {
//								Start_control(45.0f);
//							}
//							else {
//  2QW234								Distance_control(0.5f);
//           navigation_set_speed_cmd();
//    }
    }
}


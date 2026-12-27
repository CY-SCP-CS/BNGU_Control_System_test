/* Hardware and unrelated actuators for the chassis control-loop tests. */
#include "App/Armored/chassis/app_Armored_joint.h"
#include "App/Armored/chassis/app_Armored_mecanum.h"
#include "App/Armored/chassis/app_Armored_super_cap.h"
#include "App/Navigation/chassis.h"
#include "Drv/Drv_dbus/drv_dbus.h"
#include "Drv/Drv_game_controller/drv_game_controller.h"
#include "Drv/Drv_imu/drv_imu.h"
#include "Drv/Drv_vofa/drv_vofa.h"

UART_HandleTypeDef huart1;
NAV_M3508_wheel_drive NAV_MOTOR_DRIVE_FL, NAV_MOTOR_DRIVE_RL, NAV_MOTOR_DRIVE_FR, NAV_MOTOR_DRIVE_RR;
M3508_wheel_drive MOTOR_DRIVE_FL, MOTOR_DRIVE_RL, MOTOR_DRIVE_FR, MOTOR_DRIVE_RR;
dm_joint_motor joint_FL, joint_RL, joint_FR, joint_RR;
armored_power_meter_sample_t s_power_meter1;
drv_super_cap_t s_super_cap;

void drv_dbus_port_init(void) {}
uint8_t drv_game_controller_uart_init(UART_HandleTypeDef *port) { return port == &huart1; }
uint8_t drv_imu_set_mounting(drv_imu_t *imu, float roll, float pitch, float yaw)
{
    (void)imu; (void)roll; (void)pitch; (void)yaw;
    return 1U;
}
void drv_imu_set_euler_mode(drv_imu_t *imu, drv_imu_euler_mode_t mode) { (void)imu; (void)mode; }
uint8_t drv_imu_port_snapshot_update(drv_imu_t *imu) { return imu != NULL; }
uint8_t drv_imu_port_async_start(void) { return 1U; }
void drv_imu_data_convert(drv_imu_t *imu) { (void)imu; }
void drv_imu_update(drv_imu_t *imu, float dt) { (void)imu; (void)dt; }
void drv_imu_quat_to_euler(drv_imu_t *imu) { (void)imu; }
void drv_imu_get_body_gyro(const drv_imu_t *imu, drv_imu_real_t *out) { (void)imu; (void)out; }

void chassis_init(void) {}
void mecnum_init(void) {}
uint8_t mecanum_feedback_is_fresh(void) { return 1U; }
void app_armored_super_cap_init(void) {}
void app_armored_super_cap_update_control(uint8_t fresh, uint8_t bench) { (void)fresh; (void)bench; }
void app_armored_super_cap_tx_step(void) {}
drv_vofa_status_t drv_vofa_port_send(const float data[DRV_VOFA_CHANNEL_COUNT])
{
    (void)data;
    return DRV_VOFA_OK;
}

void joint_motor_init(void) {}
uint8_t joint_motor_is_enabled(void) { return 0U; }
uint8_t joint_motor_height_is_busy(void) { return 0U; }
float joint_motor_get_height(void) { return 0.0f; }
uint8_t joint_motor_MIT_is_busy(void) { return 0U; }
uint8_t joint_motor_MIT_mode_enter(void) { return 0U; }
uint8_t joint_motor_zero_torque_ctrl(uint8_t count) { (void)count; return 1U; }
uint8_t joint_motor_height_move_request(joint_motor_smooth_mask_t mask, float dt)
{
    (void)mask; (void)dt;
    return 0U;
}
uint8_t joint_motor_MIT_move_request(joint_motor_id_t id, float dt)
{
    (void)id; (void)dt;
    return 0U;
}
uint8_t joint_motor_MIT_mode_ctrl(uint8_t count, joint_motor_id_t id, float fl, float rl, float fr, float rr)
{
    (void)count; (void)id; (void)fl; (void)rl; (void)fr; (void)rr;
    return 0U;
}
uint8_t joint_motor_vmc_mode_ctrl(uint8_t count, float pitch, float roll, float h, float p, float r, float g)
{
    (void)count; (void)pitch; (void)roll; (void)h; (void)p; (void)r; (void)g;
    return 0U;
}

void lib_pid_init(lib_pid_t *pid, float kp, float ki, float kd, float kg, float ky,
                  float max_g, float max_y, float min_out, float max_out, float max_iout)
{
    (void)pid; (void)kp; (void)ki; (void)kd; (void)kg; (void)ky;
    (void)max_g; (void)max_y; (void)min_out; (void)max_out; (void)max_iout;
}
float lib_pid_pos_calc(lib_pid_t *pid, float target, float measure, float g, float y, float speed, float dt)
{
    (void)pid; (void)target; (void)measure; (void)g; (void)y; (void)speed; (void)dt;
    return 0.0f;
}

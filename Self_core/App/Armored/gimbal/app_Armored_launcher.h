#ifndef APP_ARMORED_LAUNCHER_H
#define APP_ARMORED_LAUNCHER_H

#include <stdint.h>

typedef enum {
    FEEDER_STOP = 0,  // 取消动作，零电流
    FEEDER_READY,     // 使能保持，运动中不会中断当前动作
    FEEDER_STEP       // 就绪后请求一次正向 60° 分度
} feeder_mode_t;

/* 角度、角速度均以拨盘输出轴为准。电流为 C620 原始指令。 */
typedef struct {
    float position_kp;
    float speed_kp;
    float speed_ki;
    float speed_max_iout;
    float max_speed;           // rad/s
    float max_acceleration;    // rad/s²
    float max_current;
    float position_tolerance;  // rad
    float speed_tolerance;     // rad/s  误差允许范围
    float test_speed_rad_s;    // 风车输出轴目标角速度，rad/s，零值停止
    int16_t windmill_current_limit;  // 风车 C620 原始电流幅值上限
} feeder_param_t;

typedef struct {
    float actual_angle;
    float target_angle;
    float angle_error;
    float actual_speed;
    float target_speed;
    int16_t feedback_current;
    int16_t output_current;
    uint8_t state;            // 0 STOP，1 HOLD，2 MOVING，3 WINDMILL
    uint8_t in_position;
} feeder_monitor_t;

/* 两轮共用参数，速度单位为电机转子 rad/s，电流为 C620 原始指令。 */
typedef struct {
    float speed_kp;
    float speed_ki;
    float speed_max_iout;
    float max_current;
    float max_speed;
    float left_target_speed_rad_s;   // 0x207，带符号转子 rad/s
    float right_target_speed_rad_s;  // 0x208，带符号转子 rad/s
} friction_param_t;

typedef struct {
    float actual_speed;
    float target_speed;        // 限幅后的有符号目标转速
    int16_t feedback_current;
    int16_t output_current;
} friction_monitor_t;

typedef struct {
    struct {
        feeder_param_t param;
        feeder_monitor_t monitor;
    } feeder;
    struct {
        friction_param_t param;
        friction_monitor_t left_monitor;
        friction_monitor_t right_monitor;
    } friction;
} launcher_debug_t;

extern volatile launcher_debug_t launcher_debug;

void launcher_init(void);
/* 每 4 ms 计算并缓存三路电流。STEP 长按不重复，完成后需重新给 READY。
 * 加速轮正值左正右负，零值撤销两轮电流。 */
void launcher_ctrl(feeder_mode_t feeder_mode, float friction_speed_rad_s);
/* 每 4 ms 更新 0x205 风车及 0x207、0x208 小风车的速度 PI。 */
void launcher_windmill_ctrl(uint8_t main_enabled, uint8_t small_enabled);
/* 由上层单独调度，发送缓存的 CAN2 0x1FF 电流帧。 */
void launcher_frame_send_currents(void);

#endif

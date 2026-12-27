//
// Created by 33140 on 2026/11/23.
//

#ifndef BNGU_CONTROL_SYSTEM_APP_ARMORED_SUPER_CAP_H
#define BNGU_CONTROL_SYSTEM_APP_ARMORED_SUPER_CAP_H

#include <stdint.h>
#include "Drv/Drv_power_measure/drv_power_measure.h"
#include "Drv/Drv_super_cap/drv_super_cap.h"

/** 单个轮电机的功率模型系数。 */
typedef struct {
    float a; // max(0, I * omega) 项的系数
    float b; // I^2 项的系数
    float c; // omega^2 项的系数
} armored_wheel_power_coeffs_t;

typedef struct {
    drv_power_data_t data;
    uint32_t rx_us;
    uint8_t has_feedback;
} armored_power_meter_sample_t;

extern const armored_wheel_power_coeffs_t armored_wheel_power_coeffs[4]; // FL、RL、FR、RR
extern const float armored_wheel_power_idle_w; // 四个电调合计的静态输入功率，W
extern armored_power_meter_sample_t s_power_meter1;
extern drv_super_cap_t s_super_cap; //超电返回的信息

/** 初始化超电状态，并注册 CAN2 的超电和功率计反馈回调。 */
void app_armored_super_cap_init(void);

/** 更新下一帧 0x213 控制帧的使能状态和功率限额（每部有100ms检测）。
 *  @param wheel_feedback_ok 四轮反馈均有效且未超时为 1，否则为 0。
 *  @param bench_mode 无裁判台架测试开关，0 表示关闭，1 表示开启。
 *  @note 裁判在线时按裁判状态处理。裁判离线且开启台架测试时使用 50 W 测试限额。
 */
void app_armored_super_cap_update_control(uint8_t wheel_feedback_ok,
                                         uint8_t bench_mode);

/** 周期处理超电控制帧发送。CAN2 上成功提交的 0x213 帧间隔至少为 100 ms。 */
void app_armored_super_cap_tx_step(void);

/** 估算四轮电调合计的输入功率（W）。
 *  @param current_a 四轮带方向的转矩电流（A），顺序 FL、RL、FR、RR。
 *  @param rotor_speed_rad_s 四轮电机的转子角速度（rad/s），顺序及符号约定同电流。
 *  @return 估算功率。传入空指针或非有限输入时返回 NAN。
 */
float app_armored_wheel_power_estimate(const float current_a[4],
                                       const float rotor_speed_rad_s[4]);

/** 按当前功率预算计算四轮统一的电流缩放系数。
 *  @param current_a 四轮待发送的带方向转矩电流（A），顺序 FL、RL、FR、RR。
 *  @param rotor_speed_rad_s 四轮电机的转子角速度（rad/s），顺序及符号约定同电流。
 *  @param margin_w 从超电反馈的最大输出功率中扣除的余量（W）。
 *  @return 四轮电流的缩放系数。0 表示电流归零，1 表示保持原指令。
 */
float armored_wheel_power_limit_step(const float current_a[4],
                                    const float rotor_speed_rad_s[4],
                                    float margin_w);

/** 解析功率计的 CAN 反馈并更新缓存。
 *  @param std_id 功率计的标准 CAN ID，支持 0x212 和 0x321。
 *  @param data CAN 帧的数据区。
 *  @param len 数据区长度，单位为字节，必须为 8。
 *  @note 收到有效的 0x212 帧时，同时记录 TIM2 接收时间戳。
 */
void armored_power_meter_can_rx(uint32_t std_id, uint8_t *data, uint8_t len);

/**
 * @brief 临时测试控制函数
 */
void super_cap_ctrl_temp(void);
#endif // BNGU_CONTROL_SYSTEM_APP_ARMORED_SUPER_CAP_H

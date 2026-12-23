#ifndef DRV_SERVO_PORT_H
#define DRV_SERVO_PORT_H

#include <stdint.h>

/** TIM1 初始化完成后调用，启动两路 PWM，初始脉宽均为 500 μs。 */
void drv_servo_port_init(void);

/**
 * @brief 分别设置两路舵机的 PWM 脉宽。
 * @param pulse1_us TIM1_CH1（PE9）目标脉宽，单位 μs。
 * @param pulse2_us TIM1_CH2（PE11）目标脉宽，单位 μs。
 * @note 两路分别限幅到 500～1500 μs，传入 0 也会输出 500 μs。
 *       定时器持续输出，目标不变时无需重复调用。
 */
void drv_servo_port_set_pulse(uint16_t pulse1_us, uint16_t pulse2_us);

/**
 * @brief 兼容旧调用点的空接口。
 * @note 旧云台代码仍会调用此函数；当前实现不再根据遥控器更新脉宽。
 */
void drv_servo_port_start(void);

#endif

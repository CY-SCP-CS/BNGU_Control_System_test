#include "drv_servo_port.h"

#include "bsp_tim.h"
#include "tim.h"

#define SERVO_MIN_PULSE_US  500U
#define SERVO_MAX_PULSE_US  1500U

#define DRV_SERVO_P1_INITIAL_US   500U
#define DRV_SERVO_P2_INITIAL_US  800U

static uint16_t servo_clamp_pulse(uint16_t pulse_us)
{
    if (pulse_us < SERVO_MIN_PULSE_US) {
        return SERVO_MIN_PULSE_US;
    }
    if (pulse_us > SERVO_MAX_PULSE_US) {
        return SERVO_MAX_PULSE_US;
    }
    return pulse_us;
}

void drv_servo_port_init(void)
{
    drv_servo_port_set_pulse(DRV_SERVO_P1_INITIAL_US, DRV_SERVO_P2_INITIAL_US);
    bsp_tim_pwm_start(&htim1, TIM_CHANNEL_1);
    bsp_tim_pwm_start(&htim1, TIM_CHANNEL_2);
}

void drv_servo_port_set_pulse(uint16_t pulse1_us, uint16_t pulse2_us)
{
    /* TIM1 计数频率为 1 MHz，比较值直接使用微秒数。 */
    bsp_tim_pwm_set_compare(&htim1, TIM_CHANNEL_1, servo_clamp_pulse(pulse1_us));
    bsp_tim_pwm_set_compare(&htim1, TIM_CHANNEL_2, servo_clamp_pulse(pulse2_us));
}

void drv_servo_port_start(void)
{
    /* 保留旧接口，避免 framework 上现有云台代码编译失败。 */
}

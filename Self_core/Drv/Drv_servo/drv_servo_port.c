#include "drv_servo_port.h"

#include "bsp_tim.h"
#include "drv_dbus.h"
#include "tim.h"
void drv_servo_port_init(void)
{
    /* TIM1 counts at 1 MHz, so the compare value is in microseconds. */
    bsp_tim_pwm_set_compare(&htim1, TIM_CHANNEL_1, 500);
    bsp_tim_pwm_set_compare(&htim1, TIM_CHANNEL_2, 500);
    bsp_tim_pwm_start(&htim1, TIM_CHANNEL_1);
    bsp_tim_pwm_start(&htim1, TIM_CHANNEL_2);
}
void drv_servo_port_start(void)
{
    const drv_dbus_data_t *dbus = drv_dbus_port_get_data();
    if (dbus == NULL) {
        return;
    }
    if (dbus->rc.s2 == DRV_DBUS_SWITCH_DOWN) {
        bsp_tim_pwm_set_compare(&htim1, TIM_CHANNEL_1, 1500);
        bsp_tim_pwm_set_compare(&htim1, TIM_CHANNEL_2, 1500);
    }else if (dbus->rc.s2 == DRV_DBUS_SWITCH_MIDDLE) {
        bsp_tim_pwm_set_compare(&htim1, TIM_CHANNEL_1, 500);
        bsp_tim_pwm_set_compare(&htim1, TIM_CHANNEL_2, 500);
    }
}

/** @brief 主机回归测试用的计时与临界区替身。 */
#pragma once
#include <stdint.h>
uint32_t bsp_tim_get_tick_us(void);
extern uint32_t test_irq;
static inline uint32_t __get_PRIMASK(void) { return test_irq; }
static inline void __disable_irq(void) { test_irq = 1U; }
static inline void __set_PRIMASK(uint32_t state) { test_irq = state; }

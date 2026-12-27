#pragma once

#include <assert.h>
#include <stdbool.h>
#include <stdint.h>

#define __IO volatile
#define __STATIC_INLINE static inline
#define __PACKED __attribute__((packed))
#define __DMB() ((void)0)
#define OTG_FS_IRQn 67
extern uint32_t host_uid[3];
#define UID_BASE ((uintptr_t)host_uid)
extern uint32_t host_ipsr;
extern bool host_irq_enabled;
#define __get_IPSR() (host_ipsr)
#define NVIC_GetEnableIRQ(n) (assert((n) == OTG_FS_IRQn), host_irq_enabled)
#define NVIC_DisableIRQ(n) (assert((n) == OTG_FS_IRQn), host_irq_enabled = false)
#ifdef USB_TEST_IRQ_HOOK
/* BSP 独立测试可以在恢复 IRQ 的瞬间插入挂起或重连事件。 */
void host_irq_unlocked(void);
#define NVIC_EnableIRQ(n) (assert((n) == OTG_FS_IRQn), host_irq_enabled = true, host_irq_unlocked())
#else
#define NVIC_EnableIRQ(n) (assert((n) == OTG_FS_IRQn), host_irq_enabled = true)
#endif

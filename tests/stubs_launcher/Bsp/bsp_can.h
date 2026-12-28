#pragma once
#include <stdint.h>

typedef void (*bsp_can_rx_callback_t)(uint32_t, uint8_t *, uint8_t);
typedef struct { int unused; } CAN_HandleTypeDef;
extern CAN_HandleTypeDef hcan2;
void bsp_can_rx_reg(CAN_HandleTypeDef *, uint32_t, bsp_can_rx_callback_t);
uint8_t bsp_can_tx(CAN_HandleTypeDef *, uint32_t, uint8_t *);
static inline uint32_t __get_PRIMASK(void) { return 0; }
static inline void __disable_irq(void) {}
static inline void __set_PRIMASK(uint32_t mask) { (void)mask; }

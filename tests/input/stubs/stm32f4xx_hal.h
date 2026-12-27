#pragma once
#include <stdint.h>

typedef enum { HAL_OK, HAL_ERROR, HAL_BUSY, HAL_TIMEOUT } HAL_StatusTypeDef;
enum { HAL_UART_STATE_READY, HAL_UART_STATE_BUSY_RX };
enum { HAL_UART_ERROR_NONE, HAL_UART_ERROR_DMA };
enum {
    UART_FLAG_PE   = 1U << 0,
    UART_FLAG_FE   = 1U << 1,
    UART_FLAG_NE   = 1U << 2,
    UART_FLAG_ORE  = 1U << 3,
    UART_FLAG_IDLE = 1U << 4,
    UART_FLAG_RXNE = 1U << 5,
    UART_IT_IDLE   = 1U << 4
};

typedef struct {
    uint32_t SR;
    uint32_t CR1;
} USART_TypeDef;

typedef struct {
    USART_TypeDef *Instance;
    void *hdmarx;
    uint32_t RxState;
    uint32_t ErrorCode;
} UART_HandleTypeDef;

typedef int CAN_HandleTypeDef;
typedef int SPI_HandleTypeDef;
typedef int I2C_HandleTypeDef;
typedef int TIM_HandleTypeDef;
uint32_t HAL_GetTick(void);
#define __HAL_UART_DISABLE_IT(huart, it) ((huart)->Instance->CR1 &= ~(it))

uint32_t __get_PRIMASK(void);
void __disable_irq(void);
void __set_PRIMASK(uint32_t state);

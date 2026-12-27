#pragma once
#include "drv_dbus.h"
#include "bsp_uart.h"
#include "bsp_tim.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

/* 保留驱动真实的解码、帧长判断和中断回调，只模拟 UART/DMA 与系统时钟。 */
static USART_TypeDef usart;
static uint16_t remain;
UART_HandleTypeDef huart3 = { .Instance = &usart, .hdmarx = &remain };
static bsp_uart_rx_idle_callback_t idle;
static uint8_t *dma_buffer;
static uint16_t capacity;
static HAL_StatusTypeDef start_result, stop_result;
static uint32_t now_ms, primask;
static bool idle_on_restore;

uint32_t bsp_tim_get_tick_ms(void) { return now_ms; }
uint32_t __get_PRIMASK(void) { return primask; }
void __disable_irq(void) { primask = 1U; }
void __set_PRIMASK(uint32_t state)
{
    assert(primask == 1U);
    primask = state;
    if (idle_on_restore && !primask) {
        idle_on_restore = false;
        idle(&huart3);
    }
}

void bsp_uart_reg_rx_idle_callback(UART_HandleTypeDef *huart, bsp_uart_rx_idle_callback_t callback)
{
    assert(huart == &huart3);
    idle = callback;
}

void bsp_uart_clear_idle(UART_HandleTypeDef *huart)
{
    huart->Instance->SR = 0U; /* 与 STM32F4 一样，清 IDLE 也清错误标志。 */
}

void bsp_uart_enable_idle_it(UART_HandleTypeDef *huart)
{
    assert(idle);
    huart->Instance->CR1 |= UART_IT_IDLE;
}

HAL_StatusTypeDef bsp_uart_rx_dma(UART_HandleTypeDef *huart, uint8_t *data, uint16_t len)
{
    assert(huart == &huart3 && huart->hdmarx && huart->RxState == HAL_UART_STATE_READY);
    assert(len > DRV_DBUS_BUFFER_SIZE);
    if (start_result == HAL_OK) {
        huart->RxState = HAL_UART_STATE_BUSY_RX;
        huart->ErrorCode = HAL_UART_ERROR_NONE;
        dma_buffer = data;
        remain = capacity = len;
    }
    return start_result;
}

HAL_StatusTypeDef bsp_uart_stop_rx_dma(UART_HandleTypeDef *huart)
{
    assert(huart == &huart3 && !primask);
    if (stop_result == HAL_OK) {
        huart->RxState = HAL_UART_STATE_READY;
    }
    return stop_result;
}

uint16_t bsp_uart_get_rx_dma_remain(const UART_HandleTypeDef *huart)
{
    assert(huart->RxState == HAL_UART_STATE_READY);
    return remain;
}

static uint8_t frame[DRV_DBUS_BUFFER_SIZE];

/* 按协议位序打包，独立于驱动中按字节拆分的实现。 */
static void pack(const uint16_t axes[4], uint16_t wheel, uint8_t s1, uint8_t s2)
{
    memset(frame, 0, sizeof(frame));
    for (unsigned bit = 0; bit < 44U; ++bit) {
        frame[bit / 8] |= ((axes[bit / 11] >> (bit % 11)) & 1U) << (bit % 8);
    }
    frame[5] |= (s1 << 6) | (s2 << 4);
    frame[16] = (uint8_t)wheel;
    frame[17] = (uint8_t)(wheel >> 8);
}

static void receive(unsigned length)
{
    assert(usart.CR1 & UART_IT_IDLE);
    assert(huart3.RxState == HAL_UART_STATE_BUSY_RX);
    memcpy(dma_buffer, frame, length < sizeof(frame) ? length : sizeof(frame));
    remain = length < capacity ? capacity - length : 0;
    usart.SR |= UART_FLAG_IDLE;
    idle(&huart3);
}

/**
 * @file    yaw_experiment_uart.c
 * @brief   BSP 适配 — drv_vofa 的硬件端口挂接
 */
#include "app_sentry_yaw_uart.h"
#if SENTRY_YAW_ID_ENABLE || SENTRY_UART1_TX_TEST_ENABLE
#include "bsp_cfg.h"

// ─── Port: BSP 适配 ─────────────────────────────
#include "bsp_uart.h"
#include <string.h>

static drv_vofa_status_t yaw_experiment_pack(const float *data,uint8_t *frame)
{
    static const uint8_t tail[4]={0,0,0x80,0x7f};
    if(!data || !frame) return DRV_VOFA_ERR_ARGUMENT;
    memcpy(frame,data,YAW_EXPERIMENT_CHANNEL_COUNT*sizeof(float));
    memcpy(frame+YAW_EXPERIMENT_CHANNEL_COUNT*sizeof(float),tail,4);
    return DRV_VOFA_OK;
}
static uint8_t s_tx_frame[YAW_EXPERIMENT_FRAME_SIZE];
static volatile uint8_t s_tx_busy;
#if SENTRY_UART1_TX_TEST_ENABLE
static uint16_t s_test_divider;
#endif

#if SENTRY_YAW_ID_ENABLE
/* USART1_TX: DMA2 stream7/channel4 on STM32F407; normal firmware keeps IT TX. */
static DMA_HandleTypeDef s_vofa_tx_dma;
static uint8_t s_rx_byte;
static char s_rx_line[16];
static volatile uint8_t s_rx_length, s_rx_overflow;
static volatile uint8_t s_id_command;
static volatile uint8_t s_id_transport_ready;
static volatile uint8_t s_ping_pending;
volatile yaw_experiment_uart_debug_t yaw_experiment_uart_debug;

void DMA2_Stream7_IRQHandler(void) { HAL_DMA_IRQHandler(&s_vofa_tx_dma); }

/* Only a bounded ASCII parser runs here. Motor control and response TX remain
 * in the control tick, outside the receive callback. */
static void id_parse_byte(uint8_t byte)
{
    ++yaw_experiment_uart_debug.rx_bytes;
    yaw_experiment_uart_debug.last_rx_byte = byte;
    if (byte == '\n' || byte == '\r') {
        s_rx_line[s_rx_length] = '\0';
        uint8_t command = 0U;
        if (s_rx_length && !s_rx_overflow) {
            ++yaw_experiment_uart_debug.rx_lines;
            if (!strcmp(s_rx_line, "ID L")) command = 'L';
            else if (!strcmp(s_rx_line, "ID S")) command = 'S';
            else if (!strcmp(s_rx_line, "ID B")) command = 'B';
            else if (!strcmp(s_rx_line, "ID STOP")) command = 'X';
            else if (!strcmp(s_rx_line, "ID PING")) {
                ++yaw_experiment_uart_debug.pings;
                s_ping_pending = 1U;
            }
        }
        if (command) {
            ++yaw_experiment_uart_debug.commands;
            yaw_experiment_uart_debug.last_command = command;
        }
        /* STOP has priority until consumed, even if another line follows it. */
        if (command && s_id_command != 'X') s_id_command = command;
        s_rx_length = s_rx_overflow = 0U;
    } else if (s_rx_length < sizeof(s_rx_line)-1U) {
        s_rx_line[s_rx_length++] = (char)byte;
    } else s_rx_overflow = 1U;
}

static HAL_StatusTypeDef id_rx_arm(void)
{
    HAL_StatusTypeDef status = HAL_UART_Receive_IT(&huart1, &s_rx_byte, 1U);
    if (status != HAL_OK) {
        ++yaw_experiment_uart_debug.rx_arm_failures;
        s_id_command = 'X';
    }
    return status;
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart != &huart1 || !s_id_transport_ready || SENTRY_YAW_ID_AUTO_ENABLE) return;
    /* An error-path completion must reach HAL_UART_ErrorCallback before
     * rearming can clear ErrorCode; do not parse a damaged byte. */
    if (huart->ErrorCode != HAL_UART_ERROR_NONE) return;
    uint8_t byte = s_rx_byte;
    /* Rearm promptly before parsing; the next byte may already be arriving. */
    (void)id_rx_arm();
    id_parse_byte(byte);
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart != &huart1) return;
#if SENTRY_UART1_TX_TEST_ENABLE
    if (huart->gState == HAL_UART_STATE_READY) s_tx_busy = 0U;
    return;
#endif
    s_id_command = 'X';
    ++yaw_experiment_uart_debug.uart_errors;
    yaw_experiment_uart_debug.last_uart_error = huart->ErrorCode;
    s_rx_length = s_rx_overflow = 0U;
    if (huart->gState == HAL_UART_STATE_READY) s_tx_busy = 0U;
    if (!SENTRY_YAW_ID_AUTO_ENABLE && s_id_transport_ready && huart->RxState == HAL_UART_STATE_READY)
        (void)id_rx_arm();
}

uint8_t yaw_experiment_uart_take_id_command(void)
{
    if (!s_id_transport_ready) return 'X';
    uint32_t irq = __get_PRIMASK();
    __disable_irq();
    if (!SENTRY_YAW_ID_AUTO_ENABLE && huart1.RxState == HAL_UART_STATE_READY) {
        s_rx_length = s_rx_overflow = 0U;
        (void)id_rx_arm();
    }
    uint8_t command = s_id_command;
    s_id_command = 0U;
    __set_PRIMASK(irq);
    return command;
}
#endif

static void yaw_experiment_uart_tx_cplt(UART_HandleTypeDef *huart)
{
    if (huart == &huart1) {
        s_tx_busy = 0U;
    }
}

void yaw_experiment_uart_init(void)
{
    s_tx_busy = 0U;
    bsp_uart_reg_tx_cplt_callback(&huart1, yaw_experiment_uart_tx_cplt);
#if SENTRY_YAW_ID_ENABLE
    s_id_transport_ready = 0U;
    s_id_command = s_ping_pending = s_rx_length = s_rx_overflow = 0U;
    s_rx_byte = 0U;
    memset((void *)&yaw_experiment_uart_debug, 0, sizeof(yaw_experiment_uart_debug));
#endif
#if SENTRY_UART1_TX_TEST_ENABLE
    s_test_divider = 0U;
    return; /* Keep CubeMX baud; do not initialize ID DMA/RX in this mode. */
#endif
#if SENTRY_YAW_ID_ENABLE
    s_id_transport_ready = 0U;
#if !SENTRY_YAW_ID_RAW
    huart1.Init.BaudRate = 2000000U;
    if (HAL_UART_Init(&huart1) != HAL_OK) { s_id_command = 'X'; return; }
#endif
    __HAL_RCC_DMA2_CLK_ENABLE();
    s_vofa_tx_dma.Instance = DMA2_Stream7;
    s_vofa_tx_dma.Init.Channel = DMA_CHANNEL_4;
    s_vofa_tx_dma.Init.Direction = DMA_MEMORY_TO_PERIPH;
    s_vofa_tx_dma.Init.PeriphInc = DMA_PINC_DISABLE;
    s_vofa_tx_dma.Init.MemInc = DMA_MINC_ENABLE;
    s_vofa_tx_dma.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
    s_vofa_tx_dma.Init.MemDataAlignment = DMA_MDATAALIGN_BYTE;
    s_vofa_tx_dma.Init.Mode = DMA_NORMAL;
    s_vofa_tx_dma.Init.Priority = DMA_PRIORITY_LOW;
    s_vofa_tx_dma.Init.FIFOMode = DMA_FIFOMODE_DISABLE;
    if (HAL_DMA_Init(&s_vofa_tx_dma) != HAL_OK) { s_id_command = 'X'; return; }
    __HAL_LINKDMA(&huart1, hdmatx, s_vofa_tx_dma);
    HAL_NVIC_SetPriority(DMA2_Stream7_IRQn, 1U, 0U);
    HAL_NVIC_EnableIRQ(DMA2_Stream7_IRQn);
    s_id_transport_ready = 1U;
#if !SENTRY_YAW_ID_AUTO_ENABLE
    /* RX uses one-byte IT completion callbacks; the CubeMX RX DMA handle is
     * left unused. TX still uses DMA2_Stream7. */
    HAL_NVIC_SetPriority(USART1_IRQn, 0U, 0U);
    HAL_NVIC_SetPriority(TIM8_TRG_COM_TIM14_IRQn, 1U, 0U);
    HAL_NVIC_EnableIRQ(USART1_IRQn);
    if (id_rx_arm() != HAL_OK) s_id_transport_ready = 0U;
#endif
#endif
}

drv_vofa_status_t yaw_experiment_uart_send(const float data[YAW_EXPERIMENT_CHANNEL_COUNT])
{
#if SENTRY_UART1_TX_TEST_ENABLE
    (void)data;
    return DRV_VOFA_ERR_BUSY; /* Reserve UART1 exclusively for 00 11. */
#else
    drv_vofa_status_t pack_status;
    uint32_t irq_state;
#if SENTRY_YAW_ID_ENABLE
    if (!s_id_transport_ready) return DRV_VOFA_ERR_UART;
    if (s_ping_pending) return yaw_experiment_uart_send_raw((const uint8_t *)"ID PONG\r\n", 9U);
#endif

    irq_state = __get_PRIMASK();
    __disable_irq();
    if (s_tx_busy) {
        __set_PRIMASK(irq_state);
        return DRV_VOFA_ERR_BUSY;
    }
    /* 原子预留唯一的静态缓冲区，覆盖多执行上下文下的并发调用。 */
    s_tx_busy = 1U;
    __set_PRIMASK(irq_state);

    pack_status = yaw_experiment_pack(data, s_tx_frame);
    if (pack_status != DRV_VOFA_OK) {
        s_tx_busy = 0U;
        return pack_status;
    }

#if SENTRY_YAW_ID_ENABLE
    HAL_StatusTypeDef tx_result = HAL_UART_Transmit_DMA(&huart1, s_tx_frame, (uint16_t)sizeof(s_tx_frame));
#else
    HAL_StatusTypeDef tx_result = bsp_uart_tx(&huart1, s_tx_frame, (uint16_t)sizeof(s_tx_frame));
#endif
    if (tx_result != HAL_OK) {
        s_tx_busy = 0U;
        return DRV_VOFA_ERR_UART;
    }

    return DRV_VOFA_OK;
#endif
}

#if SENTRY_UART1_TX_TEST_ENABLE
void yaw_experiment_uart_test_1khz(void)
{
    if (++s_test_divider < 100U) return;
    s_test_divider = 0U;
    if (s_tx_busy) return;
    s_tx_busy = 1U;
    s_tx_frame[0] = 0x00U;
    s_tx_frame[1] = 0x11U;
    /* Static buffer remains valid until the UART TX-complete callback. */
    if (bsp_uart_tx(&huart1, s_tx_frame, 2U) != HAL_OK) s_tx_busy = 0U;
}
#endif

#if SENTRY_YAW_ID_ENABLE
drv_vofa_status_t yaw_experiment_uart_send_raw(const uint8_t *data, uint16_t length)
{
#if SENTRY_UART1_TX_TEST_ENABLE
    (void)data; (void)length;
    return DRV_VOFA_ERR_BUSY;
#else
    if (!data || !length || length > sizeof(s_tx_frame)) return DRV_VOFA_ERR_ARGUMENT;
    if (!s_id_transport_ready) return DRV_VOFA_ERR_UART;
    uint32_t irq=__get_PRIMASK(); __disable_irq();
    if (s_tx_busy) { __set_PRIMASK(irq); return DRV_VOFA_ERR_BUSY; }
    uint8_t pong = s_ping_pending;
    if (pong) s_ping_pending = 0U;
    s_tx_busy=1; __set_PRIMASK(irq);
    if (pong) { data = (const uint8_t *)"ID PONG\r\n"; length = 9U; }
    memcpy(s_tx_frame,data,length);
    if (HAL_UART_Transmit_DMA(&huart1,s_tx_frame,length)!=HAL_OK) {
        if (pong) s_ping_pending = 1U;
        s_tx_busy=0; return DRV_VOFA_ERR_UART;
    }
    return DRV_VOFA_OK;
#endif
}
#endif

#endif

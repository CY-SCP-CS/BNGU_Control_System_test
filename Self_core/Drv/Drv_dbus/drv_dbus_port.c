#include "drv_dbus.h"
#include "bsp_cfg.h"
#include "bsp_tim.h"
#include "bsp_uart.h"
#include <string.h>

#define DBUS_RX_FAULTS (UART_FLAG_PE | UART_FLAG_FE | UART_FLAG_NE | UART_FLAG_ORE | UART_FLAG_RXNE)

/* DMA_NORMAL 多收一个字节，避免把超长帧的前 18 字节当成完整帧。 */
static uint8_t s_port_buffer[DRV_DBUS_BUFFER_SIZE + 1U];
static drv_dbus_data_t s_port_data;
static volatile drv_dbus_rx_status_t s_status;
static volatile uint32_t s_event_ms;
static volatile enum {
    DBUS_DMA_WAIT_IDLE, /* 接收异常，等下一次 IDLE 重新对齐 */
    DBUS_DMA_RUNNING,
    DBUS_DMA_RETRY     /* 已停止但启动失败，可在读快照时重试 */
} s_dma_state;

static void start_rx(void)
{
    if (huart3.hdmarx && bsp_uart_rx_dma(&huart3, s_port_buffer, sizeof(s_port_buffer)) == HAL_OK) {
        s_dma_state = DBUS_DMA_RUNNING;
    } else {
        s_dma_state = DBUS_DMA_RETRY;
        s_status = DRV_DBUS_INVALID;
    }
}

static bool rx_running(void)
{
    return huart3.RxState == HAL_UART_STATE_BUSY_RX && huart3.ErrorCode == HAL_UART_ERROR_NONE;
}

static void drv_dbus_port_uart_idle_handler(UART_HandleTypeDef *huart)
{
    if (huart != &huart3) {
        return;
    }

    /* 清 IDLE 时读取 SR 和 DR 也会清除串口错误，必须先检查。 */
    const bool clean = s_dma_state == DBUS_DMA_RUNNING && rx_running() && !(huart->Instance->SR & DBUS_RX_FAULTS);
    bsp_uart_clear_idle(huart);
    s_event_ms = bsp_tim_get_tick_ms();
    s_status = DRV_DBUS_INVALID;
    s_dma_state = DBUS_DMA_WAIT_IDLE;
    if (bsp_uart_stop_rx_dma(huart) != HAL_OK) {
        return;
    }

    if (clean && bsp_uart_get_rx_dma_remain(huart) == sizeof(s_port_buffer) - DRV_DBUS_BUFFER_SIZE) {
        drv_dbus_decode(s_port_buffer, &s_port_data);
        /* 空帧及非法按键编码不属于有效 DBUS 报文。通道、拨杆和滚轮互不联锁。 */
        static const uint8_t empty[DRV_DBUS_BUFFER_SIZE] = {0};
        if (memcmp(s_port_buffer, empty, sizeof(empty)) != 0 &&
            s_port_data.mouse.left <= 1U && s_port_data.mouse.right <= 1U) {
            s_status = DRV_DBUS_VALID;
        }
    }
    start_rx();
}

void drv_dbus_port_init(void)
{
    __HAL_UART_DISABLE_IT(&huart3, UART_IT_IDLE);
    bsp_uart_reg_rx_idle_callback(&huart3, drv_dbus_port_uart_idle_handler);
    bsp_uart_clear_idle(&huart3);
    s_event_ms = bsp_tim_get_tick_ms();
    s_status = DRV_DBUS_WAITING;
    s_dma_state = DBUS_DMA_WAIT_IDLE;
    if (bsp_uart_stop_rx_dma(&huart3) == HAL_OK) {
        start_rx();
    } else {
        s_status = DRV_DBUS_INVALID;
    }
    bsp_uart_enable_idle_it(&huart3);
}

drv_dbus_rx_status_t drv_dbus_port_read_snapshot(drv_dbus_data_t *data, uint32_t *age_ms)
{
    const uint32_t irq_state = __get_PRIMASK();
    __disable_irq();
    const uint32_t now = bsp_tim_get_tick_ms();
    if (s_dma_state == DBUS_DMA_RUNNING && !rx_running()) {
        /* HAL 可能先于 IDLE 中断终止接收，此时禁止继续使用旧帧。 */
        s_dma_state = DBUS_DMA_WAIT_IDLE;
        s_status = DRV_DBUS_INVALID;
        s_event_ms = now;
    } else if (s_dma_state == DBUS_DMA_RETRY && huart3.RxState == HAL_UART_STATE_READY
               && !(huart3.Instance->SR & (DBUS_RX_FAULTS | UART_FLAG_IDLE))) {
        /* 只在总线未积压数据时非阻塞重启，否则等 IDLE 对齐。临界区内不等待 DMA 停止。 */
        start_rx();
    }

    const uint32_t age = s_status == DRV_DBUS_WAITING ? UINT32_MAX : now - s_event_ms;
    if (s_status != DRV_DBUS_WAITING && age >= DRV_DBUS_TIMEOUT_MS) {
        s_status = DRV_DBUS_TIMEOUT;
    }
    const drv_dbus_rx_status_t status = s_status;
    if (data) {
        if (status == DRV_DBUS_VALID) {
            *data = s_port_data;
        } else {
            memset(data, 0, sizeof(*data));
        }
    }
    __set_PRIMASK(irq_state);
    if (age_ms) {
        *age_ms = age;
    }
    return status;
}

drv_dbus_rx_status_t drv_dbus_port_apply(const drv_dbus_binding_t *bindings, size_t count)
{
    drv_dbus_data_t data;
    const drv_dbus_rx_status_t status = drv_dbus_port_read_snapshot(&data, NULL);
    drv_dbus_apply(status == DRV_DBUS_VALID ? &data : NULL, bindings, count);
    return status;
}

const drv_dbus_data_t *drv_dbus_port_get_data(void)
{
    static drv_dbus_data_t snapshot;
    return drv_dbus_port_read_snapshot(&snapshot, NULL) == DRV_DBUS_VALID ? &snapshot : NULL;
}

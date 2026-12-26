/**
 * @file    bsp_usb_cdc.c
 * @brief   USB FS CDC-ACM。中断只收包、记录控制请求和确认发送，主循环驱动发送。
 */
#include "bsp_usb_cdc_if.h"

#include <string.h>
#include "usbd_cdc_if.h"

extern USBD_HandleTypeDef hUsbDeviceFS;
extern uint8_t UserTxBufferFS[APP_TX_DATA_SIZE];

/* F4 的非 DMA FIFO 按 32 位取数，最后一个字未用的字节也必须在数组内。 */
_Static_assert(APP_TX_DATA_SIZE > 0U && APP_TX_DATA_SIZE % 4U == 0U, "CDC TX buffer needs whole words");
_Static_assert(APP_RX_DATA_SIZE >= CDC_DATA_FS_OUT_PACKET_SIZE, "CDC RX buffer must fit a full packet");
_Static_assert(BSP_USB_CDC_QUEUE_SIZE >= CDC_DATA_FS_OUT_PACKET_SIZE, "CDC RX queue too small");
_Static_assert(BSP_USB_CDC_QUEUE_SIZE <= UINT16_MAX, "CDC queue counters are 16 bit");

typedef struct {
    uint8_t data[BSP_USB_CDC_QUEUE_SIZE];
    uint16_t head;
    volatile uint16_t used;
} byte_queue_t;

static byte_queue_t s_rx, s_tx;
static volatile uint16_t s_in_flight;
static volatile bool s_rx_paused;
static uint16_t s_control_lines;
static uint8_t s_line_coding[7];

/* 只屏蔽 USB，保留原使能状态。TIM14、CAN、IMU 等中断仍可抢占主循环。 */
static uint32_t usb_lock(void)
{
    uint32_t enabled = NVIC_GetEnableIRQ(OTG_FS_IRQn);
    NVIC_DisableIRQ(OTG_FS_IRQn);
    __DMB();
    return enabled;
}

static void usb_unlock(uint32_t enabled)
{
    __DMB();
    if (enabled != 0U) {
        NVIC_EnableIRQ(OTG_FS_IRQn);
    }
}

static bool configured(void)
{
    return hUsbDeviceFS.dev_state == USBD_STATE_CONFIGURED && hUsbDeviceFS.pClassData != NULL;
}

static void queue_push(byte_queue_t *q, const uint8_t *data, size_t n)
{
    size_t tail = (q->head + q->used) % BSP_USB_CDC_QUEUE_SIZE;
    size_t first = BSP_USB_CDC_QUEUE_SIZE - tail;
    if (first > n) {
        first = n;
    }
    memcpy(q->data + tail, data, first);
    memcpy(q->data, data + first, n - first);
    q->used += (uint16_t)n;
}

static void queue_peek(const byte_queue_t *q, uint8_t *dst, size_t n)
{
    size_t first = BSP_USB_CDC_QUEUE_SIZE - q->head;
    if (first > n) {
        first = n;
    }
    memcpy(dst, q->data + q->head, first);
    memcpy(dst + first, q->data, n - first);
}

static void queue_drop(byte_queue_t *q, uint16_t n)
{
    q->head = (q->head + n) % BSP_USB_CDC_QUEUE_SIZE;
    q->used -= n;
}

bool bsp_usb_cdc_ready(void)
{
    if (__get_IPSR() != 0U) {
        return false;
    }
    uint32_t enabled = usb_lock();
    bool ready = configured();
    usb_unlock(enabled);
    return ready;
}

bsp_usb_cdc_status_t bsp_usb_cdc_get_status(void)
{
    bsp_usb_cdc_status_t status = {0};
    if (__get_IPSR() != 0U) {
        return status;
    }
    uint32_t enabled = usb_lock();
    status.ready = configured();
    status.rx_available = s_rx.used;
    status.tx_pending = s_tx.used;
    status.dtr = (s_control_lines & 1U) != 0U;
    status.rts = (s_control_lines & 2U) != 0U;
    status.baud_rate = (uint32_t)s_line_coding[0] | ((uint32_t)s_line_coding[1] << 8)
                     | ((uint32_t)s_line_coding[2] << 16) | ((uint32_t)s_line_coding[3] << 24);
    status.stop_bits = s_line_coding[4];
    status.parity = s_line_coding[5];
    status.data_bits = s_line_coding[6];
    usb_unlock(enabled);
    return status;
}

size_t bsp_usb_cdc_read(uint8_t *dst, size_t capacity)
{
    if (dst == NULL || capacity == 0U || __get_IPSR() != 0U) {
        return 0U;
    }
    uint32_t enabled = usb_lock();
    size_t n = 0U;
    if (configured() && s_rx.used != 0U) {
        n = capacity < s_rx.used ? capacity : s_rx.used;
        queue_peek(&s_rx, dst, n);
        queue_drop(&s_rx, (uint16_t)n);
    }
    usb_unlock(enabled);
    return n;
}

bsp_usb_cdc_result_t bsp_usb_cdc_write(const uint8_t *src, size_t len)
{
    if (src == NULL || len == 0U || len > BSP_USB_CDC_QUEUE_SIZE || __get_IPSR() != 0U) {
        return BSP_USB_CDC_INVALID;
    }
    uint32_t enabled = usb_lock();
    bsp_usb_cdc_result_t result;
    if (!configured()) {
        result = BSP_USB_CDC_OFFLINE;
    } else if (len > BSP_USB_CDC_QUEUE_SIZE - s_tx.used) {
        result = BSP_USB_CDC_BUSY;
    } else {
        queue_push(&s_tx, src, len);
        result = BSP_USB_CDC_OK;
    }
    usb_unlock(enabled);
    return result;
}

/* 留得下一个完整 OUT 包才重新开放端点。否则硬件回复 NAK，主机稍后重试。 */
static void arm_rx(void)
{
    s_rx_paused = BSP_USB_CDC_QUEUE_SIZE - s_rx.used < CDC_DATA_FS_OUT_PACKET_SIZE
               || USBD_CDC_ReceivePacket(&hUsbDeviceFS) != USBD_OK;
}

void bsp_usb_cdc_process(void)
{
    /* 空闲、队列仍满或等待主机取走 IN 包时，不反复操作 NVIC。 */
    bool resume_rx = s_rx_paused && BSP_USB_CDC_QUEUE_SIZE - s_rx.used >= CDC_DATA_FS_OUT_PACKET_SIZE;
    bool start_tx = s_tx.used != 0U && s_in_flight == 0U;
    if ((!resume_rx && !start_tx) || __get_IPSR() != 0U) {
        return;
    }

    uint32_t enabled = usb_lock();
    if (configured()) {
        if (s_rx_paused) {
            arm_rx();
        }
        USBD_CDC_HandleTypeDef *cdc = (USBD_CDC_HandleTypeDef *)hUsbDeviceFS.pClassData;
        if (s_tx.used != 0U && s_in_flight == 0U && cdc->TxState == 0U) {
            uint16_t n = s_tx.used < APP_TX_DATA_SIZE ? s_tx.used : APP_TX_DATA_SIZE;
            queue_peek(&s_tx, UserTxBufferFS, n);
            if (USBD_CDC_SetTxBuffer(&hUsbDeviceFS, UserTxBufferFS, n) == USBD_OK &&
                USBD_CDC_TransmitPacket(&hUsbDeviceFS) == USBD_OK) {
                s_in_flight = n;
            }
        }
    }
    usb_unlock(enabled);
}

#if BNGU_USB_CDC_ECHO
void bsp_usb_cdc_echo_step(void)
{
    if (s_rx.used == 0U || s_tx.used == BSP_USB_CDC_QUEUE_SIZE || __get_IPSR() != 0U) {
        return;
    }
    /* 与复位、挂起互斥，防止读出后遇到离线，或把旧会话数据发送给新主机。 */
    uint32_t enabled = usb_lock();
    if (configured() && s_rx.used != 0U) {
        uint8_t data[CDC_DATA_FS_OUT_PACKET_SIZE];
        uint16_t n = s_rx.used < sizeof(data) ? s_rx.used : sizeof(data);
        if (n > BSP_USB_CDC_QUEUE_SIZE - s_tx.used) {
            n = BSP_USB_CDC_QUEUE_SIZE - s_tx.used;
        }
        queue_peek(&s_rx, data, n);
        queue_push(&s_tx, data, n);
        queue_drop(&s_rx, n);
    }
    usb_unlock(enabled);
}
#endif

/* 以下由 USB 中断调用。首次配置时 CDC 类会在 Init 回调后自行挂好第一个 OUT 包。 */
void bsp_usb_cdc_reset(void)
{
    static const uint8_t default_line_coding[7] = {0x00, 0xC2, 0x01, 0x00, 0, 0, 8}; /* 115200 8N1 */
    s_rx.head = s_rx.used = 0U;
    s_tx.head = s_tx.used = 0U;
    s_in_flight = 0U;
    s_rx_paused = false;
    s_control_lines = 0U;
    memcpy(s_line_coding, default_line_coding, sizeof(s_line_coding));
}

void bsp_usb_cdc_rx_complete(const uint8_t *data, uint32_t len)
{
    if (data != NULL && len != 0U && len <= CDC_DATA_FS_OUT_PACKET_SIZE &&
        len <= BSP_USB_CDC_QUEUE_SIZE - s_rx.used) {
        queue_push(&s_rx, data, len);
    }
    arm_rx();
}

void bsp_usb_cdc_tx_complete(void)
{
    /* ST 的 CDC 类在整笔数据（含必要的零长度包）发完后才调用此处。 */
    queue_drop(&s_tx, s_in_flight);
    s_in_flight = 0U;
}

void bsp_usb_cdc_set_control_lines(uint16_t value)
{
    s_control_lines = value;
}

void bsp_usb_cdc_set_line_coding(const uint8_t *data)
{
    memcpy(s_line_coding, data, sizeof(s_line_coding));
}

void bsp_usb_cdc_get_line_coding(uint8_t *data)
{
    memcpy(data, s_line_coding, sizeof(s_line_coding));
}

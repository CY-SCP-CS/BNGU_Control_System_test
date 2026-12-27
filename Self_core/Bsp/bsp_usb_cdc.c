/**
 * @file    bsp_usb_cdc.c
 * @brief   C 板 CDC 字节流。主循环读 RX、写 TX 并启动传输，USB 中断收包和确认发送。
 *
 * TX 从入队到整笔完成一直计入 used。只有完成回调可以释放在途字节。
 * RX 每次预留一整个 OUT 包的空间。没有空间时暂缓重挂，由主循环恢复。
 */
#include "bsp_usb_cdc_if.h"

#include <string.h>

#include "stm32f4xx.h"

_Static_assert(BSP_USB_CDC_QUEUE_SIZE > 0U && BSP_USB_CDC_QUEUE_SIZE <= UINT16_MAX, "CDC queue needs 16-bit counters");

typedef struct {
    uint8_t data[BSP_USB_CDC_QUEUE_SIZE];
    uint16_t head;
    volatile uint16_t used;
} byte_queue_t;

static byte_queue_t s_rx;
static byte_queue_t s_tx;
static const bsp_usb_cdc_port_t *volatile s_port;
static volatile uint16_t s_in_flight;
static volatile bool s_rx_paused;
static uint32_t s_session_counter;
static uint16_t s_control_lines;
static uint8_t s_line_coding[BSP_USB_CDC_LINE_CODING_SIZE];

/* 只屏蔽 USB。TIM14、CAN、IMU 仍可抢占，其他中断因此不能调用公共收发接口。 */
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

/* 会话查询及队列修改只能在 USB 临界区或 USB 回调中进行。
 * 只读的空闲快速检查可在锁外查看 volatile 计数，实际收发前仍要重新核对。 */
static bool configured(void)
{
    return s_port != NULL && s_port->configured();
}

static uint32_t current_session(void)
{
    return s_port != NULL ? s_session_counter : 0U;
}

static uint16_t queue_free(const byte_queue_t *queue)
{
    return (uint16_t)(BSP_USB_CDC_QUEUE_SIZE - queue->used);
}

/* 调用者保证有足够的空间。仅在跨过数组末尾时才需要第二次复制。 */
static void queue_push(byte_queue_t *queue, const uint8_t *data, uint16_t len)
{
    size_t tail = ((size_t)queue->head + queue->used) % BSP_USB_CDC_QUEUE_SIZE;
    size_t first = BSP_USB_CDC_QUEUE_SIZE - tail;
    if (first < len) {
        memcpy(queue->data + tail, data, first);
        memcpy(queue->data, data + first, len - first);
    } else {
        memcpy(queue->data + tail, data, len);
    }
    queue->used = (uint16_t)(queue->used + len);
}

/* 取数与消费分开，避免提交失败或主机尚未取完时提前覆盖 TX 队头。 */
static void queue_peek(const byte_queue_t *queue, uint8_t *dst, uint16_t len)
{
    size_t first = BSP_USB_CDC_QUEUE_SIZE - queue->head;
    if (first < len) {
        memcpy(dst, queue->data + queue->head, first);
        memcpy(dst + first, queue->data, len - first);
    } else {
        memcpy(dst, queue->data + queue->head, len);
    }
}

static void queue_drop(byte_queue_t *queue, uint16_t len)
{
    queue->head = (uint16_t)(((size_t)queue->head + len) % BSP_USB_CDC_QUEUE_SIZE);
    queue->used = (uint16_t)(queue->used - len);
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
    status.session_id = current_session();
    status.rx_available = s_rx.used;
    status.rx_paused = s_rx_paused;
    status.tx_pending = s_tx.used;
    status.tx_free = queue_free(&s_tx);
    status.tx_in_flight = s_in_flight;
    status.dtr = (s_control_lines & 1U) != 0U;
    status.rts = (s_control_lines & 2U) != 0U;
    /* CDC 线编码的前四个字节是小端序 dwDTERate。 */
    status.baud_rate = (uint32_t)s_line_coding[0] | ((uint32_t)s_line_coding[1] << 8) |
                       ((uint32_t)s_line_coding[2] << 16) | ((uint32_t)s_line_coding[3] << 24);
    status.stop_bits = s_line_coding[4];
    status.parity = s_line_coding[5];
    status.data_bits = s_line_coding[6];
    usb_unlock(enabled);
    return status;
}

/* 内部约定 session_id 为 0 时访问当前会话。带会话号的公共入口拒绝 0。 */
static size_t read_bytes(uint32_t session_id, uint8_t *dst, size_t capacity)
{
    if (dst == NULL || capacity == 0U || __get_IPSR() != 0U || s_rx.used == 0U) {
        return 0U;
    }

    uint32_t enabled = usb_lock();
    uint16_t len = 0U;
    if (configured() && (session_id == 0U || session_id == current_session())) {
        len = s_rx.used;
        if (capacity < len) {
            len = (uint16_t)capacity;
        }
        if (len != 0U) {
            queue_peek(&s_rx, dst, len);
            queue_drop(&s_rx, len);
        }
    }
    usb_unlock(enabled);
    return len;
}

size_t bsp_usb_cdc_read(uint8_t *dst, size_t capacity)
{
    return read_bytes(0U, dst, capacity);
}

size_t bsp_usb_cdc_read_session(uint32_t session_id, uint8_t *dst, size_t capacity)
{
    return session_id == 0U ? 0U : read_bytes(session_id, dst, capacity);
}

/* accepted 为空时必须整段写入。会话校验、空间判断与复制在同一次加锁中完成。 */
static bsp_usb_cdc_result_t write_bytes(uint32_t session_id, const uint8_t *src, size_t len, size_t *accepted)
{
    if (src == NULL || len == 0U || (accepted == NULL && len > BSP_USB_CDC_QUEUE_SIZE) || __get_IPSR() != 0U) {
        return BSP_USB_CDC_INVALID;
    }

    uint32_t enabled = usb_lock();
    uint16_t space = queue_free(&s_tx);
    bsp_usb_cdc_result_t result;
    if (session_id != 0U && session_id != current_session()) {
        result = BSP_USB_CDC_STALE;
    } else if (!configured()) {
        result = BSP_USB_CDC_OFFLINE;
    } else if (space == 0U || (accepted == NULL && len > space)) {
        result = BSP_USB_CDC_BUSY;
    } else {
        uint16_t count = len < space ? (uint16_t)len : space;
        queue_push(&s_tx, src, count);
        if (accepted != NULL) {
            *accepted = count;
        }
        result = BSP_USB_CDC_OK;
    }
    usb_unlock(enabled);
    return result;
}

bsp_usb_cdc_result_t bsp_usb_cdc_write(const uint8_t *src, size_t len)
{
    return write_bytes(0U, src, len, NULL);
}

bsp_usb_cdc_result_t bsp_usb_cdc_write_session(uint32_t session_id, const uint8_t *src, size_t len)
{
    if (session_id == 0U) {
        return BSP_USB_CDC_INVALID;
    }
    return write_bytes(session_id, src, len, NULL);
}

size_t bsp_usb_cdc_write_some(const uint8_t *src, size_t len)
{
    size_t accepted = 0U;
    (void)write_bytes(0U, src, len, &accepted);
    return accepted;
}

/* 未预留出一个完整 OUT 包时，端点保持 NAK。重新提交失败也交给下一轮处理。 */
static void arm_rx(void)
{
    s_rx_paused = queue_free(&s_rx) < s_port->rx_packet_size || !s_port->arm_rx();
}

static void start_tx(void)
{
    if (s_tx.used == 0U || s_in_flight != 0U) {
        return;
    }
    uint8_t *buffer = s_port->tx_buffer();
    if (buffer == NULL) {
        return;
    }

    uint16_t len = s_tx.used;
    if (len > s_port->tx_capacity) {
        len = s_port->tx_capacity;
    }
    queue_peek(&s_tx, buffer, len);
    if (s_port->start_tx(len)) {
        s_in_flight = len;
    }
}

void bsp_usb_cdc_process(void)
{
    /* 快速检查只决定是否跳过一轮。端口表是静态常量，复位后也可安全读取包长。
     * 进入临界区后必须重新确认配置、剩余空间和在途状态。 */
    const bsp_usb_cdc_port_t *port = s_port;
    if (port == NULL || __get_IPSR() != 0U) {
        return;
    }
    bool resume_rx = s_rx_paused && queue_free(&s_rx) >= port->rx_packet_size;
    bool submit_tx = s_tx.used != 0U && s_in_flight == 0U;
    if (!resume_rx && !submit_tx) {
        return;
    }

    uint32_t enabled = usb_lock();
    if (configured()) {
        if (s_rx_paused) {
            arm_rx();
        }
        start_tx();
    }
    usb_unlock(enabled);
}

/* 以下入口由 USB 适配层调用。重置索引即可使旧数据不可见，无需在中断里清零两块数组。 */
void bsp_usb_cdc_detach(void)
{
    static const uint8_t default_line_coding[BSP_USB_CDC_LINE_CODING_SIZE] = {
        0x00, 0xC2, 0x01, 0x00, 0, 0, 8 /* 115200 8N1 */
    };
    s_port = NULL;
    s_rx.head = 0U;
    s_rx.used = 0U;
    s_tx.head = 0U;
    s_tx.used = 0U;
    s_in_flight = 0U;
    s_rx_paused = false;
    s_control_lines = 0U;
    memcpy(s_line_coding, default_line_coding, sizeof(s_line_coding));
}

bool bsp_usb_cdc_attach(const bsp_usb_cdc_port_t *port)
{
    bsp_usb_cdc_detach();
    if (port == NULL || port->rx_packet_size == 0U || port->rx_packet_size > BSP_USB_CDC_QUEUE_SIZE ||
        port->tx_capacity == 0U || port->configured == NULL || port->arm_rx == NULL || port->tx_buffer == NULL ||
        port->start_tx == NULL) {
        return false;
    }

    /* 0 为“无配置”。计数器只在类初始化时推进，普通 Suspend / Resume 不换号。 */
    ++s_session_counter;
    if (s_session_counter == 0U) {
        ++s_session_counter;
    }
    s_port = port;
    return true;
}

void bsp_usb_cdc_rx_complete(const uint8_t *data, uint32_t len)
{
    if (s_port == NULL) {
        return;
    }
    if (data != NULL && len != 0U && len <= s_port->rx_packet_size && len <= queue_free(&s_rx)) {
        queue_push(&s_rx, data, (uint16_t)len);
    }
    arm_rx();
}

void bsp_usb_cdc_tx_complete(void)
{
    if (s_in_flight != 0U) {
        queue_drop(&s_tx, s_in_flight);
        s_in_flight = 0U;
    }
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

/* 走真实的 PCD 回调、USB Device 中间件和应用层，只模拟 HAL 与主机事件。 */
#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "app_usb_echo.h"
#include "bsp_usb_cdc.h"
#include "usb_device.h"
#include "usbd_cdc_if.h"
#include "usbd_core.h"
#include "usb_guide_examples.h"

extern PCD_HandleTypeDef hpcd_USB_OTG_FS;
extern USBD_HandleTypeDef hUsbDeviceFS;
#define pcd hpcd_USB_OTG_FS
#define TX (pcd.IN_ep[1])
#define RX (pcd.OUT_ep[1])
#define IRQ(call)                                                                                                      \
    do {                                                                                                               \
        assert(host_irq_enabled && !host_ipsr);                                                                        \
        host_ipsr = OTG_FS_IRQn + 16;                                                                                  \
        call;                                                                                                          \
        host_ipsr = 0;                                                                                                 \
        assert(host_irq_enabled);                                                                                      \
    } while (0)

uint32_t host_uid[] = {1, 2, 3};
uint32_t host_ipsr;
bool host_irq_enabled;
static uint8_t stream[1200];

void Error_Handler(void)
{
    assert(!"USB initialization failed");
}

static void host_out(unsigned ep, const uint8_t *data, size_t n)
{
    PCD_EPTypeDef *out = &pcd.OUT_ep[ep];
    assert(out->pending && n <= out->size && n <= out->maxpacket);
    if (n) {
        memcpy(out->xfer_buff, data, n);
    }
    out->size = n;
    out->pending = false;
    IRQ(HAL_PCD_DataOutStageCallback(&pcd, ep));
}

static void host_in(unsigned ep, const uint8_t *expected, size_t n)
{
    PCD_EPTypeDef *in = &pcd.IN_ep[ep];
    assert(in->pending && in->size == n);
    assert(!n || !memcmp(in->xfer_buff, expected, n));
    in->pending = false;
    IRQ(HAL_PCD_DataInStageCallback(&pcd, ep));
}

/* EP0 控制传输。新 SETUP 会清除上次传输的端点停滞状态。 */
static void control_index(uint8_t type, uint8_t request, uint16_t value, uint16_t index, const uint8_t *data, uint8_t n)
{
    uint8_t setup[8] = {type, request, value & 255, value >> 8, index & 255, index >> 8, n, 0};
    pcd.IN_ep[0].is_stall = pcd.OUT_ep[0].is_stall = false;
    memcpy(pcd.Setup, setup, sizeof(setup));
    IRQ(HAL_PCD_SetupStageCallback(&pcd));
    if (type & 0x80) {
        for (size_t pos = 0; pos < n; pos += 64) {
            host_in(0, data + pos, n - pos > 64 ? 64 : n - pos);
        }
        host_out(0, NULL, 0);
    } else {
        if (n) {
            host_out(0, data, n);
        }
        host_in(0, NULL, 0);
    }
}

static void control(uint8_t type, uint8_t request, uint16_t value, const uint8_t *data, uint8_t n)
{
    control_index(type, request, value, 0, data, n);
}

static void expect_string(uint8_t id, const char *text)
{
    uint8_t s[64] = {0, USB_DESC_TYPE_STRING};
    assert(strlen(text) <= 31);
    s[0] = 2 + 2 * strlen(text);
    for (size_t i = 0; text[i]; ++i) {
        s[2 + 2 * i] = text[i];
    }
    control_index(0x80, USB_REQ_GET_DESCRIPTOR, 0x0300 | id, 0x0409, s, s[0]);
}

/* 按主机实际看到的字节检查 CDC 接口关联、端点方向、最大包长及总线供电声明。 */
static void test_descriptors(void)
{
    const uint8_t device[] = {18, 1, 0, 2, 2, 2, 0, 64, 0x83, 4, 0x40, 0x57, 0, 2, 1, 2, 3, 1};
    const uint8_t config[] = {
        9, 2,    67,   0,    2,  1,    0,  0x80, 50, /* 总长 67，两个接口，总线供电 */
        9, 4,    0,    0,    1,  2,    2,  1,    0,  /* 接口 0 管理 */
        5, 0x24, 0,    0x10, 1,                      /* Header */
        5, 0x24, 1,    0,    1,                      /* Call Management */
        4, 0x24, 2,    2,                            /* ACM */
        5, 0x24, 6,    0,    1,                      /* Union 将接口 0 和 1 关联 */
        7, 5,    0x82, 3,    8,  0,    16,           /* 通知 IN */
        9, 4,    1,    0,    2,  0x0a, 0,  0,    0,  /* 接口 1 数据 */
        7, 5,    0x01, 2,    64, 0,    0,            /* 批量 OUT */
        7, 5,    0x81, 2,    64, 0,    0,            /* 批量 IN */
    };
    control(0x80, USB_REQ_GET_DESCRIPTOR, 0x0100, device, sizeof(device));
    control(0x80, USB_REQ_GET_DESCRIPTOR, 0x0200, config, 9);
    control(0x80, USB_REQ_GET_DESCRIPTOR, 0x0200, config, sizeof(config));
    expect_string(1, "BNGU");
    expect_string(2, "BNGU Board C CDC");
    expect_string(3, "000000040000"); /* UID 桩。第一个字加第三个字，再取第二个字高 16 位。 */
}

static void assert_empty(void)
{
    bsp_usb_cdc_status_t s = bsp_usb_cdc_get_status();
    assert(!s.tx_pending && !s.rx_available && !s.dtr && !s.rts && !TX.pending);
    assert(s.tx_free == BSP_USB_CDC_QUEUE_SIZE && !s.tx_in_flight && !s.rx_paused);
    assert((s.session_id != 0U) == s.ready);
}

static void set_configured(void)
{
    const uint8_t active = 1;
    control(0, USB_REQ_SET_CONFIGURATION, 1, NULL, 0);
    control(0x80, USB_REQ_GET_CONFIGURATION, 0, &active, 1);
    assert(bsp_usb_cdc_ready() && RX.pending && RX.size == 64 && TX.maxpacket == 64);
    assert_empty();
}

static void enumerate(void)
{
    IRQ(HAL_PCD_ResetCallback(&pcd));
    assert(!bsp_usb_cdc_ready());
    const uint8_t desc[] = {18, USB_DESC_TYPE_DEVICE, 0, 2, 2, 2, 0, 64};
    control(0x80, USB_REQ_GET_DESCRIPTOR, USB_DESC_TYPE_DEVICE << 8, desc, sizeof(desc));
    control(0, USB_REQ_SET_ADDRESS, 3, NULL, 0);
    assert(!bsp_usb_cdc_ready());
    test_descriptors();
    set_configured();
}

static void test_control(void)
{
    uint32_t id = bsp_usb_cdc_get_status().session_id;
    const uint8_t default_line[] = {0, 0xc2, 1, 0, 0, 0, 8};
    const uint8_t line[] = {0x80, 0x25, 0, 0, 2, 2, 7};
    control(0xa1, CDC_GET_LINE_CODING, 0, default_line, 7);
    control(0x21, CDC_SET_LINE_CODING, 0, line, 7);
    control(0xa1, CDC_GET_LINE_CODING, 0, line, 7);
    bsp_usb_cdc_status_t s = bsp_usb_cdc_get_status();
    assert(s.ready && s.baud_rate == 9600 && s.stop_bits == 2 && s.parity == 2 && s.data_bits == 7);
    for (int bits = 3; bits >= 0; --bits) {
        control(0x21, CDC_SET_CONTROL_LINE_STATE, bits, NULL, 0);
        s = bsp_usb_cdc_get_status();
        assert(s.dtr == !!(bits & 1) && s.rts == !!(bits & 2) && s.ready);
        assert(s.session_id == id);
    }
}

static void test_rx(void)
{
    uint8_t dst[1100];
    host_out(1, NULL, 0);
    host_out(1, stream, 13);
    host_out(1, stream + 13, 51);
    for (unsigned pos = 64; pos < 1024; pos += 64) {
        host_out(1, stream + pos, 64);
    }
    assert(!RX.pending && bsp_usb_cdc_get_status().rx_available == 1024 && bsp_usb_cdc_get_status().rx_paused);
    assert(!bsp_usb_cdc_read(NULL, 1) && !bsp_usb_cdc_read(dst, 0));
    assert(bsp_usb_cdc_read(dst, 63) == 63);
    bsp_usb_cdc_process();
    assert(!RX.pending);
    assert(bsp_usb_cdc_read(dst + 63, 1) == 1);
    assert(bsp_usb_cdc_get_status().rx_paused);
    bsp_usb_cdc_process();
    assert(RX.pending && RX.size == 64 && !bsp_usb_cdc_get_status().rx_paused);
    host_out(1, stream + 1024, 61);
    assert(!RX.pending);
    assert(bsp_usb_cdc_read(dst + 64, sizeof(dst) - 64) == 1021);
    assert(!memcmp(dst, stream, 1085) && !bsp_usb_cdc_read(dst, 1));
    bsp_usb_cdc_process();
    assert(RX.pending && RX.size == 64);
    /* 非整包连续跨过队尾，读写两边都需要分两段复制。 */
    for (unsigned i = 0; i < 1080; i += 60) {
        host_out(1, stream + i, 60);
        assert(bsp_usb_cdc_read(dst, sizeof(dst)) == 60 && !memcmp(dst, stream + i, 60));
    }
}

/* 批量 IN 每次传输只触发一次完成事件。整包结尾由 ST CDC 另发 ZLP。 */
static void finish_tx(const uint8_t *expected, size_t n)
{
    size_t before = bsp_usb_cdc_get_status().tx_pending;
    assert(n && n <= before);
    bsp_usb_cdc_process();
    bsp_usb_cdc_process();
    assert(bsp_usb_cdc_get_status().tx_in_flight == n);
    assert(bsp_usb_cdc_get_status().tx_free == BSP_USB_CDC_QUEUE_SIZE - before);
    host_in(1, expected, n);
    if (n % 64 == 0) {
        assert(bsp_usb_cdc_get_status().tx_pending == before);
        assert(bsp_usb_cdc_get_status().tx_in_flight == n);
        bsp_usb_cdc_process();
        host_in(1, NULL, 0);
    }
    assert(!TX.pending && bsp_usb_cdc_get_status().tx_pending == before - n);
    assert(!bsp_usb_cdc_get_status().tx_in_flight);
}

static void test_tx(void)
{
    uint8_t src[1024];
    assert(bsp_usb_cdc_write(NULL, 1) == BSP_USB_CDC_INVALID);
    assert(bsp_usb_cdc_write(stream, 0) == BSP_USB_CDC_INVALID);
    assert(bsp_usb_cdc_write(stream, 1025) == BSP_USB_CDC_INVALID);
    /* CDC 类已有传输时，BSP 要等到下次 process 才能提交自己的批次。 */
    assert(USBD_CDC_SetTxBuffer(&hUsbDeviceFS, stream + 99, 13) == USBD_OK);
    assert(USBD_CDC_TransmitPacket(&hUsbDeviceFS) == USBD_OK);
    assert(CDC_Transmit_FS(stream, 63) == USBD_OK);
    bsp_usb_cdc_process();
    host_in(1, stream + 99, 13);
    assert(bsp_usb_cdc_get_status().tx_pending == 63);
    finish_tx(stream, 63);
    memcpy(src, stream, sizeof(src));
    assert(bsp_usb_cdc_write(src, sizeof(src)) == BSP_USB_CDC_OK);
    memset(src, 0xff, sizeof(src));
    bsp_usb_cdc_process();
    assert(TX.pending && TX.size == 256);
    assert(bsp_usb_cdc_write(stream, 1) == BSP_USB_CDC_BUSY);
    assert(CDC_Transmit_FS(stream, 1) == USBD_BUSY);
    finish_tx(stream, 256);
    assert(bsp_usb_cdc_write(stream, 257) == BSP_USB_CDC_BUSY);
    assert(bsp_usb_cdc_write(stream + 1024, 64) == BSP_USB_CDC_OK);
    for (unsigned pos = 256; pos < 1024; pos += 256) {
        finish_tx(stream + pos, 256);
    }
    finish_tx(stream + 1024, 64);
    assert_empty();
}

/* 同一队列混合整段和流式写入。即使电脑慢读，也不能出现跳字节或重复前缀。 */
static void test_write_some(void)
{
    static uint8_t payload[8197];
    for (size_t i = 0; i < sizeof(payload); ++i) {
        payload[i] = (uint8_t)(i + (i >> 7));
    }
    assert(!bsp_usb_cdc_write_some(NULL, 1));
    assert(!bsp_usb_cdc_write_some(payload, 0));
    assert(bsp_usb_cdc_write(payload, 1019) == BSP_USB_CDC_OK);
    assert(bsp_usb_cdc_write(payload + 1019, 6) == BSP_USB_CDC_BUSY);
    assert(bsp_usb_cdc_write_some(payload + 1019, sizeof(payload) - 1019) == 5);
    assert(!bsp_usb_cdc_write_some(payload, 1));
    assert(bsp_usb_cdc_get_status().tx_free == 0);
    size_t queued = 1024;
    size_t received = 0;
    while (received < sizeof(payload)) {
        size_t remain = queued - received;
        assert(remain != 0);
        size_t n = remain > APP_TX_DATA_SIZE ? APP_TX_DATA_SIZE : remain;
        finish_tx(payload + received, n);
        received += n;
        if (queued < sizeof(payload)) {
            size_t space = bsp_usb_cdc_get_status().tx_free;
            size_t left = sizeof(payload) - queued;
            size_t accepted = bsp_usb_cdc_write_some(payload + queued, left);
            assert(accepted == (space < left ? space : left));
            queued += accepted;
        }
    }
    assert_empty();
}

static void test_session(void)
{
    uint8_t dst[16];
    uint32_t id = bsp_usb_cdc_get_status().session_id;
    host_out(1, stream, 7);
    assert(!bsp_usb_cdc_read_session(0, dst, sizeof(dst)));
    assert(bsp_usb_cdc_write_session(0, stream, 3) == BSP_USB_CDC_INVALID);
    assert(bsp_usb_cdc_write_session(id, stream, 1025) == BSP_USB_CDC_INVALID);
    assert(bsp_usb_cdc_write_session(id, NULL, 9) == BSP_USB_CDC_INVALID);
    IRQ(HAL_PCD_SuspendCallback(&pcd));
    assert(!bsp_usb_cdc_ready() && bsp_usb_cdc_get_status().session_id == id);
    assert(!bsp_usb_cdc_read_session(id, dst, sizeof(dst)));
    assert(!bsp_usb_cdc_write_some(stream, 1));
    assert(bsp_usb_cdc_write_session(id, stream, 3) == BSP_USB_CDC_OFFLINE);
    IRQ(HAL_PCD_ResumeCallback(&pcd));
    assert(bsp_usb_cdc_read_session(id, dst, sizeof(dst)) == 7 && !memcmp(dst, stream, 7));
    assert(bsp_usb_cdc_write_session(id, dst, 7) == BSP_USB_CDC_OK);
    finish_tx(stream, 7);

    control(0, USB_REQ_SET_CONFIGURATION, 0, NULL, 0);
    assert(bsp_usb_cdc_get_status().session_id == 0);
    assert(bsp_usb_cdc_write_session(id, dst, 7) == BSP_USB_CDC_STALE);
    set_configured();
    uint32_t next = bsp_usb_cdc_get_status().session_id;
    assert(next != id && next != 0);
    host_out(1, stream + 9, 12);
    assert(!bsp_usb_cdc_read_session(id, dst, sizeof(dst)));
    assert(bsp_usb_cdc_write_session(id, dst, 7) == BSP_USB_CDC_STALE);
    assert(bsp_usb_cdc_read_session(next, dst, sizeof(dst)) == 12 && !memcmp(dst, stream + 9, 12));
    assert(bsp_usb_cdc_write_session(next, dst, 12) == BSP_USB_CDC_OK);
    finish_tx(stream + 9, 12);
    assert_empty();
}

static void lesson_poll(unsigned steps)
{
    for (unsigned i = 0; i < steps; ++i) {
        usb_lesson_poll();
        bsp_usb_cdc_process();
    }
}

static void test_guide_ping(void)
{
    const uint8_t pong[] = "PONG\n";
    host_out(1, (const uint8_t *)"PI", 2);
    lesson_poll(4);
    assert(!TX.pending);
    IRQ(HAL_PCD_SuspendCallback(&pcd));
    lesson_poll(1);
    IRQ(HAL_PCD_ResumeCallback(&pcd));
    host_out(1, (const uint8_t *)"NG\nPING\n", 8);
    lesson_poll(12);
    finish_tx(pong, 5);
    finish_tx(pong, 5);

    const uint8_t wrong[] = "XPING\nPINGS\nPING\r\nPI";
    host_out(1, wrong, sizeof(wrong) - 1U);
    lesson_poll(32);
    assert(!TX.pending);
    /* 中间没有一次轮询观察到离线，旧半行仍应失效。 */
    enumerate();
    host_out(1, (const uint8_t *)"NG\n", 3);
    lesson_poll(5);
    assert_empty();

    /* TX 满时保留待答标志，释放空间后严格回答一次。 */
    assert(bsp_usb_cdc_write(stream, 1024) == BSP_USB_CDC_OK);
    host_out(1, (const uint8_t *)"PING\n", 5);
    lesson_poll(9);
    finish_tx(stream, 256);
    lesson_poll(2);
    for (unsigned pos = 256; pos < 1024; pos += 256) {
        finish_tx(stream + pos, 256);
    }
    finish_tx(pong, 5);
    assert_empty();
}

static void test_guide_outputs(void)
{
    const uint8_t greeting[] = "BNGU ready\r\n";
    assert(send_greeting() == BSP_USB_CDC_OK);
    finish_tx(greeting, sizeof(greeting) - 1U);
    const float channels[] = {1.0f, -2.0f};
    const uint8_t vofa[] = {0, 0, 0x80, 0x3F, 0, 0, 0, 0xC0, 0, 0, 0x80, 0x7F};
    assert(send_vofa_usb(NULL, 1) == BSP_USB_CDC_INVALID);
    assert(send_vofa_usb(channels, 2) == BSP_USB_CDC_OK);
    finish_tx(vofa, sizeof(vofa));

    size_t offset = 0;
    uint32_t id = bsp_usb_cdc_get_status().session_id;
    assert(export_step(id, stream, sizeof(stream), &offset) == BSP_USB_CDC_OK && offset == 1024);
    assert(export_step(id, stream, sizeof(stream), &offset) == BSP_USB_CDC_BUSY && offset == 1024);
    assert(send_vofa_usb(channels, 2) == BSP_USB_CDC_BUSY);
    finish_tx(stream, 256);
    IRQ(HAL_PCD_SuspendCallback(&pcd));
    assert(export_step(id, stream, sizeof(stream), &offset) == BSP_USB_CDC_OFFLINE && offset == 1024);
    IRQ(HAL_PCD_ResumeCallback(&pcd));
    assert(export_step(id, stream, sizeof(stream), &offset) == BSP_USB_CDC_OK && offset == sizeof(stream));
    for (size_t pos = 256; pos < 1024; pos += 256) {
        finish_tx(stream + pos, 256);
    }
    finish_tx(stream + 1024, sizeof(stream) - 1024);
    enumerate();
    offset = 128;
    assert(export_step(id, stream, sizeof(stream), &offset) == BSP_USB_CDC_STALE && offset == 128);

    assert(bsp_usb_cdc_write(stream, 1019) == BSP_USB_CDC_OK);
    offset = log_step(stream, sizeof(stream), 1019);
    assert(offset == 1024 && log_step(stream, sizeof(stream), offset) == offset);
    finish_tx(stream, 256);
    offset = log_step(stream, sizeof(stream), offset);
    assert(offset == sizeof(stream) && log_step(stream, sizeof(stream), offset) == offset);
    for (size_t pos = 256; pos < 1024; pos += 256) {
        finish_tx(stream + pos, 256);
    }
    finish_tx(stream + 1024, sizeof(stream) - 1024);
    assert_empty();
}

static void test_irq(void)
{
    uint8_t byte;
    uint32_t id = bsp_usb_cdc_get_status().session_id;
    host_out(1, stream, 1);
    NVIC_DisableIRQ(OTG_FS_IRQn);
    assert(bsp_usb_cdc_ready() && bsp_usb_cdc_get_status().rx_available == 1);
    assert(bsp_usb_cdc_write(stream, 1) == BSP_USB_CDC_OK && !host_irq_enabled);
    NVIC_EnableIRQ(OTG_FS_IRQn);
    host_ipsr = 16;
    assert(!bsp_usb_cdc_ready() && !bsp_usb_cdc_get_status().rx_available);
    assert(!bsp_usb_cdc_read(&byte, 1));
    assert(bsp_usb_cdc_write(stream, 1) == BSP_USB_CDC_INVALID);
    assert(!bsp_usb_cdc_read_session(id, &byte, 1));
    assert(bsp_usb_cdc_write_session(id, stream, 1) == BSP_USB_CDC_INVALID);
    assert(!bsp_usb_cdc_write_some(stream, 1));
    assert(CDC_Transmit_FS(stream, 1) == USBD_FAIL);
    bsp_usb_cdc_process();
    assert(!TX.pending && host_irq_enabled);
    host_ipsr = 0;
    NVIC_DisableIRQ(OTG_FS_IRQn);
    assert(bsp_usb_cdc_read(&byte, 1) == 1 && byte == stream[0]);
    bsp_usb_cdc_process();
    assert(TX.pending && !host_irq_enabled);
    NVIC_EnableIRQ(OTG_FS_IRQn);
    finish_tx(stream, 1);
}

static void test_lifecycle(void)
{
    uint8_t dst[9];
    host_out(1, stream, 9);
    assert(bsp_usb_cdc_write(stream, 64) == BSP_USB_CDC_OK);
    bsp_usb_cdc_process();
    IRQ(HAL_PCD_SuspendCallback(&pcd));
    assert(!pcd.phy_stopped && TX.pending);
    assert(!bsp_usb_cdc_ready() && bsp_usb_cdc_write(stream, 1) == BSP_USB_CDC_OFFLINE);
    assert(!bsp_usb_cdc_read(dst, sizeof(dst)));
    bsp_usb_cdc_process();
    IRQ(HAL_PCD_ResumeCallback(&pcd));
    assert(!pcd.phy_stopped && TX.pending);
    assert(bsp_usb_cdc_ready() && bsp_usb_cdc_read(dst, sizeof(dst)) == 9);
    assert(!memcmp(dst, stream, 9));
    finish_tx(stream, 64);

    for (int event = 0; event < 3; ++event) {
        uint32_t previous = bsp_usb_cdc_get_status().session_id;
        control(0x21, CDC_SET_CONTROL_LINE_STATE, 3, NULL, 0);
        host_out(1, stream, 17);
        assert(bsp_usb_cdc_write(stream, 320) == BSP_USB_CDC_OK);
        bsp_usb_cdc_process();
        assert(TX.pending);
        if (event == 0) {
            IRQ(HAL_PCD_DisconnectCallback(&pcd));
        } else if (event == 1) {
            control(0, USB_REQ_SET_CONFIGURATION, 0, NULL, 0);
        } else {
            host_in(1, stream, 256);
            assert(TX.pending && !TX.size);
            IRQ(HAL_PCD_ResetCallback(&pcd));
        }
        assert(!bsp_usb_cdc_ready() && !RX.pending);
        assert_empty();
        if (event == 1) {
            set_configured(); /* SET_CONFIGURATION(0) 后地址仍有效。 */
        } else {
            enumerate();
        }
        assert(bsp_usb_cdc_get_status().baud_rate == 115200);
        assert(bsp_usb_cdc_get_status().session_id != previous);
        assert(bsp_usb_cdc_write_session(previous, stream, 5) == BSP_USB_CDC_STALE);
        assert(bsp_usb_cdc_write(stream + 17, 5) == BSP_USB_CDC_OK);
        finish_tx(stream + 17, 5);
    }
}

static void test_echo(void)
{
    /* TX 只剩一个字节空间，先搬一个字节，后续 OUT 数据应等待。 */
    assert(bsp_usb_cdc_write(stream, 1023) == BSP_USB_CDC_OK);
    host_out(1, stream + 1023, 64);
    app_usb_echo_process();
    app_usb_echo_process();
    assert(bsp_usb_cdc_get_status().rx_available == 63);
    finish_tx(stream, 256);
    IRQ(HAL_PCD_SuspendCallback(&pcd));
    app_usb_echo_process();
    assert(bsp_usb_cdc_get_status().rx_available == 63);
    IRQ(HAL_PCD_ResumeCallback(&pcd));
    app_usb_echo_process();
    for (unsigned pos = 256; pos < 1024; pos += 256) {
        finish_tx(stream + pos, 256);
    }
    finish_tx(stream + 1024, 63);
    assert_empty();

    /* 外部供电拔线，下一次连接可能直接复位，不能要求先出现 Resume。 */
    host_out(1, stream, 64);
    app_usb_echo_process();
    bsp_usb_cdc_process();
    assert(TX.pending);
    IRQ(HAL_PCD_SuspendCallback(&pcd));
    assert(!pcd.phy_stopped && !bsp_usb_cdc_ready());
    enumerate();
    assert_empty();
    host_out(1, stream + 23, 5);
    app_usb_echo_process();
    finish_tx(stream + 23, 5);
}

/* USB 包、主循环和 PC 读取没有固定相位。先让两向队列积满，再交错推进。 */
static void test_stream(void)
{
    static uint8_t payload[131137];
    uint32_t seed = 19U;
    size_t sent = 0, received = 0;
    bool expect_zlp = false;
    for (size_t i = 0; i < sizeof(payload); i++) {
        seed = seed * 1664525U + 1013904223U;
        payload[i] = (uint8_t)(seed >> 24);
    }
    for (unsigned step = 0; step < 40000; step++) {
        if (step == 32) {
            assert(sent == 2048 && !RX.pending && TX.pending);
            assert(bsp_usb_cdc_get_status().rx_available == 1024);
            assert(bsp_usb_cdc_get_status().tx_pending == 1024);
        }
        seed = seed * 1664525U + 1013904223U;
        if (RX.pending && sent < sizeof(payload)) {
            size_t n = step < 32 ? 64U : 1U + ((seed >> 16) & 63U);
            if (n > sizeof(payload) - sent) {
                n = sizeof(payload) - sent;
            }
            host_out(1, payload + sent, n);
            sent += n;
        }
        app_usb_echo_process();
        bsp_usb_cdc_process();
        if (step >= 32 && TX.pending && (seed >> 30) == 0) {
            size_t n = TX.size;
            assert((n == 0) == expect_zlp && n <= 256 && received + n <= sent);
            host_in(1, payload + received, n);
            expect_zlp = n && n % 64 == 0;
            received += n;
        }
        if (received == sizeof(payload) && !expect_zlp) {
            assert_empty();
            return;
        }
    }
    assert(!"stream stalled");
}

int main(void)
{
    for (unsigned i = 0; i < sizeof(stream); ++i) {
        stream[i] = (uint8_t)(i * 73 + i / 251);
    }
    assert(!bsp_usb_cdc_ready() && !host_irq_enabled);
    MX_USB_DEVICE_Init();
    assert(!pcd.Init.vbus_sensing_enable && pcd.Init.speed == PCD_SPEED_FULL);
    assert(pcd.Init.phy_itface == PCD_PHY_EMBEDDED && pcd.Init.dev_endpoints == 4);
    assert(!pcd.Init.dma_enable && !pcd.Init.Sof_enable && !pcd.Init.low_power_enable && !pcd.Init.lpm_enable);
    assert(!bsp_usb_cdc_ready() && bsp_usb_cdc_write(stream, 1) == BSP_USB_CDC_OFFLINE);
    assert(CDC_Transmit_FS(stream, 1) == USBD_FAIL);
    IRQ(HAL_PCD_SuspendCallback(&pcd)); /* 先上电，后插 USB */
    assert(!pcd.phy_stopped && !bsp_usb_cdc_ready());
    enumerate();
    test_control();
    test_rx();
    test_tx();
    test_write_some();
    test_session();
    test_guide_ping();
    test_guide_outputs();
    puts("USB guide examples passed (text, log, session export, PING/PONG, VOFA+ JustFloat)");
    test_irq();
    test_lifecycle();
    test_echo();
    test_stream();
    puts("USB CDC stack tests passed (enumeration, control, queues, ZLP, IRQ, sessions, 8197-byte TX, 131137-byte "
         "echo)");
    return 0;
}

/* 不链接 CubeMX 或 ST 协议栈。让异常恰好落在两次公共 API 调用之间。 */
#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "app_usb_echo.h"
#include "bsp_usb_cdc_if.h"
#include "stm32f4xx.h"

uint32_t host_ipsr;
bool host_irq_enabled = true;

static bool online;
static bool rx_ok;
static bool tx_busy;
static bool tx_ok;
static uint8_t tx_buffer[13];
static uint16_t tx_len;
static unsigned rx_attempts;
static unsigned tx_attempts;

static bool mock_configured(void)
{
    return online;
}

static bool mock_arm_rx(void)
{
    assert(host_ipsr != 0U || !host_irq_enabled);
    ++rx_attempts;
    return rx_ok;
}

static uint8_t *mock_tx_buffer(void)
{
    assert(!host_irq_enabled && tx_len == 0U);
    return tx_busy ? NULL : tx_buffer;
}

static bool mock_start_tx(uint16_t len)
{
    assert(!host_irq_enabled && len > 0U && len <= sizeof(tx_buffer));
    ++tx_attempts;
    if (tx_ok) {
        tx_len = len;
    }
    return tx_ok;
}

/* 刻意与实板的 64 / 256 不同，检查 BSP 是否还暗中依赖 Cube 的缓冲区尺寸。 */
static const bsp_usb_cdc_port_t port = {
    .rx_packet_size = 8U,
    .tx_capacity = sizeof(tx_buffer),
    .configured = mock_configured,
    .arm_rx = mock_arm_rx,
    .tx_buffer = mock_tx_buffer,
    .start_tx = mock_start_tx,
};

static const uint8_t old_data[] = {0U, 1U, 2U, 3U, 4U};
static const uint8_t new_data[] = {8U, 7U, 6U};

static void connect_port(void)
{
    online = true;
    rx_ok = true;
    tx_busy = false;
    tx_ok = true;
    tx_len = 0U;
    host_ipsr = OTG_FS_IRQn + 16U;
    assert(bsp_usb_cdc_attach(&port));
    host_ipsr = 0U;
}

static void send_out(const uint8_t *data, uint32_t len)
{
    host_ipsr = OTG_FS_IRQn + 16U;
    bsp_usb_cdc_rx_complete(data, len);
    host_ipsr = 0U;
}

static void expect_in(const uint8_t *expected, size_t len)
{
    bsp_usb_cdc_process();
    assert(tx_len == len && memcmp(tx_buffer, expected, len) == 0);
    tx_len = 0U;
    host_ipsr = OTG_FS_IRQn + 16U;
    bsp_usb_cdc_tx_complete();
    host_ipsr = 0U;
}

typedef enum { SUSPEND, RECONNECT } event_t;
static event_t event;
static unsigned unlocks_to_event;

void host_irq_unlocked(void)
{
    if (unlocks_to_event == 0U || --unlocks_to_event != 0U) {
        return;
    }
    assert(host_irq_enabled && host_ipsr == 0U);
    if (event == SUSPEND) {
        online = false;
    } else {
        bsp_usb_cdc_detach();
        connect_port();
        send_out(new_data, sizeof(new_data));
    }
}

static void test_port_contract(void)
{
    bsp_usb_cdc_port_t bad = port;
    assert(!bsp_usb_cdc_attach(NULL));
    bad.start_tx = NULL;
    assert(!bsp_usb_cdc_attach(&bad));
    bad = port;
    bad.rx_packet_size = BSP_USB_CDC_QUEUE_SIZE + 1U;
    assert(!bsp_usb_cdc_attach(&bad));
    assert(!bsp_usb_cdc_ready() && bsp_usb_cdc_get_status().session_id == 0U);
    connect_port();
    assert(bsp_usb_cdc_ready() && bsp_usb_cdc_get_status().session_id != 0U);

    /* 首次 OUT 由协议栈挂接。后续重挂失败时，已收到的数据仍应能被读走。 */
    assert(rx_attempts == 0U);
    rx_ok = false;
    send_out(old_data, sizeof(old_data));
    assert(rx_attempts == 1U && bsp_usb_cdc_get_status().rx_paused);
    uint8_t dst[8] = {0};
    assert(bsp_usb_cdc_read(dst, sizeof(dst)) == sizeof(old_data));
    assert(memcmp(dst, old_data, sizeof(old_data)) == 0);
    bsp_usb_cdc_process();
    assert(rx_attempts == 2U && bsp_usb_cdc_get_status().rx_paused);
    rx_ok = true;
    bsp_usb_cdc_process();
    bsp_usb_cdc_process();
    assert(rx_attempts == 3U && !bsp_usb_cdc_get_status().rx_paused);

    /* 即使最后一包很短，也必须留出端口声明的完整 8 字节才可以恢复。 */
    for (size_t i = 0U; i < BSP_USB_CDC_QUEUE_SIZE / 8U; ++i) {
        send_out(dst, sizeof(dst));
    }
    assert(bsp_usb_cdc_get_status().rx_paused);
    assert(bsp_usb_cdc_read(dst, 7U) == 7U);
    bsp_usb_cdc_process();
    assert(bsp_usb_cdc_get_status().rx_paused);
    assert(bsp_usb_cdc_read(dst, 1U) == 1U);
    bsp_usb_cdc_process();
    assert(!bsp_usb_cdc_get_status().rx_paused);
    bsp_usb_cdc_detach();
    send_out(old_data, sizeof(old_data));
    assert(bsp_usb_cdc_get_status().rx_available == 0U);
}

static void test_failed_submission(void)
{
    connect_port();
    uint8_t src[31];
    for (size_t i = 0U; i < sizeof(src); ++i) {
        src[i] = (uint8_t)i;
    }
    assert(bsp_usb_cdc_write(src, sizeof(src)) == BSP_USB_CDC_OK);
    tx_busy = true;
    memset(tx_buffer, 0xAA, sizeof(tx_buffer));
    bsp_usb_cdc_process();
    assert(tx_attempts == 0U && tx_len == 0U && tx_buffer[0] == 0xAA);
    tx_busy = false;
    tx_ok = false;
    bsp_usb_cdc_process();
    assert(tx_attempts == 1U && tx_len == 0U);
    bsp_usb_cdc_tx_complete(); /* 无在途数据的额外回调不能消费队头。 */
    bsp_usb_cdc_status_t status = bsp_usb_cdc_get_status();
    assert(status.tx_pending == sizeof(src) && status.tx_in_flight == 0U);
    tx_ok = true;
    bsp_usb_cdc_process();
    bsp_usb_cdc_process();
    assert(tx_attempts == 2U && bsp_usb_cdc_get_status().tx_in_flight == sizeof(tx_buffer));
    expect_in(src, 13U);
    expect_in(src + 13U, 13U);
    expect_in(src + 26U, 5U);
    assert(tx_attempts == 4U && bsp_usb_cdc_get_status().tx_pending == 0U);
}

static void test_echo_interleaving(void)
{
    /* 第一次解锁发生在 get_status 之后，第二次在 read_session 之后。 */
    for (unsigned position = 1U; position <= 2U; ++position) {
        connect_port();
        send_out(old_data, sizeof(old_data));
        event = RECONNECT;
        unlocks_to_event = position;
        app_usb_echo_process();
        assert(unlocks_to_event == 0U);
        bsp_usb_cdc_status_t status = bsp_usb_cdc_get_status();
        assert(status.rx_available == sizeof(new_data) && status.tx_pending == 0U);
        app_usb_echo_process();
        expect_in(new_data, sizeof(new_data));
        assert(bsp_usb_cdc_get_status().tx_pending == 0U);
    }

    for (unsigned reconnect = 0U; reconnect < 2U; ++reconnect) {
        connect_port();
        send_out(old_data, sizeof(old_data));
        event = SUSPEND;
        unlocks_to_event = 2U;
        app_usb_echo_process();
        assert(!online && !bsp_usb_cdc_ready() && bsp_usb_cdc_get_status().rx_available == 0U);
        app_usb_echo_process();
        if (reconnect != 0U) {
            connect_port();
            send_out(new_data, sizeof(new_data));
            app_usb_echo_process();
            expect_in(new_data, sizeof(new_data));
        } else {
            online = true;
            app_usb_echo_process();
            expect_in(old_data, sizeof(old_data));
        }
        app_usb_echo_process();
        assert(bsp_usb_cdc_get_status().tx_pending == 0U);
    }
}

int main(void)
{
    test_port_contract();
    test_failed_submission();
    test_echo_interleaving();
    puts("USB port tests passed (no ST headers, backpressure, failed submit, suspend and reconnect between API calls)");
    return 0;
}

/**
 * @file    app_usb_echo.c
 * @brief   用公共接口示范如何处理背压、挂起和快速重连。常规固件不调用此实验。
 */
#include "app_usb_echo.h"

#include "bsp_usb_cdc.h"

/* 这是单轮处理预算，USB 分包由底层完成。 */
#define APP_USB_ECHO_CHUNK_SIZE 64U

void app_usb_echo_process(void)
{
    /* 限制单轮工作量。主机可能在 read 与 write 之间挂起，需要保留已读的字节。 */
    static uint8_t pending[APP_USB_ECHO_CHUNK_SIZE];
    static size_t pending_len;
    static uint32_t session_id;

    bsp_usb_cdc_status_t status = bsp_usb_cdc_get_status();
    if (session_id != status.session_id) {
        session_id = status.session_id;
        pending_len = 0U;
    }
    if (!status.ready || status.tx_free == 0U) {
        return;
    }

    if (pending_len == 0U) {
        size_t capacity = status.tx_free < sizeof(pending) ? status.tx_free : sizeof(pending);
        pending_len = bsp_usb_cdc_read_session(session_id, pending, capacity);
    }
    if (pending_len != 0U) {
        /* 会话在任意两次调用之间都可能变化。只有同一会话的暂时失败值得重试。 */
        bsp_usb_cdc_result_t result = bsp_usb_cdc_write_session(session_id, pending, pending_len);
        if (result != BSP_USB_CDC_BUSY && result != BSP_USB_CDC_OFFLINE) {
            pending_len = 0U;
        }
    }
}

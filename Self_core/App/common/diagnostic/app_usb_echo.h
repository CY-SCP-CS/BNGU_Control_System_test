/**
 * @file    app_usb_echo.h
 * @brief   USB CDC 独占回显实验，仅供台架验证。
 */
#ifndef APP_USB_ECHO_H
#define APP_USB_ECHO_H

/** @brief 每轮尝试原样返回至多 64 字节，与主循环的 bsp_usb_cdc_process() 配合使用。 */
void app_usb_echo_process(void);

#endif

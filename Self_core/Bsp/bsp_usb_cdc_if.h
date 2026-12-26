/* 仅供 CubeMX 的 usbd_cdc_if.c 在 USB 回调内使用。应用包含 bsp_usb_cdc.h。 */
#ifndef BSP_USB_CDC_IF_H
#define BSP_USB_CDC_IF_H

#include "bsp_usb_cdc.h"

void bsp_usb_cdc_reset(void);
void bsp_usb_cdc_rx_complete(const uint8_t *data, uint32_t len);
void bsp_usb_cdc_tx_complete(void);
void bsp_usb_cdc_set_control_lines(uint16_t value);
void bsp_usb_cdc_set_line_coding(const uint8_t *data);
void bsp_usb_cdc_get_line_coding(uint8_t *data);

#endif

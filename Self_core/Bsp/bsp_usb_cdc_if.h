/**
 * @file    bsp_usb_cdc_if.h
 * @brief   USB CDC 适配层与 BSP 的私有契约。业务端只包含 bsp_usb_cdc.h。
 *
 * 适配层持有 USB 设备、端点和缓冲区，BSP 负责队列和会话。下列操作只能在
 * USB 回调或屏蔽 OTG_FS 的临界区执行，不能阻塞，也不能同步回调完成事件。
 */
#ifndef BSP_USB_CDC_IF_H
#define BSP_USB_CDC_IF_H

#include "bsp_usb_cdc.h"

#define BSP_USB_CDC_LINE_CODING_SIZE 7U

typedef struct {
    uint16_t rx_packet_size;        /**< OUT 端点最大包长。 */
    uint16_t tx_capacity;           /**< 一次提交可用的连续缓冲区长度。 */
    bool (*configured)(void);       /**< 已配置且未挂起。 */
    bool (*arm_rx)(void);           /**< 允许下一包 OUT，失败时主循环重试。 */
    uint8_t *(*tx_buffer)(void);    /**< 返回可写的发送缓冲区，忙时返回 NULL。 */
    bool (*start_tx)(uint16_t len); /**< 提交该缓冲区，成功后由 tx_complete 归还。 */
} bsp_usb_cdc_port_t;

/** @brief 配置时绑定静态端口表并开启新会话。端口表及其缓冲区在整个会话内有效。 */
bool bsp_usb_cdc_attach(const bsp_usb_cdc_port_t *port);

/** @brief 类反初始化时解除绑定，取消尚未完成的收发。 */
void bsp_usb_cdc_detach(void);

/** @brief 把本次 OUT 的有效数据复制到 RX，并根据余量决定是否再次挂接端点。 */
void bsp_usb_cdc_rx_complete(const uint8_t *data, uint32_t len);

/** @brief 一整笔数据 IN 完成，包括必要的零长度包。 */
void bsp_usb_cdc_tx_complete(void);

/** @brief EP0 控制请求。线编码缓冲区由适配层预先校验为 7 字节。 */
void bsp_usb_cdc_set_control_lines(uint16_t value);
void bsp_usb_cdc_set_line_coding(const uint8_t *data);
void bsp_usb_cdc_get_line_coding(uint8_t *data);

#endif

/**
 * @file    bsp_usb_cdc.h
 * @brief   C 板 J7 虚拟串口，字节流，单主循环读写。
 *
 * CubeMX 的 MX_USB_DEVICE_Init() 已负责启动。每次主循环调用 process()。
 * 接口均不等待主机，不在控制中断中调用。复位或取消配置会清空两向队列。
 */
#ifndef BSP_USB_CDC_H
#define BSP_USB_CDC_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* RX、TX 各自独立的容量。TX 中包含正在传输的字节。 */
#define BSP_USB_CDC_QUEUE_SIZE 1024U

#ifndef BNGU_USB_CDC_ECHO
#define BNGU_USB_CDC_ECHO 0
#endif

typedef enum {
    BSP_USB_CDC_OK = 0,
    BSP_USB_CDC_BUSY,     /* 空间不足，未写入任何字节 */
    BSP_USB_CDC_OFFLINE,  /* 尚未配置、已取消配置或总线挂起 */
    BSP_USB_CDC_INVALID   /* 参数无效、单次超出容量或在中断中调用 */
} bsp_usb_cdc_result_t;

typedef struct {
    uint16_t rx_available;
    uint16_t tx_pending;
    bool ready;
    bool dtr;
    bool rts;
    /* 主机请求的 Line Coding，仅作记录，不修改 USART 或 USB 时钟。 */
    uint32_t baud_rate;
    uint8_t stop_bits;  /* CDC 编码 0/1/2 分别代表 1/1.5/2 个停止位 */
    uint8_t parity;
    uint8_t data_bits;
} bsp_usb_cdc_status_t;

/** 主循环服务，每次最多发起一笔 IN 传输，必要时恢复 OUT 接收。 */
void bsp_usb_cdc_process(void);

#if BNGU_USB_CDC_ECHO
/** 仅回显固件使用。一次最多转移一个全速包，发送队列满时保留原数据。 */
void bsp_usb_cdc_echo_step(void);
#endif

/** 已有可用的 USB 配置。不能由此判断串口软件是否打开或电缆是否在位。 */
bool bsp_usb_cdc_ready(void);

/** 一致的队列和控制线快照。在中断中调用返回全零。 */
bsp_usb_cdc_status_t bsp_usb_cdc_get_status(void);

/** 最多读取 capacity 字节，返回实际长度。无数据、离线、参数无效或中断中返回 0。 */
size_t bsp_usb_cdc_read(uint8_t *dst, size_t capacity);

/**
 * 整段复制入队，成功后调用者可以立即复用 src。成功只表示入队。
 * len 取 1..BSP_USB_CDC_QUEUE_SIZE。失败不改变队列，BUSY 时留待后续循环重试。
 */
bsp_usb_cdc_result_t bsp_usb_cdc_write(const uint8_t *src, size_t len);

#ifdef __cplusplus
}
#endif

#endif

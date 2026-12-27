/**
 * @file    bsp_usb_cdc.h
 * @brief   C 板 J7 的 USB CDC-ACM 字节流接口。
 *
 * @note    MX_USB_DEVICE_Init() 启动协议栈。所有接口由同一主循环或同一任务调用，
 *          不等待主机，不在中断中使用。主循环每轮调用一次 bsp_usb_cdc_process()。
 * @note    RX、TX 为独立队列。总线复位或取消配置会丢弃未完成的数据，挂起时保留。
 *          USB 包和读写调用都不提供业务帧边界，由上层负责组帧和确认。
 */
#ifndef BSP_USB_CDC_H
#define BSP_USB_CDC_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** 每个方向的队列容量，单位为字节。 */
#define BSP_USB_CDC_QUEUE_SIZE 1024U

/** 整段发送结果。仅 OK 会改变队列。 */
typedef enum {
    BSP_USB_CDC_OK = 0,  /**< 整段已复制，可立即复用源内存。 */
    BSP_USB_CDC_BUSY,    /**< 可用空间不足，稍后再试。 */
    BSP_USB_CDC_OFFLINE, /**< 未配置或已挂起。 */
    BSP_USB_CDC_INVALID, /**< 参数无效、长度越界或从中断调用。 */
    BSP_USB_CDC_STALE    /**< 指定的 USB 会话已结束。 */
} bsp_usb_cdc_result_t;

/** 在同一个临界区内获取的快照。容量以字节计，读取后随时可能变化。 */
typedef struct {
    uint16_t rx_available; /**< 可读字节数。 */
    uint16_t tx_pending;   /**< 已入队但尚未完成的字节数，含 tx_in_flight。 */
    bool ready;            /**< 配置有效且未挂起。 */
    bool dtr;              /**< 主机设置的 DTR，不参与收发判定。 */
    bool rts;              /**< 主机设置的 RTS。 */
    uint32_t baud_rate;    /**< CDC 线编码，仅记录主机请求，不改变硬件时钟。 */
    uint8_t stop_bits;     /**< CDC 编码 0、1、2 对应 1、1.5、2 个停止位。 */
    uint8_t parity;        /**< 0 无、1 奇、2 偶、3 Mark、4 Space。 */
    uint8_t data_bits;     /**< 主机请求的数据位数。 */
    uint32_t session_id;   /**< 0 表示无配置。重新配置会换号，挂起和恢复保留原值。 */
    uint16_t tx_free;      /**< 剩余存储空间。即使有空间，也必须在 ready 时才能写入。 */
    uint16_t tx_in_flight; /**< 已提交给 USB，尚未收到整笔完成回调的字节数。 */
    bool rx_paused;        /**< OUT 正等待队列腾出空间或重新提交接收。 */
} bsp_usb_cdc_status_t;

/** @brief 必要时恢复 OUT 接收，最多提交一笔 IN 传输。中断中调用无操作。 */
void bsp_usb_cdc_process(void);

/** @return 当前是否允许读写。无法判断主机软件是否已打开串口，中断中返回 false。 */
bool bsp_usb_cdc_ready(void);

/** @return 队列、会话和控制线的一致快照。中断中返回全零。 */
bsp_usb_cdc_status_t bsp_usb_cdc_get_status(void);

/**
 * @brief  从 RX 队头取出最多 capacity 字节，不追加字符串终止符。
 * @param  dst      目标缓冲区。
 * @param  capacity 缓冲区可容纳的字节数。
 * @return 实际读出长度。空队列、离线、无效参数或中断调用均返回 0。
 */
size_t bsp_usb_cdc_read(uint8_t *dst, size_t capacity);

/**
 * @brief  整段复制入 TX，适合命令、响应和短帧。成功只表示入队。
 * @param  src 发送数据，可以包含零字节。
 * @param  len 字节数，范围为 1 到 BSP_USB_CDC_QUEUE_SIZE。
 * @return OK、BUSY、OFFLINE 或 INVALID。失败时没有任何字节入队。
 */
bsp_usb_cdc_result_t bsp_usb_cdc_write(const uint8_t *src, size_t len);

/**
 * @brief  尽量写入一段连续字节，适合长日志。允许 len 大于队列容量。
 * @param  src 尚未发送的数据起点。
 * @param  len 剩余字节数。
 * @return 本次复制的前缀长度。队满、离线、无效参数或中断调用均返回 0。
 * @note   下轮只重试尚未接受的后缀。跨多次调用时，若数据属于特定主机，
 *         请按照 tx_free 分段并改用 bsp_usb_cdc_write_session()。
 */
size_t bsp_usb_cdc_write_some(const uint8_t *src, size_t len);

/**
 * @brief  仅从指定会话读数据，防止读走重新枚举后的首包。
 * @param  session_id 从 get_status() 取得的非零会话号。
 * @param  dst        目标缓冲区。
 * @param  capacity   目标容量，单位为字节。
 * @return 约定同 read()。会话号为 0 或已失效时也返回 0，不消耗数据。
 */
size_t bsp_usb_cdc_read_session(uint32_t session_id, uint8_t *dst, size_t capacity);

/**
 * @brief  仅向指定会话整段写入，适合回复命令和分段传输。
 * @param  session_id 接收命令或开始传输时保存的非零会话号。
 * @param  src        发送数据。
 * @param  len        字节数，范围同 write()。
 * @return 约定同 write()。会话号为 0 返回 INVALID，会话结束返回 STALE。
 *         同一会话暂时挂起返回 OFFLINE，可在恢复后重试。
 */
bsp_usb_cdc_result_t bsp_usb_cdc_write_session(uint32_t session_id, const uint8_t *src, size_t len);

#ifdef __cplusplus
}
#endif

#endif

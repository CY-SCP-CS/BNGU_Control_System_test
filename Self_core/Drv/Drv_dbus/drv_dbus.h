/**
 * @file    drv_dbus.h
 * @brief   DBUS 遥控器数据解码 (纯逻辑层)
 * @note    不依赖 BSP / HAL, 输入 18 字节原始数据, 输出解码后的遥控数据
 */
#ifndef DRV_DBUS_H
#define DRV_DBUS_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define DRV_DBUS_BUFFER_SIZE     18
#define DRV_DBUS_CHANNEL_CENTER 1024
#define DRV_DBUS_CHANNEL_RANGE  660
#define DRV_DBUS_SWITCH_UP      1U
#define DRV_DBUS_SWITCH_DOWN    2U
#define DRV_DBUS_SWITCH_MIDDLE  3U

#ifndef DRV_DBUS_TIMEOUT_MS
#define DRV_DBUS_TIMEOUT_MS     100U
#endif

/* 不使用的输入不用绑定。 */
typedef enum {
    RC_NONE = 0,
    RC_CH0, RC_CH1, RC_CH2, RC_CH3,
    RC_WHEEL, RC_S1, RC_S2
} drv_dbus_input_t;

typedef enum {
    DRV_DBUS_WAITING = 0, /* 尚无接收事件 */
    DRV_DBUS_INVALID,     /* 帧长、数据或接收链路异常 */
    DRV_DBUS_VALID,       /* 收到完整的 DBUS 帧 */
    DRV_DBUS_TIMEOUT      /* 最近一次接收事件距今已达超时阈值 */
} drv_dbus_rx_status_t;

/**
 * @brief  DBUS 解码数据结构
 */
typedef struct {
    struct {
        uint16_t ch[4];         /* 摇杆原始值，正常范围 364~1684 */
        uint8_t  s1;            /* 拨轮开关 S1 (1=上, 2=下, 3=中) */
        uint8_t  s2;            /* 拨轮开关 S2 */
        uint16_t rolling_wheel; /* 滚轮 */
    } rc;

    struct {
        int16_t  x;             /* 鼠标 X 位移 (像素) */
        int16_t  y;             /* 鼠标 Y 位移 */
        int16_t  z;             /* 鼠标滚轮 */
        uint8_t  left;          /* 鼠标左键 (0=松开, 1=按下) */
        uint8_t  right;         /* 鼠标右键 */
    } mouse;

    struct {
        uint8_t w;              /* W 键 */
        uint8_t s;              /* S 键 */
        uint8_t a;              /* A 键 */
        uint8_t d;              /* D 键 */
        uint8_t q;              /* Q 键 */
        uint8_t e;              /* E 键 */
        uint8_t shift;          /* Shift 键 */
        uint8_t ctrl;           /* Ctrl 键 */
    } keyboard;
} drv_dbus_data_t;

/**
 * @brief  解码 DBUS 18 字节原始数据
 * @param  buffer  串口 DMA 接收缓冲区 (18 bytes)
 * @param  data    解码结果输出
 */
void drv_dbus_decode(const uint8_t buffer[DRV_DBUS_BUFFER_SIZE],
                     drv_dbus_data_t *data);

/** 一行绑定一个 float 变量，例如 {RC_CH0, &speed, 3.0f}。负满幅值可反向。 */
typedef struct {
    drv_dbus_input_t input;
    volatile float *target;
    float scale;
} drv_dbus_binding_t;

/** 任意摇杆或滚轮返回 [-1,1]，拨杆上/中/下返回 +1/0/-1。无输入返回 0。 */
float drv_dbus_value(const drv_dbus_data_t *data, drv_dbus_input_t input);

/* C11 只给数组自动计数。指针用显式长度接口，避免 sizeof(指针) 把绑定数算成零。 */
#ifdef __cplusplus
#define DRV_DBUS_TABLE_COUNT(table) (sizeof(table) / sizeof((table)[0]))
#else
#define DRV_DBUS_TABLE_COUNT(table) \
    (_Generic(&(table), drv_dbus_binding_t (*)[]: sizeof(table), \
                 const drv_dbus_binding_t (*)[]: sizeof(table)) / sizeof(drv_dbus_binding_t))
#endif

/** 使用已有快照。传数组用 DRV_DBUS_APPLY，传指针时显式给出长度。NULL 帧会将目标清零。 */
void drv_dbus_apply(const drv_dbus_data_t *data, const drv_dbus_binding_t *bindings, size_t count);
#define DRV_DBUS_APPLY(data, table) drv_dbus_apply((data), (table), DRV_DBUS_TABLE_COUNT(table))

/** 依次填写上、中、下挡。摇杆和滚轮按正负半行程分挡。无输入返回 0。 */
int32_t drv_dbus_select(const drv_dbus_data_t *data, drv_dbus_input_t input,
                        int32_t up, int32_t middle, int32_t down);
float drv_dbus_selectf(const drv_dbus_data_t *data, drv_dbus_input_t input,
                       float up, float middle, float down);

/* C11 在编译期按三个挡位的公共类型选择函数。任一挡含小数则用 float，纯整数保持 int32_t。 */
#ifndef __cplusplus
#define drv_dbus_select(data, input, up, middle, down)                          \
    _Generic((up) + (middle) + (down),                                         \
             float: drv_dbus_selectf, double: drv_dbus_selectf,                 \
             long double: drv_dbus_selectf, default: drv_dbus_select)           \
        ((data), (input), (up), (middle), (down))
#endif

/** 需要死区时用此接口。deadzone 为 0..659，cut_only 为 true 时保留死区外原斜率。 */
bool drv_dbus_read_axis(const drv_dbus_data_t *data, drv_dbus_input_t input,
                        uint16_t deadzone, bool cut_only, float *value);

// ─── Port: BSP 适配 ─────────────────────────────

/**
 * @brief  初始化 DBUS (UART DMA + IDLE 中断)
 * @note   挂接 USART3 + DMA, 硬编码硬件映射
 */
void drv_dbus_port_init(void);

/**
 * @brief  原子读取接收状态和最近一帧。仅 VALID 时返回数据，其余状态清零。
 * @param  data    调用方拥有的快照，允许 NULL。
 * @param  age_ms  最近接收事件距今的毫秒数，WAITING 时为 UINT32_MAX，允许 NULL。
 */
drv_dbus_rx_status_t drv_dbus_port_read_snapshot(drv_dbus_data_t *data, uint32_t *age_ms);

/**
 * @brief  一次读取当前帧并写入绑定表，返回接收状态。表和指针均不在驱动内保存。
 */
drv_dbus_rx_status_t drv_dbus_port_apply(const drv_dbus_binding_t *bindings, size_t count);

/** 取帧并应用数组。需要判断状态时使用 DRV_DBUS_UPDATE(table) == DRV_DBUS_VALID。 */
#define DRV_DBUS_UPDATE(table) drv_dbus_port_apply((table), DRV_DBUS_TABLE_COUNT(table))

/**
 * @brief  获取最近的原始 DBUS 帧，各通道保持线上原值。
 * @return 主循环只读快照，下一次调用时更新。等待、异常或超时返回 NULL。
 */
const drv_dbus_data_t *drv_dbus_port_get_data(void);

#endif

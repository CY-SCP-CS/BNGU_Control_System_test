#pragma once

#include "stm32f4xx.h"

#define UNUSED(x) ((void)(x))
#define DISABLE 0
#define USB_OTG_FS 1
#define PCD_SPEED_HIGH 0
#define PCD_SPEED_FULL 3
#define PCD_PHY_EMBEDDED 2
#define GPIOA 1
#define GPIO_AF10_OTG_FS 10
#define GPIO_PIN_11 (1U << 11)
#define GPIO_PIN_12 (1U << 12)
#define GPIO_MODE_AF_PP 2
#define GPIO_NOPULL 0
#define GPIO_SPEED_FREQ_VERY_HIGH 3
#define __HAL_RCC_GPIOA_CLK_ENABLE() ((void)0)
#define __HAL_RCC_USB_OTG_FS_CLK_ENABLE() ((void)0)
#define __HAL_RCC_USB_OTG_FS_CLK_DISABLE() ((void)0)
#define __HAL_PCD_GATE_PHYCLOCK(p) ((p)->phy_stopped = true)
#define __HAL_PCD_UNGATE_PHYCLOCK(p) ((p)->phy_stopped = false)
#define HAL_NVIC_SetPriority(n,pr,sub) assert((n) == OTG_FS_IRQn && (pr) == 2 && (sub) == 0)
#define HAL_NVIC_EnableIRQ NVIC_EnableIRQ
#define HAL_NVIC_DisableIRQ NVIC_DisableIRQ
#define HAL_Delay(ms) assert(!"Unexpected blocking wait")
typedef struct { uint32_t Pin, Mode, Pull, Speed, Alternate; } GPIO_InitTypeDef;
#define HAL_GPIO_Init(port, g) assert((port) == GPIOA && (g)->Pin == (GPIO_PIN_11 | GPIO_PIN_12) && (g)->Alternate == 10)
#define HAL_GPIO_DeInit(port, pins) ((void)0)
#define SCB_SCR_SLEEPDEEP_Msk 4U
#define SCB_SCR_SLEEPONEXIT_Msk 2U
#define SCB (&(struct { uint32_t SCR; }){0})

typedef enum { HAL_OK, HAL_ERROR, HAL_BUSY, HAL_TIMEOUT } HAL_StatusTypeDef;
typedef struct {
    uint8_t *xfer_buff;
    uint32_t size, maxpacket;
    bool pending, is_stall;
} PCD_EPTypeDef;
typedef struct {
    unsigned Instance;
    bool phy_stopped;
    void *pData;
    struct {
        unsigned dev_endpoints, speed, dma_enable, phy_itface, Sof_enable;
        unsigned low_power_enable, lpm_enable, vbus_sensing_enable, use_dedicated_ep1;
    } Init;
    uint8_t Setup[8];
    PCD_EPTypeDef IN_ep[4], OUT_ep[4];
} PCD_HandleTypeDef;

void HAL_PCD_MspInit(PCD_HandleTypeDef *p);
void HAL_PCD_MspDeInit(PCD_HandleTypeDef *p);
void HAL_PCD_ResetCallback(PCD_HandleTypeDef *p);
void HAL_PCD_SuspendCallback(PCD_HandleTypeDef *p);
void HAL_PCD_ResumeCallback(PCD_HandleTypeDef *p);
void HAL_PCD_DisconnectCallback(PCD_HandleTypeDef *p);
void HAL_PCD_SetupStageCallback(PCD_HandleTypeDef *p);
void HAL_PCD_DataInStageCallback(PCD_HandleTypeDef *p, uint8_t ep);
void HAL_PCD_DataOutStageCallback(PCD_HandleTypeDef *p, uint8_t ep);

#define HAL_PCD_Init(p) (HAL_PCD_MspInit(p), HAL_OK)
#define HAL_PCD_DeInit(p) (HAL_PCD_MspDeInit(p), HAL_OK)
#define HAL_PCD_Start(p) HAL_OK
#define HAL_PCD_Stop(p) HAL_OK
#define HAL_PCD_SetAddress(p,addr) HAL_OK
#define HAL_PCDEx_SetRxFiFo(p,n) assert((n) == 0x80)
#define HAL_PCDEx_SetTxFiFo(p,ep,n) assert(((ep) == 0 && (n) == 0x40) || ((ep) == 1 && (n) == 0x80))
#define HAL_PCD_EP_Flush(p,ep) HAL_OK

static inline PCD_EPTypeDef *host_ep(PCD_HandleTypeDef *p, uint8_t addr)
{
    unsigned id = addr & 0x7FU;
    assert(id < p->Init.dev_endpoints && id < 4);
    return (addr & 0x80U) ? &p->IN_ep[id] : &p->OUT_ep[id];
}

#define HAL_PCD_EP_Open(p,a,m,t) (host_ep(p,a)->maxpacket = (m), HAL_OK)
#define HAL_PCD_EP_Close(p,a) (*host_ep(p,a) = (PCD_EPTypeDef){0}, HAL_OK)
#define HAL_PCD_EP_SetStall(p,a) (host_ep(p,a)->is_stall = true, HAL_OK)
#define HAL_PCD_EP_ClrStall(p,a) (host_ep(p,a)->is_stall = false, HAL_OK)
#define HAL_PCD_EP_GetRxCount(p,a) (host_ep(p,a)->size)
#define HAL_PCD_EP_Receive(p,a,b,n) host_submit(p, a, b, n)
#define HAL_PCD_EP_Transmit(p,a,b,n) host_submit(p, (a) | 0x80U, b, n)

/* HAL 保留传输指针，主机完成回调之前不拷贝，也不允许覆盖在途数据。 */
static inline HAL_StatusTypeDef host_submit(PCD_HandleTypeDef *p, uint8_t addr, uint8_t *data, uint32_t n)
{
    PCD_EPTypeDef *ep = host_ep(p, addr);
    /* EP0 的 IN 每次只交给硬件一包。多包读取时，栈每包都重新允许提前结束。 */
    if (addr == 0x80 && n > ep->maxpacket) {
        n = ep->maxpacket;
    }
    if (addr == 0 && !n && ep->pending && !ep->size) {
        return HAL_OK;
    }
    assert(ep->maxpacket && !ep->pending && !ep->is_stall);
    assert(!n || data);
    ep->xfer_buff = data;
    ep->size = n;
    ep->pending = true;
    return HAL_OK;
}

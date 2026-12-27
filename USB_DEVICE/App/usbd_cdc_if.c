/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : usbd_cdc_if.c
  * @version        : v1.0_Cube
  * @brief          : Usb device for Virtual Com Port.
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "usbd_cdc_if.h"

/* USER CODE BEGIN INCLUDE */
#include "bsp_usb_cdc_if.h"
/* USER CODE END INCLUDE */

/* Private typedef -----------------------------------------------------------*/
/* Private define ------------------------------------------------------------*/
/* Private macro -------------------------------------------------------------*/

/* USER CODE BEGIN PV */
/* Private variables ---------------------------------------------------------*/

/* USER CODE END PV */

/** @addtogroup STM32_USB_OTG_DEVICE_LIBRARY
  * @brief Usb device library.
  * @{
  */

/** @addtogroup USBD_CDC_IF
  * @{
  */

/** @defgroup USBD_CDC_IF_Private_TypesDefinitions USBD_CDC_IF_Private_TypesDefinitions
  * @brief Private types.
  * @{
  */

/* USER CODE BEGIN PRIVATE_TYPES */

/* USER CODE END PRIVATE_TYPES */

/**
  * @}
  */

/** @defgroup USBD_CDC_IF_Private_Defines USBD_CDC_IF_Private_Defines
  * @brief Private defines.
  * @{
  */

/* USER CODE BEGIN PRIVATE_DEFINES */
/* F4 非 DMA FIFO 按 32 位读写。尾包不足一字时，最后一次访问也须在数组内。 */
_Static_assert(APP_RX_DATA_SIZE >= CDC_DATA_FS_OUT_PACKET_SIZE, "CDC RX buffer must fit a packet");
_Static_assert(BSP_USB_CDC_QUEUE_SIZE >= CDC_DATA_FS_OUT_PACKET_SIZE, "CDC RX queue must fit a packet");
_Static_assert(APP_TX_DATA_SIZE > 0U && APP_TX_DATA_SIZE <= UINT16_MAX && APP_TX_DATA_SIZE % 4U == 0U,
               "CDC TX buffer must contain whole words");
/* USER CODE END PRIVATE_DEFINES */

/**
  * @}
  */

/** @defgroup USBD_CDC_IF_Private_Macros USBD_CDC_IF_Private_Macros
  * @brief Private macros.
  * @{
  */

/* USER CODE BEGIN PRIVATE_MACRO */

/* USER CODE END PRIVATE_MACRO */

/**
  * @}
  */

/** @defgroup USBD_CDC_IF_Private_Variables USBD_CDC_IF_Private_Variables
  * @brief Private variables.
  * @{
  */
/* Create buffer for reception and transmission           */
/* It's up to user to redefine and/or remove those define */
/** Received data over USB are stored in this buffer      */
uint8_t UserRxBufferFS[APP_RX_DATA_SIZE];

/** Data to send over USB CDC are stored in this buffer   */
uint8_t UserTxBufferFS[APP_TX_DATA_SIZE];

/* USER CODE BEGIN PRIVATE_VARIABLES */

/* USER CODE END PRIVATE_VARIABLES */

/**
  * @}
  */

/** @defgroup USBD_CDC_IF_Exported_Variables USBD_CDC_IF_Exported_Variables
  * @brief Public variables.
  * @{
  */

extern USBD_HandleTypeDef hUsbDeviceFS;

/* USER CODE BEGIN EXPORTED_VARIABLES */

/* USER CODE END EXPORTED_VARIABLES */

/**
  * @}
  */

/** @defgroup USBD_CDC_IF_Private_FunctionPrototypes USBD_CDC_IF_Private_FunctionPrototypes
  * @brief Private functions declaration.
  * @{
  */

static int8_t CDC_Init_FS(void);
static int8_t CDC_DeInit_FS(void);
static int8_t CDC_Control_FS(uint8_t cmd, uint8_t* pbuf, uint16_t length);
static int8_t CDC_Receive_FS(uint8_t* pbuf, uint32_t *Len);
static int8_t CDC_TransmitCplt_FS(uint8_t *pbuf, uint32_t *Len, uint8_t epnum);

/* USER CODE BEGIN PRIVATE_FUNCTIONS_DECLARATION */
static bool cdc_fs_configured(void);
static bool cdc_fs_arm_rx(void);
static uint8_t *cdc_fs_tx_buffer(void);
static bool cdc_fs_start_tx(uint16_t len);
/* USER CODE END PRIVATE_FUNCTIONS_DECLARATION */

/**
  * @}
  */

USBD_CDC_ItfTypeDef USBD_Interface_fops_FS =
{
  CDC_Init_FS,
  CDC_DeInit_FS,
  CDC_Control_FS,
  CDC_Receive_FS,
  CDC_TransmitCplt_FS
};

/* Private functions ---------------------------------------------------------*/
/**
  * @brief  Initializes the CDC media low layer over the FS USB IP
  * @retval USBD_OK if all operations are OK else USBD_FAIL
  */
static int8_t CDC_Init_FS(void)
{
  /* USER CODE BEGIN 3 */
  static const bsp_usb_cdc_port_t port = {
    .rx_packet_size = CDC_DATA_FS_OUT_PACKET_SIZE,
    .tx_capacity = sizeof(UserTxBufferFS),
    .configured = cdc_fs_configured,
    .arm_rx = cdc_fs_arm_rx,
    .tx_buffer = cdc_fs_tx_buffer,
    .start_tx = cdc_fs_start_tx,
  };

  /* ST 在 Init 返回后挂接首个 OUT。此处只登记静态缓冲区和当前会话。 */
  if (USBD_CDC_SetTxBuffer(&hUsbDeviceFS, UserTxBufferFS, 0U) != USBD_OK ||
      USBD_CDC_SetRxBuffer(&hUsbDeviceFS, UserRxBufferFS) != USBD_OK) {
    bsp_usb_cdc_detach();
    return USBD_FAIL;
  }
  return bsp_usb_cdc_attach(&port) ? USBD_OK : USBD_FAIL;
  /* USER CODE END 3 */
}

/**
  * @brief  DeInitializes the CDC media low layer
  * @retval USBD_OK if all operations are OK else USBD_FAIL
  */
static int8_t CDC_DeInit_FS(void)
{
  /* USER CODE BEGIN 4 */
  bsp_usb_cdc_detach();
  return USBD_OK;
  /* USER CODE END 4 */
}

/**
  * @brief  Manage the CDC class requests
  * @param  cmd: Command code
  * @param  pbuf: Buffer containing command data (request parameters)
  * @param  length: Number of data to be sent (in bytes)
  * @retval Result of the operation: USBD_OK if all operations are OK else USBD_FAIL
  */
static int8_t CDC_Control_FS(uint8_t cmd, uint8_t* pbuf, uint16_t length)
{
  /* USER CODE BEGIN 5 */
  switch (cmd) {
    case CDC_SET_LINE_CODING:
    case CDC_GET_LINE_CODING:
      if (pbuf == NULL || length != BSP_USB_CDC_LINE_CODING_SIZE) {
        return USBD_FAIL;
      }
      if (cmd == CDC_SET_LINE_CODING) {
        bsp_usb_cdc_set_line_coding(pbuf);
      } else {
        bsp_usb_cdc_get_line_coding(pbuf);
      }
      break;

    case CDC_SET_CONTROL_LINE_STATE:
      /* 无数据阶段时，ST 传入 SETUP 请求结构体，DTR 和 RTS 在 wValue 中。 */
      if (pbuf == NULL || length != 0U) {
        return USBD_FAIL;
      }
      bsp_usb_cdc_set_control_lines(((const USBD_SetupReqTypedef *)pbuf)->wValue);
      break;

    default:
      /* 本板没有物理串口桥，保留模板对其他类请求的默认行为。 */
      break;
  }
  return USBD_OK;
  /* USER CODE END 5 */
}

/**
  * @brief  Data received over USB OUT endpoint are sent over CDC interface
  *         through this function.
  *
  *         @note
  *         This function will issue a NAK packet on any OUT packet received on
  *         USB endpoint until exiting this function. If you exit this function
  *         before transfer is complete on CDC interface (ie. using DMA controller)
  *         it will result in receiving more data while previous ones are still
  *         not sent.
  *
  * @param  Buf: Buffer of data to be received
  * @param  Len: Number of data received (in bytes)
  * @retval Result of the operation: USBD_OK if all operations are OK else USBD_FAIL
  */
static int8_t CDC_Receive_FS(uint8_t* Buf, uint32_t *Len)
{
  /* USER CODE BEGIN 6 */
  if (Len == NULL || *Len > CDC_DATA_FS_OUT_PACKET_SIZE || (Buf == NULL && *Len != 0U)) {
    return USBD_FAIL;
  }
  bsp_usb_cdc_rx_complete(Buf, *Len);
  return (USBD_OK);
  /* USER CODE END 6 */
}

/**
  * @brief  CDC_Transmit_FS
  *         Data to send over USB IN endpoint are sent over CDC interface
  *         through this function.
  *         @note
  *
  *
  * @param  Buf: Buffer of data to be sent
  * @param  Len: Number of data to be sent (in bytes)
  * @retval USBD_OK if all operations are OK else USBD_FAIL or USBD_BUSY
  */
uint8_t CDC_Transmit_FS(uint8_t* Buf, uint16_t Len)
{
  uint8_t result = USBD_OK;
  /* USER CODE BEGIN 7 */
  /* 兼容 Cube 的发送入口，和 BSP 共用同一队列。USBD_OK 仅表示整段已复制。 */
  switch (bsp_usb_cdc_write(Buf, Len)) {
    case BSP_USB_CDC_OK:
      break;
    case BSP_USB_CDC_BUSY:
      result = USBD_BUSY;
      break;
    default:
      result = USBD_FAIL;
      break;
  }
  /* USER CODE END 7 */
  return result;
}

/**
  * @brief  CDC_TransmitCplt_FS
  *         Data transmitted callback
  *
  *         @note
  *         This function is IN transfer complete callback used to inform user that
  *         the submitted Data is successfully sent over USB.
  *
  * @param  Buf: Buffer of data to be received
  * @param  Len: Number of data received (in bytes)
  * @retval Result of the operation: USBD_OK if all operations are OK else USBD_FAIL
  */
static int8_t CDC_TransmitCplt_FS(uint8_t *Buf, uint32_t *Len, uint8_t epnum)
{
  uint8_t result = USBD_OK;
  /* USER CODE BEGIN 13 */
  UNUSED(Len);
  /* 数据端点和通知端点分开处理。ST 在必要的 ZLP 完成后才回调。 */
  if ((epnum & 0x7FU) == (CDC_IN_EP & 0x7FU) && Buf == UserTxBufferFS) {
    bsp_usb_cdc_tx_complete();
  }
  /* USER CODE END 13 */
  return result;
}

/* USER CODE BEGIN PRIVATE_FUNCTIONS_IMPLEMENTATION */
/* 所有设备句柄、CDC 类内部状态和 CubeMX 缓冲区的访问都留在适配层。 */
static bool cdc_fs_configured(void)
{
  return hUsbDeviceFS.dev_state == USBD_STATE_CONFIGURED && hUsbDeviceFS.pClassData != NULL;
}

static bool cdc_fs_arm_rx(void)
{
  return USBD_CDC_ReceivePacket(&hUsbDeviceFS) == USBD_OK;
}

static uint8_t *cdc_fs_tx_buffer(void)
{
  const USBD_CDC_HandleTypeDef *cdc = (const USBD_CDC_HandleTypeDef *)hUsbDeviceFS.pClassData;
  /* 必须在复制前检查 TxState，防止改写硬件正在读取的内容。 */
  return cdc != NULL && cdc->TxState == 0U ? UserTxBufferFS : NULL;
}

static bool cdc_fs_start_tx(uint16_t len)
{
  return USBD_CDC_SetTxBuffer(&hUsbDeviceFS, UserTxBufferFS, len) == USBD_OK &&
         USBD_CDC_TransmitPacket(&hUsbDeviceFS) == USBD_OK;
}
/* USER CODE END PRIVATE_FUNCTIONS_IMPLEMENTATION */

/**
  * @}
  */

/**
  * @}
  */

/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : usbd_cdc_if.c
  * @version        : v1.0_Cube
  * @brief          : USB 虚拟串口(VCP)设备接口层
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2024 STMicroelectronics.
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

/* USER CODE END INCLUDE */

/* 私有类型定义 --------------------------------------------------------------*/
/* 私有宏定义 ----------------------------------------------------------------*/
/* 私有宏 --------------------------------------------------------------------*/

/* USER CODE BEGIN PV */
/* 私有变量 ------------------------------------------------------------------*/
static USBCallback cdc_tx_cbk = NULL; // 预留
static USBCallback cdc_rx_cbk = NULL; // 用户接收回调,在USB中断上下文逐包触发
volatile uint32_t usb_rx_len = 0;     // 最近一次接收包字节数,与UserRxBufferHS配对使用
/* USER CODE END PV */

/** @addtogroup STM32_USB_OTG_DEVICE_LIBRARY
  * @brief USB OTG 设备库
  * @{
  */

/** @addtogroup USBD_CDC_IF
  * @{
  */

/** @defgroup USBD_CDC_IF_Private_TypesDefinitions USBD_CDC_IF_私有类型定义
  * @brief 私有类型.
  * @{
  */

/* USER CODE BEGIN PRIVATE_TYPES */

/* USER CODE END PRIVATE_TYPES */

/**
  * @}
  */

/** @defgroup USBD_CDC_IF_Private_Defines USBD_CDC_IF_私有宏定义
  * @brief 私有宏定义.
  * @{
  */

/* USER CODE BEGIN PRIVATE_DEFINES */
/* USER CODE END PRIVATE_DEFINES */

/**
  * @}
  */

/** @defgroup USBD_CDC_IF_Private_Macros USBD_CDC_IF_私有宏
  * @brief 私有宏.
  * @{
  */

/* USER CODE BEGIN PRIVATE_MACRO */

/* USER CODE END PRIVATE_MACRO */

/**
  * @}
  */

/** @defgroup USBD_CDC_IF_Private_Variables USBD_CDC_IF_私有变量
  * @brief 私有变量.
  * @{
  */

/* 收发缓冲区(用户可按需重定义大小) */
/* USB接收数据存入此缓冲区 */
uint8_t UserRxBufferHS[APP_RX_DATA_SIZE];

/* USB发送数据存入此缓冲区 */
uint8_t UserTxBufferHS[APP_TX_DATA_SIZE];

/* USER CODE BEGIN PRIVATE_VARIABLES */

/* USER CODE END PRIVATE_VARIABLES */

/**
  * @}
  */

/** @defgroup USBD_CDC_IF_Exported_Variables USBD_CDC_IF_导出变量
  * @brief 公共变量.
  * @{
  */

extern USBD_HandleTypeDef hUsbDeviceHS;

/* USER CODE BEGIN EXPORTED_VARIABLES */

/* USER CODE END EXPORTED_VARIABLES */

/**
  * @}
  */

/** @defgroup USBD_CDC_IF_Private_FunctionPrototypes USBD_CDC_IF_私有函数声明
  * @brief 私有函数声明.
  * @{
  */

static int8_t CDC_Init_HS(void);
static int8_t CDC_DeInit_HS(void);
static int8_t CDC_Control_HS(uint8_t cmd, uint8_t* pbuf, uint16_t length);
static int8_t CDC_Receive_HS(uint8_t* pbuf, uint32_t *Len);
static int8_t CDC_TransmitCplt_HS(uint8_t *pbuf, uint32_t *Len, uint8_t epnum);

/* USER CODE BEGIN PRIVATE_FUNCTIONS_DECLARATION */

/* USER CODE END PRIVATE_FUNCTIONS_DECLARATION */

/* USER CODE BEGIN PRIVATE_FUNCTIONS_IMPLEMENTATION_GLOBAL */
/**
 * @brief 注册用户收发回调并返回接收缓冲区指针
 *        MasterProcess通过本函数接管CDC接收数据流
 */
uint8_t *CDCInitRxbufferNcallback(USBCallback tx_cbk, USBCallback rx_cbk)
{
    cdc_tx_cbk = tx_cbk;
    cdc_rx_cbk = rx_cbk;
    return UserRxBufferHS;
}
/* USER CODE END PRIVATE_FUNCTIONS_IMPLEMENTATION_GLOBAL */

/**
  * @}
  */

/* USB CDC 类接口回调注册表,由USB设备库在相应事件时调用 */
USBD_CDC_ItfTypeDef USBD_Interface_fops_HS =
{
  CDC_Init_HS,
  CDC_DeInit_HS,
  CDC_Control_HS,
  CDC_Receive_HS,
  CDC_TransmitCplt_HS
};

/* 私有函数 ------------------------------------------------------------------*/

/**
  * @brief  在USB HS外设上初始化CDC底层
  * @retval 成功返回USBD_OK,否则USBD_FAIL
  */
static int8_t CDC_Init_HS(void)
{
  /* USER CODE BEGIN 8 */
  /* 设置应用层收发缓冲区 */
  USBD_CDC_SetTxBuffer(&hUsbDeviceHS, UserTxBufferHS, 0);
  USBD_CDC_SetRxBuffer(&hUsbDeviceHS, UserRxBufferHS);
  return (USBD_OK);
  /* USER CODE END 8 */
}

/**
  * @brief  反初始化CDC底层
  * @param  无
  * @retval 成功返回USBD_OK,否则USBD_FAIL
  */
static int8_t CDC_DeInit_HS(void)
{
  /* USER CODE BEGIN 9 */
  return (USBD_OK);
  /* USER CODE END 9 */
}

/**
  * @brief  处理CDC类请求(枚举阶段主机发来的控制传输)
  * @param  cmd: 请求命令码
  * @param  pbuf: 请求参数缓冲区
  * @param  length: 参数长度
  * @retval 成功返回USBD_OK,否则USBD_FAIL
  */
static int8_t CDC_Control_HS(uint8_t cmd, uint8_t* pbuf, uint16_t length)
{
  /* USER CODE BEGIN 10 */
  switch(cmd)
  {
  case CDC_SEND_ENCAPSULATED_COMMAND: /* 发送封装命令 */

    break;

  case CDC_GET_ENCAPSULATED_RESPONSE: /* 获取封装响应 */

    break;

  case CDC_SET_COMM_FEATURE: /* 设置通信特性 */

    break;

  case CDC_GET_COMM_FEATURE: /* 获取通信特性 */

    break;

  case CDC_CLEAR_COMM_FEATURE: /* 清除通信特性 */

    break;

  /*******************************************************************************/
  /* 波特率参数(Line Coding)结构                                                  */
  /*------------------------------------------------------------------------------*/
  /* 偏移   | 字段        | 长度 | 说明                                 */
  /* 0      | dwDTERate   |  4   | 数据终端速率(波特率)                 */
  /* 4      | bCharFormat |  1   | 停止位: 0-1位 1-1.5位 2-2位          */
  /* 5      | bParityType |  1   | 校验: 0-无 1-奇 2-偶 3-标志 4-空格   */
  /* 6      | bDataBits   |  1   | 数据位: 5/6/7/8/16                   */
  /*******************************************************************************/
  case CDC_SET_LINE_CODING: /* 设置波特率参数 */

    break;

  case CDC_GET_LINE_CODING: /* 获取波特率参数 */

    break;

  case CDC_SET_CONTROL_LINE_STATE: /* 设置控制线状态(DTR/RTS) */

    break;

  case CDC_SEND_BREAK: /* 发送 BREAK 信号 */

    break;

  default:
    break;
  }

  return (USBD_OK);
  /* USER CODE END 10 */
}

/**
  * @brief  USB OUT端点收到数据的回调(下行数据入口)
  *
  *         @note
  *         进入本函数后OUT端点会自动NAK后续包,直到调用USBD_CDC_ReceivePacket
  *         重新挂载接收才会继续收数,因此可在本函数内安全处理数据后再重新挂载.
  *
  * @param  Buf: 接收数据缓冲区
  * @param  Len: 本包接收到的字节数(最大64字节/包)
  * @retval 成功返回USBD_OK,否则USBD_FAIL
  */
static int8_t CDC_Receive_HS(uint8_t* Buf, uint32_t *Len)
{
  /* USER CODE BEGIN 11 */
  usb_rx_len = *Len;                       // 记录本包长度,供回调内读取
  if (cdc_rx_cbk != NULL)
    cdc_rx_cbk();                          // 交由用户解析(中断上下文,须轻量)
  USBD_CDC_SetRxBuffer(&hUsbDeviceHS, &Buf[0]);
  USBD_CDC_ReceivePacket(&hUsbDeviceHS);   // 重新挂载接收,继续收下一包
  return (USBD_OK);
  /* USER CODE END 11 */
}

/**
  * @brief  通过USB IN端点发送数据(上行数据出口)
  * @param  Buf: 待发送数据缓冲区(USB异步发送期间内容不可被修改/释放)
  * @param  Len: 发送字节数
  * @retval 成功返回USBD_OK;上包未发完返回USBD_BUSY;未枚举返回USBD_FAIL
  */
uint8_t CDC_Transmit_HS(uint8_t* Buf, uint16_t Len)
{
  uint8_t result = USBD_OK;
  /* USER CODE BEGIN 12 */
  if (hUsbDeviceHS.pClassData == NULL) // 设备未配置(视觉未连接/未枚举)直接跳过,防空指针
    return USBD_FAIL;
  USBD_CDC_HandleTypeDef *hcdc = (USBD_CDC_HandleTypeDef*)hUsbDeviceHS.pClassData;
  if (hcdc->TxState != 0){ // 上一包尚未发送完成
    return USBD_BUSY;
  }
  USBD_CDC_SetTxBuffer(&hUsbDeviceHS, Buf, Len);
  result = USBD_CDC_TransmitPacket(&hUsbDeviceHS);
  /* USER CODE END 12 */
  return result;
}

/**
  * @brief  CDC 发送完成回调
  *
  *         @note
  *         IN传输完成回调,通知用户数据已成功通过USB发出.
  *
  * @param  Buf: 已发送的数据缓冲区
  * @param  Len: 发送长度
  * @param  epnum: 端点号
  * @retval 成功返回USBD_OK,否则USBD_FAIL
  */
static int8_t CDC_TransmitCplt_HS(uint8_t *Buf, uint32_t *Len, uint8_t epnum)
{
  uint8_t result = USBD_OK;
  /* USER CODE BEGIN 14 */
  UNUSED(Buf);
  UNUSED(Len);
  UNUSED(epnum);
  /* USER CODE END 14 */
  return result;
}

/* USER CODE BEGIN PRIVATE_FUNCTIONS_IMPLEMENTATION */

/* USER CODE END PRIVATE_FUNCTIONS_IMPLEMENTATION */

/**
  * @}
  */

/**
  * @}
  */

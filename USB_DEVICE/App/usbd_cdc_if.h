/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : usbd_cdc_if.h
  * @version        : v1.0_Cube
  * @brief          : Header for usbd_cdc_if.c file.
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

/* Define to prevent recursive inclusion -------------------------------------*/

#ifndef __USBD_CDC_IF_H__
#define __USBD_CDC_IF_H__

#ifdef __cplusplus
 extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "usbd_cdc.h"

/* USER CODE BEGIN INCLUDE */
#include "cmsis_os.h"
/* USER CODE END INCLUDE */

/** @addtogroup STM32_USB_OTG_DEVICE_LIBRARY
  * @brief For Usb device.
  * @{
  */

/** @defgroup USBD_CDC_IF USBD_CDC_IF
  * @brief Usb VCP device module
  * @{
  */

/** @defgroup USBD_CDC_IF_Exported_Defines USBD_CDC_IF_Exported_Defines
  * @brief Defines.
  * @{
  */
/* Define size for the receive and transmit buffer over CDC */
#define APP_RX_DATA_SIZE  2048
#define APP_TX_DATA_SIZE  2048
/* USER CODE BEGIN EXPORTED_DEFINES */

/* USER CODE END EXPORTED_DEFINES */

/**
  * @}
  */

/** @defgroup USBD_CDC_IF_Exported_Types USBD_CDC_IF_Exported_Types
  * @brief Types.
  * @{
  */

/* USER CODE BEGIN EXPORTED_TYPES */

/* USER CODE END EXPORTED_TYPES */

/**
  * @}
  */

/** @defgroup USBD_CDC_IF_Exported_Macros USBD_CDC_IF_Exported_Macros
  * @brief Aliases.
  * @{
  */

/* USER CODE BEGIN EXPORTED_MACRO */

/* USER CODE END EXPORTED_MACRO */

/**
  * @}
  */

/** @defgroup USBD_CDC_IF_Exported_Variables USBD_CDC_IF_Exported_Variables
  * @brief Public variables.
  * @{
  */

/** CDC Interface callback. */
extern USBD_CDC_ItfTypeDef USBD_Interface_fops_FS;

/* USER CODE BEGIN EXPORTED_VARIABLES */

/* USER CODE END EXPORTED_VARIABLES */

/**
  * @}
  */

/** @defgroup USBD_CDC_IF_Exported_FunctionsPrototype USBD_CDC_IF_Exported_FunctionsPrototype
  * @brief Public functions declaration.
  * @{
  */

uint8_t CDC_Transmit_FS(uint8_t* Buf, uint16_t Len);

/* USER CODE BEGIN EXPORTED_FUNCTIONS */

/*
 * USB CDC as the console and the command channel.
 *
 * This port replaced huart2 entirely: the log stream that used to go out of
 * PA2/PA3 and every command that used to be received there now come from the
 * USB connector, so there is one cable and one port to think about.
 *
 *   USBConsole_Init()      create the TX queue and the pump task. Before the
 *                          scheduler starts.
 *   USBConsole_Write()     queue one line for the host. Never blocks.
 *   CDC_Transmit()         send raw bytes, for anything that is not a log line.
 *   CDC_Connected()        1 once the host has enumerated the device.
 *   UART_HandleUsbBytes()  called by CDC_Receive_FS with the bytes the host
 *                          sent; feeds them into the shared command parser.
 */

/* Queue one line of text for the host. len must be <= USB_TX_ITEM_LEN.
 * Non-blocking: a full queue drops the line rather than stalling the caller,
 * because the callers are the motor, display and keypad tasks and none of them
 * can afford to wait on a terminal that may not be open. */
uint8_t USBConsole_Write(const uint8_t *buf, uint16_t len);

/* Create the console TX queue and the task that drains it. Call once, before
 * the scheduler starts, so log lines written during startup have somewhere to
 * go. */
void USBConsole_Init(void);

/* Send raw bytes now. USBD_OK, USBD_BUSY if a transfer is already in flight,
 * USBD_FAIL if the host has not enumerated the device. */
uint8_t CDC_Transmit(const uint8_t *buf, uint16_t len);

/* 1 once the device is configured and a terminal is attached. */
uint8_t CDC_Connected(void);

/* USER CODE END EXPORTED_FUNCTIONS */

/**
  * @}
  */

/**
  * @}
  */

/**
  * @}
  */

#ifdef __cplusplus
}
#endif

#endif /* __USBD_CDC_IF_H__ */


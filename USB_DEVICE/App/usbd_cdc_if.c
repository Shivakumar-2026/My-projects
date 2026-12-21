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
#include <string.h>
#include "UartCom_task.h"
/* USER CODE END INCLUDE */

/* Private typedef -----------------------------------------------------------*/
/* Private define ------------------------------------------------------------*/
/* Private macro -------------------------------------------------------------*/

/* USER CODE BEGIN PV */
/* Private variables ---------------------------------------------------------*/

/*
 * Why the TX side is queued at all.
 *
 * A UART transmit is fire and forget: the bytes are in the shift register and
 * the task moves on. A USB CDC transmit is not - USBD_CDC_TransmitPacket() hands
 * the buffer to the USB core, which will not take another until the host has
 * read the first one, and it answers USBD_BUSY in the meantime. So a log line
 * written straight to the CDC either waits (and the caller is one of the motor,
 * display or keypad tasks, which cannot wait) or is lost.
 *
 * So log lines go onto a queue and a task of their own does the sending. The
 * caller copies its line and returns; the pump decides how long to wait for a
 * busy endpoint, and a line that will not go inside that window is dropped
 * rather than queued forever. A console that lags is worse than one that loses
 * a line.
 *
 * The queue is created before the scheduler starts, which is what lets the boot
 * log be written into it: nothing can be sent until the host has enumerated, so
 * the early lines wait in the queue and go out the moment a terminal opens,
 * rather than being lost the way they would be if the first log call had nowhere
 * to put them.
 */
#define USB_TX_QUEUE_LEN   48U    /* ~6 kB - holds the whole boot log */
#define USB_TX_ITEM_LEN    128U   /* >= ULOG_MAX_MESSAGE_LENGTH (120) + slack */

/* How long the pump keeps retrying a busy endpoint before giving a line up. */
#define USB_TX_RETRY_MS    50U

/* How long the pump waits for an accepted line to actually leave the device.
 * CDC_Transmit() returning USBD_OK only starts the transfer - the USB core
 * still points at the caller's buffer until the host has read every packet. */
#define USB_TX_DONE_MS    500U

static osMessageQueueId_t UsbTxQueueHandle = NULL;
static uint32_t           usb_dropped       = 0U;

static void USBConsoleTask(void *argument);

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
  /* Set Application Buffers */
  USBD_CDC_SetTxBuffer(&hUsbDeviceFS, UserTxBufferFS, 0);
  USBD_CDC_SetRxBuffer(&hUsbDeviceFS, UserRxBufferFS);
  return (USBD_OK);
  /* USER CODE END 3 */
}

/**
  * @brief  DeInitializes the CDC media low layer
  * @retval USBD_OK if all operations are OK else USBD_FAIL
  */
static int8_t CDC_DeInit_FS(void)
{
  /* USER CODE BEGIN 4 */
  return (USBD_OK);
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
  switch(cmd)
  {
    case CDC_SEND_ENCAPSULATED_COMMAND:

    break;

    case CDC_GET_ENCAPSULATED_RESPONSE:

    break;

    case CDC_SET_COMM_FEATURE:

    break;

    case CDC_GET_COMM_FEATURE:

    break;

    case CDC_CLEAR_COMM_FEATURE:

    break;

  /*******************************************************************************/
  /* Line Coding Structure                                                       */
  /*-----------------------------------------------------------------------------*/
  /* Offset | Field       | Size | Value  | Description                          */
  /* 0      | dwDTERate   |   4  | Number |Data terminal rate, in bits per second*/
  /* 4      | bCharFormat |   1  | Number | Stop bits                            */
  /*                                        0 - 1 Stop bit                       */
  /*                                        1 - 1.5 Stop bits                    */
  /*                                        2 - 2 Stop bits                      */
  /* 5      | bParityType |  1   | Number | Parity                               */
  /*                                        0 - None                             */
  /*                                        1 - Odd                              */
  /*                                        2 - Even                             */
  /*                                        3 - Mark                             */
  /*                                        4 - Space                            */
  /* 6      | bDataBits  |   1   | Number Data bits (5, 6, 7, 8 or 16).          */
  /*******************************************************************************/
    case CDC_SET_LINE_CODING:

    break;

    case CDC_GET_LINE_CODING:

    break;

    case CDC_SET_CONTROL_LINE_STATE:

    break;

    case CDC_SEND_BREAK:

    break;

  default:
    break;
  }

  return (USBD_OK);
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
  /*
   * Feed the host's bytes into the shared command parser before the buffer is
   * handed back to the USB core.
   *
   * This is the whole reason USB replaced huart2 as the command port: the
   * frame format is unchanged (CMD LEN DATA... CR LF), so a host script sends
   * the same bytes it always did - including `05 00 0D 0A` to read the EEPROM
   * back - and they land in exactly the parser the RS485 and ESP32 ports use.
   *
   * Called from the USB interrupt context, which is why UART_HandleUsbBytes()
   * only appends to a buffer and raises an event flag, and lets UartRxTask do
   * the parsing. Same pattern as the UART receive interrupts on the other
   * ports.
   */
  UART_HandleUsbBytes(Buf, (uint16_t)*Len);

  USBD_CDC_SetRxBuffer(&hUsbDeviceFS, &Buf[0]);
  USBD_CDC_ReceivePacket(&hUsbDeviceFS);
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
  USBD_CDC_HandleTypeDef *hcdc = (USBD_CDC_HandleTypeDef*)hUsbDeviceFS.pClassData;
  if (hcdc->TxState != 0){
    return USBD_BUSY;
  }
  USBD_CDC_SetTxBuffer(&hUsbDeviceFS, Buf, Len);
  result = USBD_CDC_TransmitPacket(&hUsbDeviceFS);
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
  UNUSED(Buf);
  UNUSED(Len);
  UNUSED(epnum);
  /* USER CODE END 13 */
  return result;
}

/* USER CODE BEGIN PRIVATE_FUNCTIONS_IMPLEMENTATION */

/*
 * Is a terminal attached?
 *
 * Two things have to be true, and the second one is the one that bites: the CDC
 * class only allocates pClassData once the host has sent SET_CONFIGURATION, so
 * between reset and enumeration that pointer is NULL. CDC_Transmit_FS()
 * dereferences it without checking, which on an un-enumerated device is a jump
 * through NULL - and "nothing is plugged in" is the normal state of a unit
 * sitting in a shed, so it has to be handled rather than assumed away.
 */
uint8_t CDC_Connected(void)
{
  USBD_CDC_HandleTypeDef *hcdc;

  if (hUsbDeviceFS.dev_state != USBD_STATE_CONFIGURED) {
    return 0U;
  }

  hcdc = (USBD_CDC_HandleTypeDef*)hUsbDeviceFS.pClassData;
  return (uint8_t)((hcdc != NULL) ? 1U : 0U);
}

/*
 * Send raw bytes, with the checks CDC_Transmit_FS() leaves to its caller.
 *
 * USBD_OK, USBD_BUSY (a transfer is in flight), USBD_FAIL (no host). Never
 * blocks: the retry-on-busy decision belongs to whoever cares about getting the
 * bytes out - the pump task - not to every caller.
 */
uint8_t CDC_Transmit(const uint8_t *buf, uint16_t len)
{
  if ((buf == NULL) || (len == 0U)) {
    return USBD_OK;
  }

  if (CDC_Connected() == 0U) {
    return USBD_FAIL;
  }

  return CDC_Transmit_FS((uint8_t *)buf, len);
}

/*
 * Queue one line for the host.
 *
 * Non-blocking, and the queue is bounded, so the worst a logger can do to the
 * motor or display task is a memcpy and a function call. A dropped line is
 * counted rather than reported: reporting it would mean logging, which is the
 * thing that was full.
 *
 * The line is NUL terminated here rather than being sent at its length, because
 * the queue copies a fixed-size item and everything past the string in it is
 * whatever was on the stack. The pump then finds the end with strlen() instead
 * of carrying a length around in the queue's priority field, which the other
 * users of these queues rely on.
 */
uint8_t USBConsole_Write(const uint8_t *buf, uint16_t len)
{
  uint8_t line[USB_TX_ITEM_LEN];

  if ((UsbTxQueueHandle == NULL) || (buf == NULL) || (len == 0U)) {
    return 1U;                   /* not up yet: nothing can be done with it */
  }

  if (len > (USB_TX_ITEM_LEN - 1U)) {
    len = (uint16_t)(USB_TX_ITEM_LEN - 1U);   /* truncate rather than lose it */
  }

  (void)memcpy(line, buf, len);
  line[len] = '\0';

  if (osMessageQueuePut(UsbTxQueueHandle, line, 0U, 0U) != osOK) {
    usb_dropped++;
    return 1U;
  }

  return 0U;
}

/*
 * Is the IN endpoint still holding a transfer?
 *
 * CDC_Transmit() returning USBD_OK only means the transfer was started: the
 * USB core keeps the caller's buffer until the last packet has been read by
 * the host. The pump must not reuse its line buffer before then, or a log
 * line longer than one 64-byte packet goes out of memory the next line has
 * already overwritten.
 */
static uint8_t USBConsoleTxBusy(void)
{
  USBD_CDC_HandleTypeDef *hcdc;

  if (hUsbDeviceFS.dev_state != USBD_STATE_CONFIGURED) {
    return 0U;
  }

  hcdc = (USBD_CDC_HandleTypeDef*)hUsbDeviceFS.pClassData;
  if (hcdc == NULL) {
    return 0U;
  }

  return (uint8_t)((hcdc->TxState != 0U) ? 1U : 0U);
}

/*
 * The pump: one queued line at a time, out to the host.
 *
 * It waits on the queue rather than polling, so an idle feeder costs nothing,
 * and it does the waiting on a busy endpoint that USBConsole_Write() refused to
 * do. The retry is bounded: a host that has opened the port and then stopped
 * reading must not be able to hold the console still indefinitely, because the
 * next line behind it is one somebody is probably waiting for.
 *
 * The host check comes BEFORE the queue read, not after. Taking a line off the
 * queue and then finding there is nowhere to send it would lose it, and the
 * boot log is written long before any terminal exists - that is the one time
 * this queue really matters.
 *
 * This code never logs through USBConsole_Write(), so it cannot recurse into a
 * full queue: dropped lines are counted and discarded, not reported.
 */
static void USBConsoleTask(void *argument)
{
  uint8_t  line[USB_TX_ITEM_LEN];
  uint32_t waited;

  (void)argument;

  for (;;) {
    /* No terminal: leave the queue alone and let it fill. Newest lines are
     * dropped once it is full, which is the right way round - the early boot
     * story is worth more than whatever happened most recently. */
    while (CDC_Connected() == 0U) {
      osDelay(100U);
    }

    /*
     * Discard the dropped-line count instead of printing "[console] N log
     * line(s) dropped".
     *
     * Lines only go missing while no host is reading, so the notice could only
     * ever appear after the fact - at the top of the next terminal session,
     * where it added noise to an otherwise clean restart log. The counter is
     * still maintained for the debugger.
     */
    if (usb_dropped != 0U) {
      usb_dropped = 0U;
    }

    if (osMessageQueueGet(UsbTxQueueHandle, line, NULL, osWaitForever) != osOK) {
      continue;
    }

    {
      uint16_t len    = (uint16_t)strlen((const char *)line);
      uint8_t  sent   = 0U;
      uint8_t  status;

      /* Hand the line to the core, retrying while the previous transfer is
       * still in flight. */
      waited = 0U;
      for (;;) {
        status = CDC_Transmit(line, len);
        if (status == USBD_OK) {
          sent = 1U;
          break;
        }
        if ((status != USBD_BUSY) || (waited >= USB_TX_RETRY_MS)) {
          break;            /* host gone, or it will not take the line */
        }
        osDelay(1U);
        waited++;
      }

      if (sent == 0U) {
        usb_dropped++;
      } else {
        /*
         * The line is NOT safe to overwrite until TxState clears. Without
         * this wait a line longer than the 64-byte endpoint is sent from a
         * buffer the next queue item has already replaced, which is what
         * made the console look dead or garbled.
         */
        waited = 0U;
        while ((USBConsoleTxBusy() != 0U) && (waited < USB_TX_DONE_MS)) {
          osDelay(1U);
          waited++;
        }
        if (USBConsoleTxBusy() != 0U) {
          usb_dropped++;     /* host stopped reading: give the line up */
        }
      }
    }
  }
}

/*
 * Create the console queue and its task.
 *
 * Called from main.c alongside the other handles, before osKernelStart(), so
 * that log lines produced during startup have somewhere to go - see the note on
 * UsbTxQueueHandle above.
 */
void USBConsole_Init(void)
{
  osMessageQueueAttr_t queue_attr = {
    .name = "UsbTxQueue"
  };
  osThreadAttr_t thread_attr = {
    .name = "UsbConsoleTask",
    /* Bytes (CMSIS-RTOS v2), not words. The pump walks the whole USB device
     * transmit path, so the old 512 bytes was too little to be safe. */
    .stack_size = 1024,
    .priority = osPriorityNormal
  };

  UsbTxQueueHandle = osMessageQueueNew(USB_TX_QUEUE_LEN, USB_TX_ITEM_LEN,
                                        &queue_attr);
  if (UsbTxQueueHandle == NULL) {
    return;
  }

  if (osThreadNew(USBConsoleTask, NULL, &thread_attr) == NULL) {
    /* The queue alone is still useful: without a pump nothing drains it, so
     * take it down rather than let every log line pile up against its
     * USB_TX_QUEUE_LEN slots. */
    osMessageQueueDelete(UsbTxQueueHandle);
    UsbTxQueueHandle = NULL;
  }
}

/* USER CODE END PRIVATE_FUNCTIONS_IMPLEMENTATION */

/**
  * @}
  */

/**
  * @}
  */

/*
 * UartCom_task.h
 *
 *  Created on: 05-September-2026
 *      Author: Shivakumar
 */

/* Define to prevent recursive inclusion -----------------------------*/
#ifndef INC_UARTCOM_TASK_H_
#define INC_UARTCOM_TASK_H_

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ----------------------------------------------------------*/
#include "main.h"
#include "cmsis_os.h"
#include "string.h"
#include "stdio.h"
#include "Motor_task.h"
#include "Telemetry_task.h"
#include "Sensor_task.h"

/* Define ------------------------------------------------------------*/
#define RX_BUFFER_SIZE             	128   /* fits the 0x09 Wi-Fi frame (max 100 bytes) */
#define RX_FRAME_TIMEOUT_MS       	10

#define UART_CMD_MOTOR 				0x01U
#define UART_CMD_CONFIG 			0x02U
#define UART_CMD_RTC 				0x03U
#define UART_CMD_TELEMETRY          0x04U
#define UART_CMD_EEPROM_READ        0x05U
#define UART_CMD_MQTT               0x06U
#define UART_CMD_STATUS             0x07U
#define UART_CMD_COMMAND_ACK        0x08U
/*
 * USB-only Wi-Fi provisioning command (host -> STM32 over CDC):
 *   09 <LEN> <ssidLen> <SSID bytes> <password bytes> 0D 0A
 * LEN = 1 + ssidLen + passLen; SSID 1..32 bytes, password 0..63 bytes.
 * Both are printable ASCII (0x20..0x7E). The STM32 stores them in EEPROM and
 * pushes a fresh descriptor to the ESP32, which reconnects on its own.
 */
#define UART_CMD_WIFI               0x09U

/*
 * Command result frame sent to the ESP32 so it can publish /command/response.
 *
 *   08 1E <30 data bytes> 0D 0A   (34 bytes total)
 *
 * Payload:
 *   data[0-11]  device ID (STM32 UID, big-endian)
 *   data[12-18] RTC: YY MM DD hh mm ss WD (7 bytes, weekday 1=Mon .. 7=Sun)
 *   data[19-23] cloud params echoed from the MQTT command
 *   data[24]    command
 *   data[25]    status  (CMD_ACK_STATUS_*)
 *   data[26]    source  (CMD_SOURCE_*)
 *   data[27-29] reserved (0x00 0x00 0x00, 3 bytes)
 *
 * The former start/stop hours-minutes and food/pellet fields stay out of the
 * response.
 */
#define COMMAND_ACK_DATA_SIZE       30U
#define COMMAND_ACK_PACKET_SIZE     34U

/* Status byte carried in data[25]. */
#define CMD_ACK_STATUS_APPLIED          0x00U
#define CMD_ACK_STATUS_ALREADY_STARTED  0x01U
#define CMD_ACK_STATUS_ALREADY_PAUSED   0x02U
#define CMD_ACK_STATUS_ALREADY_STOPPED  0x03U
#define CMD_ACK_STATUS_REJECTED         0x04U

/* Source byte carried in data[26]. */
#define CMD_SOURCE_CLOUD                0x01U
#define CMD_SOURCE_KEYPAD               0x02U



/* Macro -------------------------------------------------------------*/
#define UART_EVENT_RS485    		(1U << 0)
#define UART_EVENT_ESP32    		(1U << 1)
#define UART_EVENT_USB               (1U << 3)

/* Typedef -----------------------------------------------------------*/
typedef struct _UART_RX_HALDLE
{
	volatile uint8_t 	rxBuffer[RX_BUFFER_SIZE];
	volatile uint8_t 	rxByte;
	volatile uint8_t 	rxCount;

}Uart_Struct_t;

/* * Common UART packet format: *
 * Byte 0 : Command type
 * Byte 1 : Data length
 * Byte 2 : Data[0]
 * ...
 * Byte N : Data[length - 1]
 * Last : '\r'
 * Last+1 : '\n'
 *
 * Example MOTOR:
 *
 * 01 04 01 01 00 32 0D 0A
 * |  |  | 				|
 * |  |  | 				+-- CR LF
 * |  |  +----------------- Motor data
 * |  +-------------------- Data length = 4
 * +----------------------- MOTOR command
 *
 */

/* Variables ---------------------------------------------------------*/
extern Uart_Struct_t 	gRS485;
extern Uart_Struct_t 	gWiFi;
extern Uart_Struct_t    gUsb;

extern osEventFlagsId_t UartRxEventHandle;

/* Hand bytes received on the USB CDC port to the shared command parser.
 *
 * Called from CDC_Receive_FS, i.e. from the USB interrupt, so it only appends
 * to gUsb and raises UART_EVENT_USB - the actual parsing happens in UartRxTask
 * like it does for every other port. */
void UART_HandleUsbBytes(const uint8_t *bytes, uint16_t len);

/* Function prototypes -----------------------------------------------*/
void UartRxTask(void *argument);

/* Send stop notification packet to ESP32 via UART6 */
void SendStopToEsp32(void);

/* Send config notification packet to ESP32 via UART6 */
void SendConfigToEsp32(void);

/* Send a command result (0x08) to the ESP32 after a keypad action.
 *
 * command : the command the action represents (0x01 START/resume, 0x02 PAUSE,
 *           0x04 STOP/E-STOP)
 * status  : CMD_ACK_STATUS_*
 *
 * The base payload is rebuilt from the current UID, RTC, cloud params,
 * schedule and feed presets, then status and the keypad source are added. */
void UART_SendKeypadAck(uint8_t command, uint8_t status);


#ifdef __cplusplus
}
#endif



#endif /* INC_UARTCOM_TASK_H_ */

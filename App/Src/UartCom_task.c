 /*
 * UartCom_task.c
 *
 *  Created on: 05-September-2026
 *      Author: Shivakumar
 */

/* Includes ------------------------------------------------------------------*/
#include "UartCom_task.h"
#include "Display_task.h"
#include "EEPROM.h"
#include "ProtocolConfig.h"
#include "Telemetry_task.h"
#include "ulog.h"
/* Typedef -------------------------------------------------------------------*/
Uart_Struct_t gRS485 = { 0 };
Uart_Struct_t gWiFi = { 0 };
Uart_Struct_t gUsb = { 0 }; /* USB CDC port - replaced the huart2 stream */

/* Define --------------------------------------------------------------------*/

/* Macro ---------------------------------------------------------------------*/

/* Variables -----------------------------------------------------------------*/

/* Function prototypes -------------------------------------------------------*/
typedef void (*UART_CommandHandler_t)(uint8_t *data, uint16_t length);

/* UART Receive Commands */
static void UART_ProcessMotorCommand(uint8_t *buffer, uint16_t length);
static void UART_ProcessConfigCommand(uint8_t *data, uint16_t length);
static void UART_ProcessSetRTCCommand(uint8_t *data, uint16_t length);
static void UART_ProcessTelemetryAck(uint8_t *data, uint16_t length);
static void UART_ProcessEEPROMReadCommand(uint8_t *data, uint16_t length);
static void UART_ProcessMQTTCommand(uint8_t *data, uint16_t length);
static void UART_ProcessStatusCommand(uint8_t *data, uint16_t length);
static void UART_ProcessWifiCommand(uint8_t *data, uint16_t length);

/* MQTT raw-value to preset index mapping
 *
 * The app sends food_quantity and pellet_size as raw values. The firmware
 * stores an index into the preset table, so pick the table entry nearest to
 * what the app asked for:
 *
 *   pellet size presets: 50, 75, 95                  (indices 0..2)
 *   kg/hr feed presets : 1, 2, 3 ... 80 kg/hr      (indices 0..79)
 *
 * A value of 0 means "not provided" and the existing EEPROM value is kept.
 *
 * The kg/hr table is matched against the kg/hr *labels*, not the motor duty
 * values, so an app that sends 40 (kg/hr) lands on the 40 kg/hr step even
 * though its duty percentage is 63 %.
 */
static uint8_t MQTT_MapValueToIndex(uint8_t value, const uint8_t *table,
		uint8_t count) {
	uint8_t i;
	uint8_t best = 0U;
	uint8_t best_delta = 0xFFU;

	if ((table == NULL) || (count == 0U))
		return 0U;

	for (i = 0U; i < count; i++) {
		uint8_t delta = (value > table[i]) ?
				(uint8_t) (value - table[i]) :
				(uint8_t) (table[i] - value);

		if (delta < best_delta) {
			best_delta = delta;
			best = i;
		}
	}

	return best;
}

static const uint8_t mqtt_kg_presets[CONFIG_KG_COUNT] = CONFIG_KG_DUTY_VALUES;
static const uint8_t mqtt_pellet_kg[CONFIG_PELLET_COUNT] =
		CONFIG_PELLET_KG_VALUES;

/*
 * Pellet size reaches the firmware in one of two forms:
 *   - the 1-based selection the display and config packet now use: 1/2/3
 *   - a duty percentage from older apps: 50/75/95
 * Values 1..CONFIG_KG_COUNT are treated as the selection; anything larger
 * falls back to the nearest duty-table entry, so the percentage path keeps
 * working unchanged.
 */
static uint8_t MQTT_MapPelletSize(uint8_t value) {
	if ((value >= 1U) && (value <= CONFIG_KG_COUNT)) {
		return (uint8_t) (value - 1U);
	}

	return MQTT_MapValueToIndex(value, mqtt_kg_presets, CONFIG_KG_COUNT);
}

static const UART_CommandHandler_t UART_CommandTable[] = {

UART_ProcessMotorCommand, /* 0x01 */
UART_ProcessConfigCommand, /* 0x02 */
UART_ProcessSetRTCCommand, /* 0x03 */
UART_ProcessTelemetryAck, /* 0x04 */
UART_ProcessEEPROMReadCommand, /* 0x05 */
UART_ProcessMQTTCommand, /* 0x06 */
UART_ProcessStatusCommand, /* 0x07 */
NULL, /* 0x08 = command ACK, STM32 -> ESP32 only */
UART_ProcessWifiCommand, /* 0x09 = USB Wi-Fi provisioning */
};

static void UART_SendMotorCommand(Motor_ID_t motor, Motor_Command_t command,
		MOTOR_DIR dir, uint8_t speed) {
	Motor_Input_t input;

	input.motor = motor;
	input.command = command;
	input.dir = dir;
	input.speed = speed;

	if (osMessageQueuePut(MotorCommandQueueHandle, &input, 0, 0) != osOK) {
		ULOG_ERROR("Motor command queue full");
	}
}

/*
 * Send a stop notification packet to the ESP32 via UART6.
 * Format: 0x04 0x01 0x00 0x0D 0x0A (telemetry start + sub-command stop)
 * This is sent whenever a stop is latched (from display or MQTT) so the ESP32
 * can echo/publish the event to AWS.
 */
void SendStopToEsp32(void)
{
	uint8_t frame[] = {0x04U, 0x01U, 0x00U, 0x0DU, 0x0AU};

	if (huart6.Instance == USART6)
	{
		HAL_UART_Transmit(&huart6, frame, sizeof(frame), 100);
	}
}

/*
 * Send a config notification packet to the ESP32 via UART6.
 * Format: 0x02 <14 bytes payload> 0x0D 0x0A
 * Payload:
 *   data[0] : KG index (0-4)
 *   data[1] : Pellet index (0-4)
 *   data[2-5]: on_time_sec (uint32_t big-endian)
 *   data[6-9]: off_time_sec (uint32_t big-endian)
 *   data[10]: start_hour
 *   data[11]: start_minute
 *   data[12]: stop_hour
 *   data[13]: stop_minute
 * This is sent after Display_Save() so the ESP32 can forward to STM32
 * and echo/publish the config change to AWS.
 */

void SendConfigToEsp32(void)
{
    uint8_t frame[CONFIG_PACKET_SIZE] = {0};

    uint32_t uid0 = HAL_GetUIDw0();
    uint32_t uid1 = HAL_GetUIDw1();
    uint32_t uid2 = HAL_GetUIDw2();

    RTC_TimeTypeDef time = {0};
    RTC_DateTypeDef date = {0};

    /* Read RTC */
    HAL_RTC_GetTime(&hrtc, &time, RTC_FORMAT_BIN);
    HAL_RTC_GetDate(&hrtc, &date, RTC_FORMAT_BIN);

    /* Header: 04 40 <64 data bytes> 0D 0A (68 bytes total) */
    frame[0] = UART_CMD_TELEMETRY;
    frame[1] = CONFIG_DATA_SIZE;

    /* STM32 unique ID: bytes 2-13 */
    frame[2]  = (uint8_t)(uid0 >> 24);
    frame[3]  = (uint8_t)(uid0 >> 16);
    frame[4]  = (uint8_t)(uid0 >> 8);
    frame[5]  = (uint8_t)(uid0);

    frame[6]  = (uint8_t)(uid1 >> 24);
    frame[7]  = (uint8_t)(uid1 >> 16);
    frame[8]  = (uint8_t)(uid1 >> 8);
    frame[9]  = (uint8_t)(uid1);

    frame[10] = (uint8_t)(uid2 >> 24);
    frame[11] = (uint8_t)(uid2 >> 16);
    frame[12] = (uint8_t)(uid2 >> 8);
    frame[13] = (uint8_t)(uid2);

    /* Padding: bytes 14-16 */
    frame[14] = 0x00;
    frame[15] = 0x00;
    frame[16] = 0x00;

    /* RTC: bytes 17-23 */
    frame[17] = (uint8_t)(date.Year >> 8);
    frame[18] = (uint8_t)(date.Year & 0xFF);
    frame[19] = date.Month;
    frame[20] = date.Date;
    frame[21] = time.Hours;
    frame[22] = time.Minutes;
    frame[23] = time.Seconds;

    /* Cloud-issued MQTT parameters (payload bytes 18-22): echoed back only
     * on a cloud-config packet (reason 01); local and restart packets carry
     * zeros here. */
    {
        uint8_t k;
        for (k = 0U; k < 5U; k++)
        {
            frame[24U + k] =
                ((g_restart_reason == 0U) && (g_config_source == 0U))
                ? g_eeprom_config.cloud_data[k] : 0x00U;
        }
    }

    /* Hardware and software version: bytes 29-30 */
    frame[29] = HARDWARE_VERSION;
    frame[30] = (uint8_t)FW_VERSION_YEAR;
    frame[31] = (uint8_t)FW_VERSION_MONTH;
    frame[32] = (uint8_t)((FW_VERSION_MAJOR << 4) | FW_VERSION_MINOR);

    /* Feed start date: bytes 33-35 */
    frame[33] = g_eeprom_config.year;
    frame[34] = g_eeprom_config.month;
    frame[35] = g_eeprom_config.day;

    /* Drum model: bytes 36-37 */
    frame[36] = 0x00;
    frame[37] = 0x00;

    /* Calibration values: bytes 38-41 */
    frame[38] = 0x00;
    frame[39] = 0x00;
    frame[40] = 0x00;
    frame[41] = 0x00;

    /* Pellet size selection, reported 1-based to match the panel:
     *   1 = 50 %, 2 = 75 %, 3 = 95 % motor duty. */
    frame[42] = (uint8_t)(g_eeprom_config.kg_index + 1U);

    /* Distance sensor (mm): bytes 43-44 */
    frame[43] = (uint8_t)(gSensorData.distance_mm >> 8);
    frame[44] = (uint8_t)(gSensorData.distance_mm);

    /* Daily feed quantity: byte 45 */
    frame[45] = 0x00;

    /* Pellet index: byte 46 */
    frame[46] = g_eeprom_config.pellet_index;

    /* Reserved: byte 47 */
    frame[47] = 0x00;

    /* Schedule: bytes 48-51 */
    frame[48] = g_eeprom_config.start_hour;
    frame[49] = g_eeprom_config.start_minute;
    frame[50] = g_eeprom_config.stop_hour;
    frame[51] = g_eeprom_config.stop_minute;

    /* Restart reason: byte 52 (matches Build_Config_Packet: 3=scheduled, 2=local, 1=cloud) */
    if (g_restart_reason != 0U)
    {
        frame[52] = 3U;
    }
    else if (g_config_source != 0U)
    {
        frame[52] = 2U;
    }
    else
    {
        frame[52] = 1U;
    }

    /* Alerts: bytes 53-62 */
    for (uint8_t i = 53U; i <= 62U; i++)
    {
        frame[i] = 0x00;
    }

    /* Future/reserved: bytes 63-65 */
    frame[63] = 0x00;
    frame[64] = 0x00;
    frame[65] = 0x00;

    /* Terminator: bytes 66-67 */
    frame[66] = '\r';
    frame[67] = '\n';

    /* Show the exact config frame on the USB console before it goes out. */
    Telemetry_LogConfigPayload(frame, (uint16_t)sizeof(frame));

    /* Transmit complete frame */
    if (huart6.Instance == USART6)
    {
        HAL_StatusTypeDef status =
            HAL_UART_Transmit(&huart6, frame, sizeof(frame), 100U);

        if (status != HAL_OK)
        {
            ULOG_ERROR("Config packet UART transmission failed");
        }
        else
        {
            ULOG_INFO("Config packet transmitted: %u bytes",
                      (unsigned)sizeof(frame));
        }
    }
}


/*
 * Emit the command-result frame the ESP32 publishes to /command/response.
 *
 *   base   : command payload (device ID, RTC, cloud params, weekday, command,
 *            schedule, food/pellet). base[23] is the weekday, base[24] the
 *            command.
 *   status : CMD_ACK_STATUS_*
 *   source : CMD_SOURCE_*
 */
static void UART_TransmitCommandAck(const uint8_t *base, uint8_t status,
		uint8_t source) {
	uint8_t frame[COMMAND_ACK_PACKET_SIZE] = { 0 };

	frame[0] = UART_CMD_COMMAND_ACK;
	frame[1] = COMMAND_ACK_DATA_SIZE; /* 30 */

	/* Device ID (12) and RTC (6): payload bytes 0-17. */
	memcpy(&frame[2], base, 18U);

	/* Weekday: the 7th timestamp byte (payload[18]). */
	frame[20] = base[23];

	/* Cloud params: payload bytes 19-23. */
	memcpy(&frame[21], &base[18], 5U);

	frame[26] = base[24]; /* payload[24]: command */
	frame[27] = status;   /* payload[25] */
	frame[28] = source;   /* payload[26] */
	frame[29] = 0x00U;    /* payload[27] */
	frame[30] = 0x00U;    /* payload[28] */
	frame[31] = 0x00U;    /* payload[29] */

	frame[32] = 0x0DU;
	frame[33] = 0x0AU;

	ULOG_INFO("COMMAND ACK: status=%02X source=%02X", status, source);

	if (huart6.Instance == USART6) {
		HAL_StatusTypeDef tx = HAL_BUSY;
		uint8_t attempt;

		/* Telemetry, heartbeat and config frames share USART6 from other
		 * tasks. If one is on the wire, HAL returns HAL_BUSY at once - wait
		 * for it to finish instead of dropping the result frame. */
		for (attempt = 0U; (attempt < 5U) && (tx == HAL_BUSY); attempt++) {
			tx = HAL_UART_Transmit(&huart6, frame, sizeof(frame), 100U);
			if (tx == HAL_BUSY) {
				osDelay(5U);
			}
		}

		if (tx != HAL_OK) {
			ULOG_ERROR("Command ack UART transmission failed");
		}
	}
}

/* Cloud command: the first 31 bytes are already in the received payload. */
static void UART_SendCloudCommandAck(const uint8_t *data, uint8_t status) {
	UART_TransmitCommandAck(data, status, CMD_SOURCE_CLOUD);
}

/*
 * Keypad action: no cloud payload exists, so rebuild the command payload from
 * the current UID, RTC, cloud params, weekday and command.
 */
void UART_SendKeypadAck(uint8_t command, uint8_t status) {
	uint8_t base[31] = { 0 };
	RTC_TimeTypeDef time = { 0 };
	RTC_DateTypeDef date = { 0 };
	uint32_t uid0;
	uint32_t uid1;
	uint32_t uid2;

	/*
	 * Device ID in the same byte order as telemetry, config, heartbeat and
	 * cloud acks: word 0 first, most-significant byte first.
	 *
	 * A plain memcpy of UID_BASE would publish the little-endian in-memory
	 * order instead, which is byte-reversed inside every 32-bit word. The
	 * app would then see a different device ID on /command/response than the one
	 * used in the topic names (e.g. 310046000C513132393337 instead of
	 * 004600313231510C37393339).
	 */
	uid0 = HAL_GetUIDw0();
	uid1 = HAL_GetUIDw1();
	uid2 = HAL_GetUIDw2();

	base[0]  = (uint8_t)(uid0 >> 24);
	base[1]  = (uint8_t)(uid0 >> 16);
	base[2]  = (uint8_t)(uid0 >> 8);
	base[3]  = (uint8_t)(uid0);
	base[4]  = (uint8_t)(uid1 >> 24);
	base[5]  = (uint8_t)(uid1 >> 16);
	base[6]  = (uint8_t)(uid1 >> 8);
	base[7]  = (uint8_t)(uid1);
	base[8]  = (uint8_t)(uid2 >> 24);
	base[9]  = (uint8_t)(uid2 >> 16);
	base[10] = (uint8_t)(uid2 >> 8);
	base[11] = (uint8_t)(uid2);

	HAL_RTC_GetTime(&hrtc, &time, RTC_FORMAT_BIN);
	HAL_RTC_GetDate(&hrtc, &date, RTC_FORMAT_BIN);

	base[12] = (uint8_t) date.Year;
	base[13] = date.Month;
	base[14] = date.Date;
	base[15] = time.Hours;
	base[16] = time.Minutes;
	base[17] = time.Seconds;

	memcpy(&base[18], g_eeprom_config.cloud_data, 5U);

	base[23] = date.WeekDay;
	base[24] = command;

	base[25] = g_eeprom_config.start_hour;
	base[26] = g_eeprom_config.start_minute;
	base[27] = g_eeprom_config.stop_hour;
	base[28] = g_eeprom_config.stop_minute;

	base[29] = (g_eeprom_config.kg_index < CONFIG_KG_COUNT)
			? mqtt_kg_presets[g_eeprom_config.kg_index] : 0x00U;
	base[30] = (g_eeprom_config.pellet_index < CONFIG_PELLET_COUNT)
			? mqtt_pellet_kg[g_eeprom_config.pellet_index] : 0x00U;

	UART_TransmitCommandAck(base, status, CMD_SOURCE_KEYPAD);
}

/*
 * Latches the emergency stop and drives both motors to a stop.
 *
 * Shared by the raw MOTOR packet (0x01) and MQTT STOP (0x04) so that a stop
 * from the app latches exactly like a stop from a wired controller - the
 * latch is what blocks the automatic feed cycle and any queued START until
 * an explicit manual START clears it.
 *
 * One queue post is enough: Motor_ApplyInput()'s MOTOR_CMD_EMERGENCY_STOP
 * case cuts both motors whichever motor the command is addressed to.
 */
static void UART_LatchEmergencyStop(void) {
	Motor_Input_t input;

	g_estop_latched = 1U;
	ULOG_ERROR("E-STOP latched: motors stopped, auto feed suspended");

	input.motor = MOTOR_1;
	input.command = MOTOR_CMD_EMERGENCY_STOP;
	input.dir = FORWARD;
	input.speed = 0U;

	if (osMessageQueuePut(MotorCommandQueueHandle, &input, 0U, 0U) != osOK) {
		ULOG_ERROR("Motor command queue full");
	}

	/* Persist the latch, so a restart (including the reboot a config save
	 * performs) cannot hand the feeder back to its saved schedule. Done after
	 * the stop is queued: stopping the motors is the urgent half. */
	(void)EEPROM_Write_EStop(1U);
}

static void UART_ProcessMotorCommand(uint8_t *buffer, uint16_t length) {
	Motor_Input_t input;
	if (buffer == NULL) {
		return;
	}
	if (length != 4U) {
		ULOG_WARNING("Invalid MOTOR command length: %u", length);
		return;
	}
	input.motor = (Motor_ID_t) buffer[0];
	input.command = (Motor_Command_t) buffer[1];
	input.dir = (MOTOR_DIR) buffer[2];
	input.speed = buffer[3];

	if ((input.motor != MOTOR_1) && (input.motor != MOTOR_2)) {
		ULOG_WARNING("Invalid motor: %u", (unsigned int )input.motor);
		return;
	}
	/*
	 * Valid motor commands:
	 *
	 * 0 = START
	 * 1 = STOP
	 * 2 = EMERGENCY STOP
	 */
	if ((input.command != MOTOR_CMD_START) && (input.command != MOTOR_CMD_STOP)
			&& (input.command != MOTOR_CMD_EMERGENCY_STOP)) {
		ULOG_WARNING("Invalid motor command: %u", (unsigned int )input.command);
		return;
	}
	/*
	 * Direction and speed are checked only for a normal
	 * START command (STOP / E-STOP ignore both bytes).
	 */
	if (input.command == MOTOR_CMD_START) {
		if ((input.dir != FORWARD) && (input.dir != REVERSE)) {
			ULOG_WARNING("Invalid direction: %u", (unsigned int )input.dir);
			return;
		}
		if (input.speed > 95U) {
			ULOG_WARNING("Invalid RPM: %u", input.speed);
			return;
		}
	}

	/*
	 * Emergency stop latches: both motors stop now and the automatic
	 * feed cycle stays suspended until an explicit manual START
	 * clears the latch. Works from every command port (BT, USART2,
	 * RS485) because they all pass through this handler.
	 */
	if (input.command == MOTOR_CMD_EMERGENCY_STOP) {
		UART_LatchEmergencyStop();

		/* The helper already drove the motors; posting again below would
		 * just queue a second, identical emergency stop. */
		return;
	}

	if ((input.command == MOTOR_CMD_START) && (g_estop_latched != 0U)) {
		g_estop_latched = 0U;
		(void)EEPROM_Write_EStop(0U);
		ULOG_INFO("E-STOP latch cleared by manual START");
	}

	UART_SendMotorCommand(input.motor, input.command, input.dir, input.speed);
}

static void UART_ProcessConfigCommand(uint8_t *data, uint16_t length) {
	uint32_t on_time;
	uint32_t off_time;
	/* LEN 10 frames keep whatever window is already stored */
	uint8_t start_hour = g_eeprom_config.start_hour;
	uint8_t start_minute = g_eeprom_config.start_minute;
	uint8_t stop_hour = g_eeprom_config.stop_hour;
	uint8_t stop_minute = g_eeprom_config.stop_minute;

	if (data == NULL) {
		return;
	}
	if ((length != CONFIG_PAYLOAD_LENGTH)
			&& (length != CONFIG_PAYLOAD_LENGTH_HOURS)
			&& (length != CONFIG_PAYLOAD_LENGTH_LEGACY)) {
		ULOG_WARNING("Invalid CONFIG length: %u", length);
		return;
	}

	/* Dump the received CONFIG payload on the USB console as well. */
	Telemetry_LogConfigPayload(data, length);

	if (data[0] >= CONFIG_KG_COUNT) {
		ULOG_WARNING("Invalid KG index: %u", data[0]);
		return;
	}
	if (data[1] >= CONFIG_PELLET_COUNT) {
		ULOG_WARNING("Invalid pellet index: %u", data[1]);
		return;
	}
	on_time = ((uint32_t) data[2] << 24) | ((uint32_t) data[3] << 16)
			| ((uint32_t) data[4] << 8) | (uint32_t) data[5];
	off_time = ((uint32_t) data[6] << 24) | ((uint32_t) data[7] << 16)
			| ((uint32_t) data[8] << 8) | (uint32_t) data[9];

	if ((on_time == 0U) || (off_time == 0U) || (on_time > CONFIG_TIME_MAX_SEC)
			|| (off_time > CONFIG_TIME_MAX_SEC)) {
		ULOG_WARNING("Invalid CONFIG time");
		return;
	}

	if (length == CONFIG_PAYLOAD_LENGTH) {
		/* LEN 14: full HH:MM -> HH:MM window (e.g. 20:30 -> 20:45) */
		start_hour = data[10];
		start_minute = data[11];
		stop_hour = data[12];
		stop_minute = data[13];
	} else if (length == CONFIG_PAYLOAD_LENGTH_HOURS) {
		/* LEN 12: hour-only window, minutes pinned to :00 */
		start_hour = data[10];
		stop_hour = data[11];
		start_minute = 0U;
		stop_minute = 0U;
	}

	if ((start_hour >= 24U) || (stop_hour >= 24U) || (start_minute >= 60U)
			|| (stop_minute >= 60U)) {
		ULOG_WARNING("Invalid CONFIG window: %02u:%02u..%02u:%02u", start_hour,
				start_minute, stop_hour, stop_minute);
		return;
	}

	g_eeprom_config.kg_index = data[0];
	g_eeprom_config.pellet_index = data[1];
	g_eeprom_config.on_time_sec = on_time;
	g_eeprom_config.off_time_sec = off_time;
	g_eeprom_config.start_hour = start_hour;
	g_eeprom_config.start_minute = start_minute;
	g_eeprom_config.stop_hour = stop_hour;
	g_eeprom_config.stop_minute = stop_minute;

	g_config_source = 0U;
	/* New configuration = new interval count (bytes 28-29). */
	Telemetry_ResetInterval();
	EEPROM_Write_Config();
	ULOG_INFO("\r\nCONFIG SAVED");
	ULOG_INFO("KG     : %u", g_eeprom_config.kg_index);
	ULOG_INFO("PELLET : %u", g_eeprom_config.pellet_index);
	ULOG_INFO("ON     : %lu sec", (unsigned long )g_eeprom_config.on_time_sec);
	ULOG_INFO("OFF    : %lu sec", (unsigned long )g_eeprom_config.off_time_sec);
	ULOG_INFO("WINDOW : %02u:%02u -> %02u:%02u", g_eeprom_config.start_hour,
			g_eeprom_config.start_minute, g_eeprom_config.stop_hour,
			g_eeprom_config.stop_minute);

	EEPROM_Read_Config();
}

static void UART_ProcessEEPROMReadCommand(uint8_t *data, uint16_t length) {
	if (length != 0U) {
		ULOG_WARNING("Invalid EEPROM READ length: %u", length);
		return;
	}
	ULOG_INFO("EEPROM READ command received");
	EEPROM_Read_Config();
}

/*
 * Wi-Fi provisioning over the USB CDC port only (enforced in
 * UART_ProcessCommand):
 *
 *   09 <LEN> <ssidLen> <SSID bytes> <password bytes> 0D 0A
 *
 * LEN = 1 + ssidLen + passLen. SSID 1..32 printable ASCII bytes, password
 * 0..63 printable ASCII bytes (0 = open network). The pair is written to
 * EEPROM, read back verified, then a fresh protocol descriptor is pushed to
 * the ESP32; the ESP32's applyDescriptorRuntime() sees the changed Wi-Fi TLV
 * and reconnects on its own. No reboot is needed.
 */
static void UART_ProcessWifiCommand(uint8_t *data, uint16_t length) {
	uint8_t ssidLen;
	uint16_t passLen;

	if ((data == NULL) || (length < 2U)) {
		ULOG_WARNING("Invalid Wi-Fi command length: %u", length);
		return;
	}

	ssidLen = data[0];
	if ((ssidLen == 0U) || (ssidLen > PROTOCOL_WIFI_SSID_MAX) ||
		((uint16_t)(1U + ssidLen) > length)) {
		ULOG_WARNING("Invalid Wi-Fi SSID length: %u (payload %u)",
				ssidLen, length);
		return;
	}

	passLen = (uint16_t)(length - 1U - ssidLen);
	if (passLen > PROTOCOL_WIFI_PASSWORD_MAX) {
		ULOG_WARNING("Invalid Wi-Fi password length: %u", passLen);
		return;
	}

	if (ProtocolConfig_SetWifiCredentials(&data[1], ssidLen,
			&data[1U + ssidLen], passLen) == 0U) {
		ULOG_ERROR("Wi-Fi credentials rejected (invalid text or EEPROM write/verify failed)");
		return;
	}

	ULOG_INFO("Wi-Fi credentials saved over USB: SSID %u bytes, password %u bytes",
			ssidLen, passLen);
	ULOG_INFO("Wi-Fi password is %s", (passLen == 0U) ? "empty (open network)" : "set");

	/* Push the updated descriptor; TelemetryTask is the only UART6 sender. */
	Telemetry_RequestDescriptor();
}

/*
 * AWS IoT command packet (Feeder Command Packet Format document),
 * wrapped by the ESP32 as: 06 22 <34 bytes> 0D 0A
 *
 *   [0-11]  device ID (12 raw bytes)
 *   [12-17] RTC: YY MM DD hh mm ss (UTC, 6 bytes)
 *   [18-22] five 0x00 bytes
 *   [23]    RTC weekday (UTC - echoed as the 7th timestamp byte)
 *   [24]    command: 01 START, 02 PAUSE, 03 CONFIGURATION, 04 STOP
 *   [25-28] start_h start_m end_h end_m
 *   [29-30] food quantity, pellet size (raw UInt8 each)
 *   [31-33] reserved (0x00)
 *
 * The embedded RTC is IST while the cloud command carries a UTC timestamp:
 * applying it would shift every daily window by 5:30, so it is
 * printed for traceability and then ignored.
 */
static void UART_ProcessMQTTCommand(uint8_t *data, uint16_t length) {
	uint8_t command;
	uint8_t start_hour;
	uint8_t start_minute;
	uint8_t stop_hour;
	uint8_t stop_minute;
	uint8_t food_quantity;
	uint8_t pellet_size;
	uint8_t kg_index;
	uint8_t pellet_index;
	uint8_t schedule_changed = 0U;
	uint8_t start_schedule_diff = 0U;
	uint8_t start_feed_diff = 0U;
	uint8_t status = CMD_ACK_STATUS_APPLIED;

	if ((data == NULL) || (length != 34U)) {
		ULOG_WARNING("Invalid MQTT packet length: %u", length);
		return;
	}

	/* Store the five cloud-issued parameters (MQTT command bytes 18-22) so
	 * the config packet can echo them back on a cloud-config packet. */
	memcpy(g_eeprom_config.cloud_data, &data[18], 5U);
	ULOG_INFO("MQTT cloud params stored: %02X %02X %02X %02X %02X",
			data[18], data[19], data[20], data[21], data[22]);

	/*----------------------------------------------------
	 * 34-byte MQTT packet
	 *
	 * 0-11  : Device ID
	 * 12-17 : RTC UTC (YY MM DD hh mm ss)
	 * 18-22 : five 0x00 bytes
	 * 23    : RTC weekday (UTC, echoed as the 7th timestamp byte)
	 * 24    : Command
	 * 25    : Start hour
	 * 26    : Start minute
	 * 27    : Stop hour
	 * 28    : Stop minute
	 * 29    : Food quantity (raw UInt8 from backend)
	 * 30    : Pellet size (raw UInt8 from backend)
	 * 31-33 : Reserved
	 *----------------------------------------------------*/

	command = data[24];
	start_hour = data[25];
	start_minute = data[26];
	stop_hour = data[27];
	stop_minute = data[28];
	food_quantity = data[29];
	pellet_size = data[30];

	/*----------------------------------------------------
	 * Device ID check
	 *----------------------------------------------------*/

	if (memcmp(data, (const void*) UID_BASE, 12U) != 0) {
		ULOG_WARNING("MQTT device ID differs from this unit's UID");

		/*
		 * Keep current behavior for now:
		 * warn only, do not reject.
		 */
	}

	/*----------------------------------------------------
	 * Print received MQTT data
	 *----------------------------------------------------*/

	ULOG_INFO(
			"MQTT CMD 0x%02X  schedule %02u:%02u -> %02u:%02u  food=%u  pellet=%u",
			command, start_hour, start_minute, stop_hour, stop_minute,
			food_quantity, pellet_size);

	ULOG_INFO("MQTT RTC UTC: 20%02u-%02u-%02u %02u:%02u:%02u wd=%u", data[12],
			data[13], data[14], data[15], data[16], data[17], data[23]);

	/*----------------------------------------------------
	 * Reserved bytes must be zero
	 *----------------------------------------------------*/

	if ((data[31] != 0U) || (data[32] != 0U) || (data[33] != 0U)) {
		ULOG_WARNING("MQTT reserved bytes non-zero: %02X %02X %02X", data[31],
				data[32], data[33]);
	}

	/*----------------------------------------------------
	 * Validate schedule
	 *----------------------------------------------------*/

	/*----------------------------------------------------
	 * STOP is answered before anything else.
	 *
	 * A bad schedule makes this function return early, which is right for
	 * the commands that actually apply one (START, CONFIGURATION) but wrong
	 * for STOP. A stop that gets dropped because the broker sent a stale or
	 * blank schedule alongside it leaves the feeder running - the exact
	 * outcome the button exists to prevent.
	 *
	 * STOP also ignores the rest of the payload entirely: it must not be
	 * able to rewrite the schedule or feed settings as a side effect.
	 *----------------------------------------------------*/

	if (command == 0x04U) {
		if (g_estop_latched != 0U) {
			ULOG_INFO("MQTT STOP: emergency stop already latched");
			status = CMD_ACK_STATUS_ALREADY_STOPPED;
		} else {
			UART_LatchEmergencyStop();
			status = CMD_ACK_STATUS_APPLIED;
		}

		UART_SendCloudCommandAck(data, status);

		return;
	}

	if ((start_hour >= 24U) || (stop_hour >= 24U) || (start_minute >= 60U)
			|| (stop_minute >= 60U)) {
		ULOG_WARNING("MQTT invalid schedule: %02u:%02u..%02u:%02u", start_hour,
				start_minute, stop_hour, stop_minute);

		UART_SendCloudCommandAck(data, CMD_ACK_STATUS_REJECTED);

		return;
	}

	/*----------------------------------------------------
	 * Map raw backend values to firmware duty-table indices.
	 *
	 * food_quantity = 0 means "not provided" -> keep existing.
	 * pellet_size   = 0 means "not provided" -> keep existing.
	 *----------------------------------------------------*/

	if (food_quantity != 0U) {
		kg_index = MQTT_MapPelletSize(food_quantity);
	} else {
		kg_index = g_eeprom_config.kg_index;
	}

	if (pellet_size != 0U) {
		pellet_index = MQTT_MapValueToIndex(pellet_size, mqtt_pellet_kg,
				CONFIG_PELLET_COUNT);
	} else {
		pellet_index = g_eeprom_config.pellet_index;
	}

	/*----------------------------------------------------
	 * Process command
	 *----------------------------------------------------*/

	switch (command) {
	case 0x01U:
		/* START */

		/*
		 * Decide the result before changing anything: if nothing is paused
		 * or latched and the payload does not alter the stored schedule or
		 * feed settings, this START changes no state.
		 */
		{
			if ((start_hour != 0U) || (start_minute != 0U)
					|| (stop_hour != 0U) || (stop_minute != 0U)) {
				if ((start_hour != g_eeprom_config.start_hour)
						|| (start_minute != g_eeprom_config.start_minute)
						|| (stop_hour != g_eeprom_config.stop_hour)
						|| (stop_minute != g_eeprom_config.stop_minute)) {
					start_schedule_diff = 1U;
				}
			}

			if ((food_quantity != 0U)
					&& (kg_index != g_eeprom_config.kg_index)) {
				start_feed_diff = 1U;
			}
			if ((pellet_size != 0U)
					&& (pellet_index != g_eeprom_config.pellet_index)) {
				start_feed_diff = 1U;
			}

			if ((g_feed_paused == 0U) && (g_estop_latched == 0U)
					&& (start_schedule_diff == 0U)
					&& (start_feed_diff == 0U)) {
				status = CMD_ACK_STATUS_ALREADY_STARTED;
			}
		}

		/*
		 * An explicit START from the app is a deliberate manual start,
		 * so it clears the E-STOP latch exactly like a wired START does.
		 * Without this the app's STOP button would be a one-way door:
		 * feeding could never be resumed without physical access to the
		 * unit, which is not what the button implies.
		 */
		if (g_estop_latched != 0U) {
			g_estop_latched = 0U;
			(void)EEPROM_Write_EStop(0U);
			ULOG_INFO("MQTT START: E-STOP latch cleared");
		}

		if (g_feed_paused != 0U) {
			g_feed_paused = 0U;

			ULOG_INFO("MQTT START: feed resumed");
		} else {
			ULOG_INFO("MQTT START: feed not paused");
		}

		/*
		 * Apply schedule sent by backend.
		 */

		if (start_schedule_diff != 0U) {
			g_eeprom_config.start_hour = start_hour;
			g_eeprom_config.start_minute = start_minute;
			g_eeprom_config.stop_hour = stop_hour;
			g_eeprom_config.stop_minute = stop_minute;

			schedule_changed = 1U;

			ULOG_INFO("MQTT START schedule: %02u:%02u -> %02u:%02u", start_hour,
					start_minute, stop_hour, stop_minute);
		}

		/*
		 * Apply pellet size and kg/hr.
		 */

		if (start_feed_diff != 0U) {
			g_eeprom_config.kg_index = kg_index;
			g_eeprom_config.pellet_index = pellet_index;

			ULOG_INFO(
					"MQTT START food=%u (pellet size) -> kg_index=%u, pellet=%u (kg/hr) -> pellet_index=%u",
					food_quantity, kg_index, pellet_size, pellet_index);
		}

		UART_SendCloudCommandAck(data, status);

		if ((schedule_changed != 0U) || (start_feed_diff != 0U)) {
			g_config_source = 0U;
			/* New configuration = new interval count (bytes 28-29). */
			Telemetry_ResetInterval();
			EEPROM_Write_Config();
		}

		break;

	case 0x02U:
		/* PAUSE */

		if (g_feed_paused != 0U) {
			ULOG_INFO("MQTT PAUSE: feed already paused");
			status = CMD_ACK_STATUS_ALREADY_PAUSED;
		} else {
			g_feed_paused = 1U;
			status = CMD_ACK_STATUS_APPLIED;

			ULOG_WARNING("MQTT PAUSE: feed suspended until MQTT START");
		}

		UART_SendCloudCommandAck(data, status);

		break;

	case 0x03U:
		/* CONFIGURATION */

		/*
		 * Save schedule.
		 */

		g_eeprom_config.start_hour = start_hour;
		g_eeprom_config.start_minute = start_minute;
		g_eeprom_config.stop_hour = stop_hour;
		g_eeprom_config.stop_minute = stop_minute;

		/*
		 * Save pellet size and kg/hr (mapped to indices).
		 */

		g_eeprom_config.kg_index = kg_index;
		g_eeprom_config.pellet_index = pellet_index;

		g_config_source = 0U;

		/* Report before the save reboots the unit. */
		UART_SendCloudCommandAck(data, CMD_ACK_STATUS_APPLIED);

		/* New configuration = new interval count (bytes 28-29). */
		Telemetry_ResetInterval();
		EEPROM_Write_Config();

		ULOG_INFO(
				"MQTT CONFIG SAVED: %02u:%02u -> %02u:%02u  pellet_size=%u (idx %u)  kg/hr=%u (idx %u)",
				start_hour, start_minute, stop_hour, stop_minute, food_quantity,
				kg_index, pellet_size, pellet_index);

		break;

	default:

		ULOG_WARNING("Unknown MQTT command code: 0x%02X", command);

		UART_SendCloudCommandAck(data, CMD_ACK_STATUS_REJECTED);

		break;
	}
}

/*
 * Day of week for a calendar date, in the RTC's own numbering:
 * 1 = Monday ... 7 = Sunday (the RTC_WEEKDAY_* values).
 *
 * The STM32F4 RTC never derives WDAY from the calendar: it is a plain
 * writable field, and the date is written here without the ESP32 sending a
 * weekday (the 0x03 frame only carries HH MM SS DD MM YY). Leaving the old
 * hard-coded RTC_WEEKDAY_MONDAY put "Monday" in /command/response byte 23 for
 * every date, so the date is run back into the day before it is stored.
 *
 * Sakamoto's algorithm yields 0 = Sunday .. 6 = Saturday, so 0 maps to 7.
 */
static uint8_t UART_WeekdayFromDate(uint8_t year, uint8_t month, uint8_t day) {
	static const uint8_t offset[12] = { 0, 3, 2, 5, 0, 3, 5, 1, 4, 6, 2, 4 };
	uint16_t y = (uint16_t)(year + (year < 70U ? 2000U : 1900U));
	uint8_t w;

	if (month < 3U) {
		y -= 1U;
	}

	w = (uint8_t)((y + (y / 4U) - (y / 100U) + (y / 400U)
			+ offset[month - 1U] + day) % 7U);

	return (uint8_t)((w == 0U) ? 7U : w);
}

static void UART_ProcessSetRTCCommand(uint8_t *data, uint16_t length) {
	/*
	 * RTC update from ESP32.
	 *
	 * Actual parsing should match the existing
	 * RTC_Update_From_ESP32() packet format.
	 */
	RTC_TimeTypeDef time = { 0 };
	RTC_DateTypeDef date = { 0 };
	ULOG_INFO("RTC command received, length=%u", length);

	/* Frame must at least carry HH MM SS DD MM YY */
	if ((data == NULL) || (length < 6U)) {
		ULOG_WARNING("Invalid RTC command length: %u", length);
		return;
	}

	/*
	 * Link liveness is not stamped here any more.
	 *
	 * UART_HandleEvent() stamps every valid frame from the ESP32, whatever its
	 * command, so the badge no longer depends on the RTC packet's cadence -
	 * and an RTC frame with an out-of-range time still counts as proof that
	 * the wire is alive, exactly as before.
	 */
	/*
	 * RTC UART packet:
	 *
	 * Byte 0 : Hours
	 * Byte 1 : Minutes
	 * Byte 2 : Seconds
	 * Byte 3 : Date
	 * Byte 4 : Month
	 * Byte 5 : Year
	 */
	ULOG_DEBUG("RTC DATA: ");
	for (uint16_t i = 0U; i < 6U; i++) {
		ULOG_DEBUG("%02X ", data[i]);
	}
	ULOG_DEBUG("\r\n");
	/* Validate time */
	if ((data[0] > 23U) || (data[1] > 59U) || (data[2] > 59U)) {
		ULOG_WARNING("Invalid RTC time");
		return;
	}
	/* Validate date */
	if ((data[3] < 1U) || (data[3] > 31U) || (data[4] < 1U) || (data[4] > 12U)
			|| (data[5] > 99U)) {
		ULOG_WARNING("Invalid RTC date");
		return;
	}
	/* Set time */
	time.Hours = data[0];
	time.Minutes = data[1];
	time.Seconds = data[2];
	time.DayLightSaving = RTC_DAYLIGHTSAVING_NONE;
	time.StoreOperation = RTC_STOREOPERATION_RESET;
	if (HAL_RTC_SetTime(&hrtc, &time, RTC_FORMAT_BIN) != HAL_OK) {
		ULOG_ERROR("RTC SET TIME ERROR");
		return;
	}
	/* Set date */
	date.Date = data[3];
	date.Month = data[4];
	date.Year = data[5];
	date.WeekDay = UART_WeekdayFromDate(data[5], data[4], data[3]);
	if (HAL_RTC_SetDate(&hrtc, &date, RTC_FORMAT_BIN) != HAL_OK) {
		ULOG_ERROR("RTC SET DATE ERROR");
		return;
	}
	HAL_RTCEx_BKUPWrite(&hrtc, RTC_BKP_DR1, 0x1234U);
	ULOG_INFO("RTC UPDATED FROM ESP32");
	ULOG_INFO("TIME : %02u:%02u:%02u", time.Hours, time.Minutes, time.Seconds);
	ULOG_INFO("DATE : %02u/%02u/20%02u", date.Date, date.Month, date.Year);
}

/*
 * Pull one complete frame out of a port's receive buffer.
 *
 * Returns 1 and fills `out`/`out_length` with command + length + payload (the
 * CR LF is stripped, which is what UART_ProcessCommand expects) when a whole,
 * correctly terminated frame sits at the head of the buffer. Returns 0 when
 * more bytes are needed, or after discarding a byte that cannot start a frame.
 *
 * Called with interrupts disabled (see UART_HandleEvent), so it can move bytes
 * in the buffer the receive ISR appends to.
 *
 * The old version extracted at most one frame per event and then wiped the
 * whole buffer. When two frames arrived close together - an RTC packet
 * followed by a telemetry ACK, exactly what happens when the ESP32 answers
 * while it is also sending its clock - the second was thrown away. A dropped
 * ACK looks like a dead cloud link, so the caller now drains every frame.
 *
 * A byte that cannot start a frame (length byte that cannot fit, or no CRLF
 * where the length says the frame must end) is dropped one at a time. That
 * resynchronises after line noise or a truncated frame instead of waiting for
 * the 80-byte overflow.
 */
static uint8_t UART_TakeFrame(Uart_Struct_t *uart, uint8_t *out,
		uint16_t *out_length) {
	uint16_t total;
	uint16_t remaining;

	while (uart->rxCount >= 4U) {
		/* Byte 1 = payload length; frame = cmd + len + payload + CR LF */
		total = 4U + (uint16_t) uart->rxBuffer[1];

		if (total > RX_BUFFER_SIZE) {
			/* No frame that large fits this buffer: drop the byte. */
			memmove((void*) uart->rxBuffer, (const void*) &uart->rxBuffer[1],
					(size_t) (uart->rxCount - 1U));
			uart->rxCount--;
			continue;
		}

		if (uart->rxCount < total) {
			/* Incomplete frame: wait for the rest. */
			return 0U;
		}

		if ((uart->rxBuffer[total - 2U] != '\r')
				|| (uart->rxBuffer[total - 1U] != '\n')) {
			/* Not terminated where the length says: drop the byte. */
			memmove((void*) uart->rxBuffer, (const void*) &uart->rxBuffer[1],
					(size_t) (uart->rxCount - 1U));
			uart->rxCount--;
			continue;
		}

		/* Complete: copy command + length + payload, strip CR LF. */
		*out_length = (uint16_t) (total - 2U);
		memcpy(out, (const void*) uart->rxBuffer, *out_length);

		remaining = (uint16_t) (uart->rxCount - total);
		if (remaining > 0U) {
			memmove((void*) uart->rxBuffer,
					(const void*) &uart->rxBuffer[total], (size_t) remaining);
		}
		uart->rxCount = (uint8_t) remaining;

		return 1U;
	}

	return 0U;
}

static void UART_ProcessTelemetryAck(uint8_t *data, uint16_t length) {
	uint8_t status;

	if (data == NULL) {
		return;
	}

	/*
	 * ACK payload
	 *
	 * LEN 2 (current ESP32): <0x00> <status>
	 * LEN 1 (older firmware): <status>
	 *
	 * 0x01 = telemetry published and accepted by AWS.
	 *
	 * The frame no longer carries a sequence number, so the first payload
	 * byte is ignored (it is a fixed 0x00 from the ESP32) and any valid status
	 * confirms the frame in flight.
	 */
	if (length == 2U) {
		status = data[1];
	} else if (length == 1U) {
		status = data[0];
	} else {
		ULOG_WARNING("Invalid Telemetry ACK length: %u", length);
		return;
	}

	if (status != 0x01U) {
		ULOG_WARNING("Invalid Telemetry ACK: 0x%02X", status);
		return;
	}

	/*
	 * Notify TelemetryTask that ACK was received.
	 */
	Telemetry_NoteAck();

	/*
	 * ACK console line commented out - same reason as the status frame: the
	 * sensor block owns the console now. Telemetry_NoteAck() above still
	 * records the ACK for the link state and retry logic.
	 */
}

/*
 * ESP32 status frame (1 Hz): 07 03 <wifi> <cloud> <rssi> 0D 0A
 *
 * Kept separate from the RTC frame so the display follows Wi-Fi and AWS in
 * about a second, and so the link stays visible before NTP has ever synced.
 * Arrival of this frame also refreshes the link tick (UART_HandleEvent does
 * that for every valid frame), so a unit that is up but has no time yet shows
 * a green ESP badge instead of a red one.
 */
static void UART_ProcessStatusCommand(uint8_t *data, uint16_t length) {
	if ((data == NULL) || (length != 3U)) {
		ULOG_WARNING("Invalid STATUS length: %u", length);
		return;
	}

	Telemetry_NoteEspStatus(data[0], data[1], (int8_t) data[2]);

	/*
	 * The protocol descriptor is requested only when the ESP32 says it needs
	 * one (RSSI = -128 marker sent while it has no valid descriptor). Asking
	 * on every 5 s liveness handshake made the STM32 re-send the whole
	 * descriptor every 5 s, which made the ESP32 print the "DESCRIPTOR
	 * ACCEPTED" banner and rebuild topics/NTP over and over.
	 */
	if ((int8_t) data[2] == -128)
	{
		Telemetry_RequestDescriptor();
	}

	/*
	 * ESP32 status console line commented out: the 1 Hz status frame would
	 * otherwise put four extra lines a second on the same console that now
	 * carries the 1 Hz sensor block. Link state is still consumed by
	 * Telemetry_NoteEspStatus() above and shown on the panel/LEDs.
	 */
	/* ULOG_DEBUG("ESP32 STATUS: wifi=%u cloud=%u rssi=%d dBm", data[0], data[1],
			(int) (int8_t) data[2]); */
}

static void UART_ProcessCommand(uint8_t *buffer, uint16_t length,
		uint8_t usbOnlyAllowed) {
	uint8_t command;
	uint8_t dataLength;
	UART_CommandHandler_t handler;

	if (buffer == NULL)
		return;
	if (length < 2U) {
		ULOG_WARNING("Invalid UART packet length: %u", length);
		return;
	}

	command = buffer[0];
	dataLength = buffer[1];
	if (length != (uint16_t) (2U + dataLength)) {
		ULOG_WARNING("UART length mismatch: CMD=0x%02X LEN=%u RX=%u", command,
				dataLength, length);
		return;
	}

	if ((command >= UART_CMD_MOTOR) && (command <= UART_CMD_WIFI)) {
		if ((command == UART_CMD_WIFI) && (usbOnlyAllowed == 0U)) {
			ULOG_WARNING("Wi-Fi provisioning is only accepted on USB CDC");
			return;
		}
		handler = UART_CommandTable[command - UART_CMD_MOTOR];
		if (handler != NULL) {
			handler(&buffer[2], dataLength);
		}
	} else {
		ULOG_WARNING("Unknown UART command: 0x%02X", command);
	}
}

static void UART_HandleEvent(Uart_Struct_t *uart) {
	uint8_t frame[RX_BUFFER_SIZE];
	uint16_t length;
	uint32_t primask;

	/*
	 * Drain every complete frame, not just the first.
	 *
	 * Each frame is copied out inside a critical section, then processed with
	 * interrupts enabled: a byte arriving from the ISR cannot corrupt the copy
	 * or be cleared along with the frame being handled.
	 */
	for (;;) {
		length = 0U;

		primask = __get_PRIMASK();
		__disable_irq();

		if (UART_TakeFrame(uart, frame, &length) == 0U) {
			if (primask == 0U) {
				__enable_irq();
			}
			return;
		}

		if (primask == 0U) {
			__enable_irq();
		}

		/*
		 * Any well-framed ESP32 packet proves the ESP32 is powered, running
		 * and driving its TX - not just the RTC packet. During the day the
		 * 5 s time push keeps this fresh; the handshake, an ACK or an MQTT
		 * reply refreshes it too.
		 */
		if (uart == &gWiFi) {
			Telemetry_NoteEspFrame();
		}

		UART_ProcessCommand(frame, length, (uart == &gUsb) ? 1U : 0U);
	}
}

void UartRxTask(void *argument) {
	ULOG_INFO("UartRxtask Init");
	uint32_t flags;

	/*
	 * Two hardware ports are listened to, not three.
	 *
	 * huart2 used to be the third: the log output went out of it and the motor
	 * command stream came in on it. Both are on the USB CDC port now, so huart2
	 * is left initialised (Cube generates that, and the pins cost nothing to
	 * configure) but nothing is attached to it. Its RX interrupt is likewise
	 * gone from HAL_UART_RxCpltCallback() below - if it is ever needed again,
	 * put it back there rather than adding a third branch to this task.
	 */
	HAL_UART_Receive_IT(&huart1, (uint8_t*) &gRS485.rxByte, 1);
	HAL_UART_Receive_IT(&huart6, (uint8_t*) &gWiFi.rxByte, 1);

	while (1) {
		flags = osEventFlagsWait(UartRxEventHandle,
		UART_EVENT_RS485 | UART_EVENT_ESP32 | UART_EVENT_USB,
		osFlagsWaitAny,
		osWaitForever);
		if (flags & osFlagsError) {
			ULOG_ERROR("UartRxTask Event Error: 0x%08lX", flags);
			continue;
		}
		if (flags & UART_EVENT_RS485)
			UART_HandleEvent(&gRS485);
		if (flags & UART_EVENT_ESP32)
			UART_HandleEvent(&gWiFi);
		if (flags & UART_EVENT_USB)
			UART_HandleEvent(&gUsb);
	}
}

/*
 * Bytes arrived on the USB CDC port.
 *
 * USB interrupt context. The only things safe here are copying bytes and
 * raising an event flag, which is exactly what the UART receive interrupts do
 * for the other two ports - the frame parser runs in UartRxTask, woken by the
 * flag below.
 *
 * Overflow handling matches those ports: a frame that will not fit is thrown
 * away rather than half kept, so the parser resynchronises on the next CRLF
 * instead of wedging behind a truncated one.
 */
void UART_HandleUsbBytes(const uint8_t *bytes, uint16_t len) {
	uint16_t i;

	if (bytes == NULL) {
		return;
	}

	for (i = 0U; i < len; i++) {
		if (gUsb.rxCount < RX_BUFFER_SIZE) {
			gUsb.rxBuffer[gUsb.rxCount++] = bytes[i];
		} else {
			gUsb.rxCount = 0U;
		}

		/* The parser is only woken on a line ending, exactly as on the UART
		 * ports: a command may arrive in several USB packets and waiting for
		 * the CRLF is what tells us it is complete. */
		if ((bytes[i] == '\r') || (bytes[i] == '\n')) {
			osEventFlagsSet(UartRxEventHandle, UART_EVENT_USB);
		}
	}
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart) {
	if (huart->Instance == USART1) //rs485
	{
		if (gRS485.rxCount < RX_BUFFER_SIZE) {
			gRS485.rxBuffer[gRS485.rxCount++] = gRS485.rxByte;
		} else {
			gRS485.rxCount = 0U;
		}
		if ((gRS485.rxByte == '\r') || (gRS485.rxByte == '\n'))
			osEventFlagsSet(UartRxEventHandle, UART_EVENT_RS485);
		HAL_UART_Receive_IT(&huart1, (uint8_t*) &gRS485.rxByte, 1);
	} else if (huart->Instance == USART6) //esp32
	{
		if (gWiFi.rxCount < RX_BUFFER_SIZE) {
			gWiFi.rxBuffer[gWiFi.rxCount++] = gWiFi.rxByte;
		} else {
			gWiFi.rxCount = 0U;
		}
		if ((gWiFi.rxByte == '\r') || (gWiFi.rxByte == '\n')) {
			osEventFlagsSet(UartRxEventHandle, UART_EVENT_ESP32);
		}
		HAL_UART_Receive_IT(&huart6, (uint8_t*) &gWiFi.rxByte, 1);
	}
}

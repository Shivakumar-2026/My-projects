/*
 * Telemetry_task.c
 *
 *  Created on: 05-September-2026
 *      Author: Shivakumar
 */

/* Includes ------------------------------------------------------------------*/
#include "Telemetry_task.h"
#include "Motor_task.h"
#include "Sensor_task.h"
#include "EEPROM.h"
#include "ProtocolConfig.h"
#include "ulog.h"

/* External functions */

/* See Telemetry_task.h. */
volatile uint8_t g_cloud_connected = 0U;
/*
 * ESP32 link state. Stamped by UartRxTask when it applies an RTC frame, read
 * by DisplayTask and KeypadTask.
 *
 * The tick is written before the "seen" byte, and Telemetry_EspLinkUp() reads
 * them in that order, so a reader can never see seen == 1 with a tick that has
 * not been stored yet. Both are naturally atomic on Cortex-M4; nothing else
 * needs a lock.
 */
volatile uint32_t g_esp_last_seen_tick = 0U;
volatile uint8_t  g_esp_seen = 0U;

/* Boot config frame waiting for the ESP32 link (see Telemetry_task.h). */
volatile uint8_t g_config_tx_pending = 0U;

/*
 * Protocol descriptor waiting to be sent. Set at boot and re-armed whenever the
 * ESP32 sends its 0x07 handshake, which it repeats until it has a valid
 * descriptor. Cleared by Telemetry_SendPendingConfig() once all chunks are out.
 */
volatile uint8_t g_protocol_tx_pending = 1U;

/* True after STM32 restart: suppress telemetry until ESP32 proves its UART is alive. */
volatile uint8_t g_telemetry_post_restart_suppress = 0U;

/* last_heartbeat_send_tick: timestamp of last heartbeat send.
 * Drives the 10-second heartbeat that runs only while the feed cycle is idle
 * (outside the daily window, paused, or emergency-stopped); while feeding,
 * the per-OFF-gap telemetry frame is the keep-alive instead. Initialized to 0,
 * and the kernel tick counter also starts at 0 after reset, so the first
 * heartbeat goes out one full period after boot (10 s) if still idle. */
static uint32_t last_heartbeat_send_tick = 0U;

/*
 * Current feed interval number, 1-based.
 *
 * Bytes 28-29 of the telemetry frame used to carry the configured ON and OFF
 * times. They now report "which interval has passed now", counted from the
 * last configuration or the last completed feed day: the first frame of a
 * day reports 1, the 22nd reports 22.
 *
 * Incremented exactly once in TelemetryTask, just before the retry loop, so
 * every retry of the same frame reports the same number. Keeping it out of
 * Telemetry_BuildPacket() also keeps that function a pure builder - the
 * config report calls it to render the frame without consuming an interval.
 *
 * Telemetry_ResetInterval() puts it back to zero: the feed scheduler calls it
 * when the daily window closes (the day is complete), and every path that
 * applies a new configuration calls it before saving. The scheduled daily
 * restart also zeroes it, but the day boundary must not depend on that reboot
 * - a window that spans the whole day is rebooted mid-day.
 *
 * Every access is inside a task critical section: a configuration task can
 * preempt TelemetryTask between the read and the write of the increment, and
 * a reset landing in that gap would otherwise be lost.
 */
static uint16_t telemetry_interval_no = 0U;

void Telemetry_ResetInterval(void)
{
    taskENTER_CRITICAL();
    telemetry_interval_no = 0U;
    taskEXIT_CRITICAL();
}
/*
 * Latest connection handshake from the ESP32 (command 0x07). Written by
 * UartRxTask, read by DisplayTask, KeypadTask and Telemetry_EspConnected().
 * Bytes are naturally atomic on Cortex-M4, and a torn read across two of
 * them only costs one repaint, so no lock is taken here.
 */
volatile uint8_t g_esp_status_seen = 0U;
volatile uint8_t g_esp_wifi_state  = 0U;
volatile uint8_t g_esp_cloud_state = 0U;
volatile int8_t  g_esp_rssi        = 0;

void Telemetry_NoteEspFrame(void)
{
    g_esp_last_seen_tick = osKernelGetTickCount();
    g_esp_seen = 1U;

    /* First valid ESP32 frame after a restart means its UART RX is running.
     * Clear the post-restart telemetry suppress flag so telemetry can send
     * on the next OFF gap instead of being blocked forever. */
    g_telemetry_post_restart_suppress = 0U;

    /* The first frame after an ESP32 reset also means its UART RX is running,
     * so wake TelemetryTask to release the queued protocol descriptor and boot
     * config frame. */
    if ((g_config_tx_pending != 0U) || (g_protocol_tx_pending != 0U))
    {
        (void)osEventFlagsSet(TelemetryPhaseEventHandle, TELEMETRY_CONFIG_SEND);
    }
}

/*
 * Re-arm the protocol descriptor. Called from the ESP32 0x07 handshake handler:
 * the ESP32 repeats the handshake until it has a valid descriptor, so an ESP32
 * that rebooted on its own gets the settings again without an STM32 reset.
 */
void Telemetry_RequestDescriptor(void)
{
    g_protocol_tx_pending = 1U;
    (void)osEventFlagsSet(TelemetryPhaseEventHandle, TELEMETRY_CONFIG_SEND);
}

uint8_t Telemetry_EspLinkUp(void)
{
    RTC_TimeTypeDef time;
    RTC_DateTypeDef date;
    uint32_t now;
    uint32_t min_of_day;

    if (g_esp_seen == 0U)
    {
        return 0U;          /* nothing heard yet: fail-safe red */
    }

    /*
     * The ESP32 only pushes time between 06:00 and 18:00, so overnight
     * silence is normal and the timeout must not be applied: the badge
     * lives off the last handshake until the pushes resume at dawn - which
     * is also when a dead ESP32 is finally caught. See ESP_LINK_TIMEOUT_MS
     * in Telemetry_task.h for why the window is padded at both ends.
     *
     * Time and date are read as a pair in the usual order (TR then DR), so
     * the RTC shadow register is unlocked the same way as everywhere else.
     */
    HAL_RTC_GetTime(&hrtc, &time, RTC_FORMAT_BIN);
    HAL_RTC_GetDate(&hrtc, &date, RTC_FORMAT_BIN);

    min_of_day = ((uint32_t)time.Hours * 60U) + time.Minutes;
    if ((min_of_day < ESP_PUSH_EXPECT_START_MIN) ||
        (min_of_day >= ESP_PUSH_EXPECT_STOP_MIN))
    {
        return 1U;          /* outside the push window: silence is normal */
    }

    now = osKernelGetTickCount();
    return (uint8_t)((now - g_esp_last_seen_tick) < ESP_LINK_TIMEOUT_MS);
}

void Telemetry_NoteEspStatus(uint8_t wifi, uint8_t cloud, int8_t rssi)
{
    g_esp_wifi_state  = wifi;
    g_esp_cloud_state = cloud;
    g_esp_rssi        = rssi;
    g_esp_status_seen = 1U;
}

/*
 * Cloud state as the ESP32 sees it.
 *
 * The ESP32 is the only device that knows whether the AWS socket is up, and
 * it says so in its connection handshake. Using that instead of the
 * telemetry ACK makes the panel independent of the send schedule:
 * TelemetryTask can be sitting in a long ON interval with no frame to send,
 * and the badge still follows a Wi-Fi drop as soon as the ESP32 reports it.
 *
 * If no handshake has ever arrived (old ESP32 firmware), fall back to the
 * ACK flag so the old behaviour is kept rather than pinning the badge to
 * "cloud down" forever.
 */

uint8_t Telemetry_CloudUp(void)
{
    if (Telemetry_EspLinkUp() == 0U)
    {
        return 0U;
    }

    if (g_esp_status_seen != 0U)
    {
        return (g_esp_cloud_state != 0U) ? 1U : 0U;
    }

    return (g_cloud_connected != 0U) ? 1U : 0U;
}

/*
 * What the panel shows: Wi-Fi-only "connected".
 *
 * green ESP badge + solid STATUS LED on 1, red badge + blinking LED on 0.
 * The handshake says whether the radio is up; the link timeout says whether
 * we still believe the ESP32 is alive at all (15 s of silence while time
 * pushes are expected - see Telemetry_EspLinkUp()). Either answer being
 * "not connected" shows red, so an unplugged ESP32 cannot leave a stale
 * green badge behind during the day.
 *
 * Firmware old enough to never send a handshake falls back to the telemetry
 * ACK flag, exactly as Telemetry_CloudUp() does.
 */

uint8_t Telemetry_EspConnected(void)
{
    if (Telemetry_EspLinkUp() == 0U)
    {
        return 0U;
    }

    if (g_esp_status_seen != 0U)
    {
        return (g_esp_wifi_state == 2U) ? 1U : 0U;
    }

    return (g_cloud_connected != 0U) ? 1U : 0U;
}

/*
 * Telemetry ACK.
 *
 * The frame carries no sequence number, so an ACK cannot be tied to a
 * particular retry. The retry loop clears TELEMETRY_ACK_RECEIVED before the
 * first transmit and the first ACK that arrives confirms the frame.
 */
void Telemetry_NoteAck(void)
{
    g_cloud_connected = 1U;
    (void)osEventFlagsSet(TelemetryAckEventHandle, TELEMETRY_ACK_RECEIVED);
}

/*
 * Feed-cycle state shared with the feed scheduler. The definitions live here
 * (rather than in main.c) so the telemetry module owns everything it consumes;
 * StartDefaultTask writes them and TelemetryTask reads them.
*/

volatile uint8_t  g_feed_cycle_active    = 0U;
volatile uint8_t  g_feed_phase_on        = 0U;
volatile uint16_t g_feed_peak_current_mA = 0U;
volatile uint8_t  g_feed_peak_valid      = 0U;

/* Typedef -------------------------------------------------------------------*/

/* Define --------------------------------------------------------------------*/

/* Macro ---------------------------------------------------------------------*/

/* Variables -----------------------------------------------------------------*/

/* Function prototypes -------------------------------------------------------*/

static void Telemetry_BuildPacket(uint8_t *packet)
{
    RTC_TimeTypeDef time = {0};
    RTC_DateTypeDef date = {0};

    uint32_t uid0;
    uint32_t uid1;
    uint32_t uid2;

    memset(packet, 0, TELEMETRY_PACKET_SIZE);

    /* Read RTC */
    HAL_RTC_GetTime(&hrtc, &time, RTC_FORMAT_BIN);
    HAL_RTC_GetDate(&hrtc, &date, RTC_FORMAT_BIN);

    /* Read STM32 96-bit UID */
    uid0 = HAL_GetUIDw0();
    uid1 = HAL_GetUIDw1();
    uid2 = HAL_GetUIDw2();

    /*
     * UART FRAME (50 bytes total)
     *
     * Byte 0      = 04  -> TELEMETRY
     * Byte 1      = 2E  -> 46 bytes payload (bytes 2..47)
     * Byte 2-47   = telemetry data
     * Byte 48     = 0D
     * Byte 49     = 0A
     */

    packet[0] = UART_CMD_TELEMETRY;
    packet[1] = TELEMETRY_DATA_SIZE;

    /*
     * UID - 12 bytes
     */
    packet[2]  = (uint8_t)(uid0 >> 24);
    packet[3]  = (uint8_t)(uid0 >> 16);
    packet[4]  = (uint8_t)(uid0 >> 8);
    packet[5]  = (uint8_t)uid0;

    packet[6]  = (uint8_t)(uid1 >> 24);
    packet[7]  = (uint8_t)(uid1 >> 16);
    packet[8]  = (uint8_t)(uid1 >> 8);
    packet[9]  = (uint8_t)uid1;

    packet[10] = (uint8_t)(uid2 >> 24);
    packet[11] = (uint8_t)(uid2 >> 16);
    packet[12] = (uint8_t)(uid2 >> 8);
    packet[13] = (uint8_t)uid2;
    /* 3-byte padding */
    packet[14] =  0x00;
    packet[15] =  0x00;
    packet[16] =  0x00;

    /*
     * RTC
    */

    packet[17] = (uint8_t)(date.Year >> 8);       // Year HIGH byte
    packet[18] = (uint8_t)(date.Year & 0xFF);
    packet[19] = date.Month;
    packet[20] = date.Date;
    packet[21] = time.Hours;
    packet[22] = time.Minutes;
    packet[23] = time.Seconds;
//    packet[23] = date.WeekDay;

    /* Distance */
    packet[24] = (uint8_t)(gSensorData.distance_mm >> 8);
    packet[25] = (uint8_t)gSensorData.distance_mm;

    /* Temperature */
  uint16_t temp = (uint16_t)gSensorData.temperature_centiC;

  packet[26] = (uint8_t)(temp >> 8);
  packet[27] = (uint8_t)temp;

    /*
     * Interval number: which feed interval has been passed now, 1-based
     * (first telemetry frame after boot = 1, 22nd = 22).
     * Sent big-endian. These two bytes previously carried the configured
     * ON and OFF times in seconds.
     */
    packet[28] = (uint8_t)(telemetry_interval_no >> 8);
    packet[29] = (uint8_t)telemetry_interval_no;
// LAST INTERVAL GRAMS
    /*
     * Last interval feed quantity, in grams. Fixed at 125 g for now; this will
     * be replaced by the measured value once the drum/load-cell feedback is
     * wired in. Sent big-endian in bytes 30-31.
     */
    packet[30] = (uint8_t)(125U >> 8);
    packet[31] = (uint8_t)(125U & 0xFF);

    /* Battery SOC */  /* Battery voltage */
    packet[32] = 0U;
    packet[33] = 0U;
    packet[34] = 0U;
    packet[35] = 0U;

    /* Battery charge/discharge current */
    packet[36] = 0U;
    packet[37] = 0U;
    packet[38] = 0U;
    packet[39] = 0U;

    uint16_t current_ma = gSensorData.current_mA;
    if ((g_feed_peak_valid != 0U) && (g_feed_cycle_active != 0U) &&
        (g_feed_phase_on == 0U))
    {
        current_ma = g_feed_peak_current_mA;
    }
    packet[40] = (uint8_t)(current_ma >> 8);
    packet[41] = (uint8_t)current_ma;
    /*
     * Firmware version: YYYYMM_major.minor (e.g. 202611_0.1)
     *   [42] year since 2000 (26)
     *   [43] month (11)
     *   [44] major << 4 | minor (0.1 -> 0x01)
     */
    packet[42] = (uint8_t)FW_VERSION_YEAR;
    packet[43] = (uint8_t)FW_VERSION_MONTH;
    packet[44] = (uint8_t)((FW_VERSION_MAJOR << 4) | FW_VERSION_MINOR);

    /* Reserved bytes: the frame no longer carries a sequence number. */
    packet[45] = 0x00U;
    packet[46] = 0x00U;
    packet[47] = 0x00U;

    packet[48] = '\r';
    packet[49] = '\n';
}
/* Config Packet - 38 bytes
 * Built after EEPROM config write + STM32 restart to notify cloud of new schedule.
 * Format (all values Big-Endian uint unless noted):
 *   Timestamp (7 bytes)              - year(2 bytes, high=0), month, date,
 *                                      hours, min, sec (no weekday byte)
 *   Byte  7- 8: Drum model            - 2 bytes (0x0000 "for now")
 *   Byte  9-10: Calibration values    - 2 bytes (0x0000 "for now")
 *   Byte 11-12: kg/hr                 - 2 bytes (food quantity)
 *   Byte 13-14: Distance sensor       - 2 bytes (mm)
 *   Byte 15-16: Type of pellet        - 2 bytes (pellet_index 0-79, 1..80 kg/hr)
 *   Byte 17:   Start hour             - 1 byte (0-23)
 *   Byte 18:   Start minute           - 1 byte (0-59)
 *   Byte 19:   Stop hour              - 1 byte (0-23)ss
 *   Byte 20:   Stop minute            - 1 byte (0-59)
 *   Byte 21-28: Alert                 - 8 bytes (all 0x00 "for now")
 *   Byte 29-30: Future                - 2 bytes (all 0x00 "for now")
 *   Total: 38 bytes
 *
 * Called from main.c after EEPROM_Write_Config() and system restart.
 */

uint8_t config_payload[CONFIG_PACKET_SIZE];

void Build_Config_Packet(void)
{
    RTC_TimeTypeDef time = {0};
    RTC_DateTypeDef date = {0};
    uint32_t uid0;
    uint32_t uid1;
    uint32_t uid2;

    memset(config_payload, 0, CONFIG_PACKET_SIZE);

    /* Read RTC */
    HAL_RTC_GetTime(&hrtc, &time, RTC_FORMAT_BIN);
    HAL_RTC_GetDate(&hrtc, &date, RTC_FORMAT_BIN);
    uid0 = HAL_GetUIDw0();
    uid1 = HAL_GetUIDw1();
    uid2 = HAL_GetUIDw2();

    /* 1. Timestamp (bytes 0-6) */
    config_payload[0] = UART_CMD_TELEMETRY;
    config_payload[1] = CONFIG_DATA_SIZE;

    /* Year: 2-digit (e.g., 24 = 2024) */
    config_payload[2]  = (uint8_t)(uid0 >> 24);
    config_payload[3]  = (uint8_t)(uid0 >> 16);
    config_payload[4]  = (uint8_t)(uid0 >> 8);
    config_payload[5]  = (uint8_t)uid0;

    config_payload[6]  = (uint8_t)(uid1 >> 24);
    config_payload[7]  = (uint8_t)(uid1 >> 16);
    config_payload[8]  = (uint8_t)(uid1 >> 8);
    config_payload[9]  = (uint8_t)uid1;

    config_payload[10] = (uint8_t)(uid2 >> 24);
    config_payload[11] = (uint8_t)(uid2 >> 16);
    config_payload[12] = (uint8_t)(uid2 >> 8);
    config_payload[13] = (uint8_t)uid2;
    /* 3-byte padding */
    config_payload[14] =  0x00;
    config_payload[15] =  0x00;
    config_payload[16] =  0x00;
    config_payload[17] = (uint8_t)(date.Year >> 8);
    config_payload[18] = (uint8_t)(date.Year & 0xFF);
    config_payload[19] = date.Month;
    config_payload[20] = date.Date;
    config_payload[21] = time.Hours;
    config_payload[22] = time.Minutes;
    config_payload[23] = time.Seconds;
    config_payload[24] = 0x00;
    config_payload[25] = 0x00;
    config_payload[26] = 0x00;
    config_payload[27] = 0x00;
    config_payload[28] = 0x00;

    config_payload[29] = HARDWARE_VERSION;
    /*firmware version with years-2 and month-1*/
    config_payload[30] = (uint8_t)FW_VERSION_YEAR;
    config_payload[31] = (uint8_t)FW_VERSION_MONTH;
    config_payload[32] = (uint8_t)((FW_VERSION_MAJOR << 4) | FW_VERSION_MINOR);
/*feed start date*/
    config_payload[33] = g_eeprom_config.year;
    config_payload[34] = g_eeprom_config.month;
    config_payload[35] = g_eeprom_config.day;
/*drum model*/
    config_payload[36] = 0x00;
    config_payload[37] = 0x00;
    /*calibration values*/
    config_payload[38] = 0x00;
    config_payload[39] = 0x00;
    config_payload[40] = 0x00;
    config_payload[41] = 0x00;
    /* Pellet size selection, reported 1-based to match the panel:
     *   1 = 50 %, 2 = 75 %, 3 = 95 % motor duty. */
    config_payload[42] = (uint8_t)(g_eeprom_config.kg_index + 1U);
    /*distance sensor*/
    config_payload[43] = (uint8_t)(gSensorData.distance_mm >> 8);
    config_payload[44] = (uint8_t)gSensorData.distance_mm;
    /*daily feed in kg/food quantity*/
    config_payload[45] = 0x00;
    /*type of pellet/pellet size*/
    /* kg/hr feed-rate step, 0..79 = 1..80 kg/hr */
    config_payload[46] = g_eeprom_config.pellet_index;
    config_payload[47] = 0x00;
    /*start hour of the schedule*/
    config_payload[48] = g_eeprom_config.start_hour;
    /*start minute of the schedule*/
    config_payload[49] = g_eeprom_config.start_minute;
    /*end hour of the schedule*/
    config_payload[50] = g_eeprom_config.stop_hour;
    /*end minute of the schedule*/
    config_payload[51] = g_eeprom_config.stop_minute;
    /* Cloud-issued MQTT parameters (payload bytes 18-22): echoed back only
     * on a cloud-config packet (reason 01); local and restart packets carry
     * zeros here. */
    {
        uint8_t k;
        for (k = 0U; k < 5U; k++)
        {
            config_payload[24U + k] =
                ((g_restart_reason == 0U) && (g_config_source == 0U))
                ? g_eeprom_config.cloud_data[k] : 0x00U;
        }
    }
    /* Build restart reason byte using original encoding:
     *   0x01 = cloud configuration update (remote on-demand)
     *   0x02 = local configuration (display/keypad on-demand)
     *   0x04 = scheduled daily restart
     * Uses g_config_source for source and g_restart_reason for trigger */
    if (g_restart_reason != 0U)
      {
          config_payload[52] = 3U;   /* Scheduled daily restart */
      }
      else if (g_config_source != 0U)
      {
          config_payload[52] = 2U;   /* Local configuration */
      }
      else
      {
          config_payload[52] = 1U;   /* Cloud configuration */
      }


    /*alerts*/
    config_payload[53] = 0x00;
    config_payload[54] = 0x00;
    config_payload[55] = 0x00;
    config_payload[56] = 0x00;
    config_payload[57] = 0x00;
    config_payload[58] = 0x00;
    config_payload[59] = 0x00;
    config_payload[60] = 0x00;
    config_payload[61] = 0x00;
    config_payload[62] = 0x00;
    /* Future update bytes*/
    config_payload[63] = 0x00;
    config_payload[64] = 0x00;
    config_payload[65] = 0x00;

    config_payload[66] = '\r';
    config_payload[67] = '\n';

}

uint8_t cloud_response_payload[CLOUD_RESPONSE_PACKET_SIZE];

void cloud_response_Config_Packet(void)
 {
	RTC_TimeTypeDef time = {0};
	RTC_DateTypeDef date = {0};

	memset(cloud_response_payload, 0, CLOUD_RESPONSE_PACKET_SIZE);

	/* Read RTC */
	HAL_RTC_GetTime(&hrtc, &time, RTC_FORMAT_BIN);
	HAL_RTC_GetDate(&hrtc, &date, RTC_FORMAT_BIN);

	    cloud_response_payload[0] = UART_CMD_TELEMETRY;
	    cloud_response_payload[1] = CLOUD_RESPONSE_DATA_SIZE;
	    /* 1. Timestamp (bytes 2-8) */
	    cloud_response_payload[2]  = (uint8_t)(date.Year >> 8);
	    cloud_response_payload[3]  = (uint8_t)(date.Year & 0xFF);
	    cloud_response_payload[4]  = date.Month;
	    cloud_response_payload[5]  = date.Date;
	    cloud_response_payload[6]  = time.Hours;
	    cloud_response_payload[7]  = time.Minutes;
	    cloud_response_payload[8]  = time.Seconds;
	    /*command id 5 bytes*/
	    cloud_response_payload[9]  = 0x00;
		cloud_response_payload[10] = 0x00;
		cloud_response_payload[11] = 0x00;
		cloud_response_payload[12] = 0x00;
		cloud_response_payload[13] = 0x00;
	    /*drum model*/
	    cloud_response_payload[14]  = 0x00;
	    cloud_response_payload[15] = 0x00;
	    /*Calibarations values*/
	    cloud_response_payload[16] = 0x00;
	    cloud_response_payload[17] = 0x00;
	    cloud_response_payload[18] = 0x00;
	    cloud_response_payload[19] = 0x00;
	    /*feed kg/hr*/
	    cloud_response_payload[20] =  g_eeprom_config.kg_index;
	    cloud_response_payload[21] =  g_eeprom_config.kg_index;
	    /*distance sensor*/
	    cloud_response_payload[22] = (uint8_t)(gSensorData.distance_mm >> 8);
	    cloud_response_payload[23] = (uint8_t)gSensorData.distance_mm;
	    /*dialy feed for kg/food quantity*/
	    cloud_response_payload[24] = DAILY_FEED;
	    cloud_response_payload[25] = 0x00;
	    /*type of pellet_index*/
	    cloud_response_payload[26] = g_eeprom_config.pellet_index;
	    cloud_response_payload[27] = g_eeprom_config.pellet_index;
	    /*start hour of the feed*/
	    cloud_response_payload[28] = g_eeprom_config.start_hour;
	    /*start minute of the feed*/
		cloud_response_payload[29] = g_eeprom_config.start_minute;
	    /*end hour of the feed interval*/
		cloud_response_payload[30] = g_eeprom_config.stop_hour;
	    /*end minute of the feed interval*/
		cloud_response_payload[31] = g_eeprom_config.stop_minute;
	    /*alerts*/
		cloud_response_payload[32] = 0x00;
		cloud_response_payload[33] = 0x00;
		cloud_response_payload[34] = 0x00;
		cloud_response_payload[35] = 0x00;
		cloud_response_payload[36] = 0x00;
		cloud_response_payload[37] = 0x00;
		cloud_response_payload[38] = 0x00;
		cloud_response_payload[39] = 0x00;
		cloud_response_payload[40] = 0x00;
		cloud_response_payload[41] = 0x00;
	    /*Future use bytes*/
		cloud_response_payload[42] = 0x00;
		cloud_response_payload[43] = 0x00;
		cloud_response_payload[44] = 0x00;
		cloud_response_payload[45] = '\r';
		cloud_response_payload[46] = '\n';
 }

uint8_t heartbeat_packet[HEARTBEAT_PACKET_SIZE];
void HEARTBEAT_Packet(void)
{
	 RTC_TimeTypeDef time = {0};
	 RTC_DateTypeDef date = {0};
	 uint32_t uid0;
	 uint32_t uid1;
	 uint32_t uid2;

	    memset(heartbeat_packet, 0, HEARTBEAT_PACKET_SIZE);

	    /* Read RTC */
	    HAL_RTC_GetTime(&hrtc, &time, RTC_FORMAT_BIN);
	    HAL_RTC_GetDate(&hrtc, &date, RTC_FORMAT_BIN);
	    uid0 = HAL_GetUIDw0();
	    uid1 = HAL_GetUIDw1();
	    uid2 = HAL_GetUIDw2();

	    /* 1. Timestamp (bytes 0-6) */
	heartbeat_packet[0] = UART_CMD_TELEMETRY;
	heartbeat_packet[1] = HEARTBEAT_DATA_SIZE;
	/* Unique id packet 15 bytes with 3 zero padding*/
	heartbeat_packet[2]  = (uint8_t)(uid0 >> 24);
	heartbeat_packet[3]  = (uint8_t)(uid0 >> 16);
	heartbeat_packet[4]  = (uint8_t)(uid0 >> 8);
	heartbeat_packet[5]  = (uint8_t)uid0;
	heartbeat_packet[6]  = (uint8_t)(uid1 >> 24);
	heartbeat_packet[7]  = (uint8_t)(uid1 >> 16);
	heartbeat_packet[8]  = (uint8_t)(uid1 >> 8);
	heartbeat_packet[9]  = (uint8_t)uid1;
	heartbeat_packet[10] = (uint8_t)(uid2 >> 24);
	heartbeat_packet[11] = (uint8_t)(uid2 >> 16);
	heartbeat_packet[12] = (uint8_t)(uid2 >> 8);
	heartbeat_packet[13] = (uint8_t)uid2;
	heartbeat_packet[14] = 0x00;
	heartbeat_packet[15] = 0x00;
	heartbeat_packet[16] = 0x00;
	/* uniuq id 15 bytes with 3 zero padding*/
	heartbeat_packet[17] = (uint8_t)(date.Year >> 8);
	heartbeat_packet[18] = (uint8_t)(date.Year & 0xFF);
	heartbeat_packet[19] = date.Month;
	heartbeat_packet[20] = date.Date;
	heartbeat_packet[21] = time.Hours;
	heartbeat_packet[22] = time.Minutes;
	heartbeat_packet[23] = time.Seconds;
	/*Battery voltage/SOC*/
	/* 1-voltage before decimal
	 * 2-Voltage after decimal
	 * 3-SOC
	 */
	heartbeat_packet[24] = 0x00;
	heartbeat_packet[25] = 0x00;
	heartbeat_packet[26] = 0x00;
	/*Discharge current
	 * 1-Current before decimal
	 * 2-Current after decimal
	 */
	heartbeat_packet[27] = 0x00;
	heartbeat_packet[28] = 0x00;
	/*Temperature*/
	uint16_t temp = (uint16_t)gSensorData.temperature_centiC;
	heartbeat_packet[29] = (uint8_t)(temp >> 8);
	heartbeat_packet[30] = (uint8_t)temp;
	/*BMS board temperature sensor readings*/
	heartbeat_packet[31] = 0x00;
	heartbeat_packet[32] = 0x00;
	/*Future purpose*/
	heartbeat_packet[33] = 0x00;
	heartbeat_packet[34] = 0x00;
	/* Reserved: the heartbeat no longer carries a sequence number. */
	heartbeat_packet[35] = 0x00;

	heartbeat_packet[36] = 0x0D;
	heartbeat_packet[37] = 0x0A;
}

/*
 * Format bytes as "AA BB CC" into out. out must hold (len * 3) + 1 chars.
 */
static void Telemetry_FormatHex(char *out, const uint8_t *data, uint8_t len)
{
    uint8_t i;

    if (len == 0U)
    {
        out[0] = '\0';
        return;
    }

    for (i = 0U; i < len; i++)
    {
        (void)snprintf(&out[i * 3U], 4U, "%02X ", data[i]);
    }

    out[(len * 3U) - 1U] = '\0';
}

/*
 * Print one outgoing UART6 frame as hex on the USB console.
 *
 * Called right before HAL_UART_Transmit() for every telemetry and heartbeat
 * attempt, so the terminal shows the exact bytes being pushed onto the wire:
 * command, length, payload and the trailing CR/LF. The frame is dumped in
 * 24-byte rows, the same shape Telemetry_LogConfigPayload() uses, because a
 * ULOG message is capped at ULOG_MAX_MESSAGE_LENGTH (120).
 */
static void Telemetry_LogTxFrame(const char *tag, const uint8_t *data,
                                 uint16_t len)
{
    char line[3U * 24U + 1U];
    uint16_t offset = 0U;

    if ((data == NULL) || (len == 0U))
    {
        return;
    }

    ULOG_INFO("%s (%u bytes)", tag, (unsigned)len);

    while (offset < len)
    {
        uint16_t chunk = (uint16_t)(len - offset);

        if (chunk > 24U)
        {
            chunk = 24U;
        }

        Telemetry_FormatHex(line, &data[offset], (uint8_t)chunk);
        ULOG_INFO("  %02u-%02u: %s", (unsigned)offset,
                  (unsigned)(offset + chunk - 1U), line);

        offset = (uint16_t)(offset + chunk);
    }
}

/*
 * Print a config/config-notification frame as hex on the USB console.
 *
 * All log lines go through ULOG, whose subscriber is the USB CDC console, so
 * this is the same path as the rest of the console output. The frame is split
 * into 24-byte rows: a ULOG message is capped at ULOG_MAX_MESSAGE_LENGTH (120),
 * and 24 bytes plus the label fits with room to spare.
 *
 * Used by the boot packet (main.c), SendConfigToEsp32() and the config-save
 * report so all three show the exact bytes on the wire.
*/
void Telemetry_LogConfigPayload(const uint8_t *data, uint16_t len)
{
    char line[3U * 24U + 1U];
    uint16_t offset = 0U;

    if ((data == NULL) || (len == 0U))
    {
        return;
    }

    ULOG_INFO("CONFIG PAYLOAD HEX (%u bytes)", (unsigned)len);

    while (offset < len)
    {
        uint16_t chunk = (uint16_t)(len - offset);

        if (chunk > 24U)
        {
            chunk = 24U;
        }

        Telemetry_FormatHex(line, &data[offset], (uint8_t)chunk);
        ULOG_INFO("CFG %02u-%02u: %s", (unsigned)offset,
                  (unsigned)(offset + chunk - 1U), line);

        offset = (uint16_t)(offset + chunk);
    }
}

/*
 * One aligned report describing the unit at the moment a config save has been
 * verified, printed by EEPROM_Write_Config() just before the restart that
 * applies it.
 *
 * Everything here is already available somewhere else on the console - the UID
 * at boot, the RTC line every second, the config from EEPROM_Read_Config(),
 * the sensor readings from SensorTask and the telemetry packet only on the
 * ESP32 link. Gathering them into one block makes a save readable as a single
 * event instead of a handful of unrelated lines on either side of a reboot,
 * and the telemetry section shows exactly what will be sent over UART6.
 */

void Telemetry_PrintConfigReport(void)
{
    uint8_t packet[TELEMETRY_PACKET_SIZE];
    uint16_t distance_mm;
    int16_t  temp_raw;
    int16_t  temp_whole;
    int16_t  temp_frac;
    uint16_t current_ma;
    uint8_t  status;
    int32_t  battery_ma;
    char uid[3U * 12U + 1U];
    char raw_lo[3U * 24U + 1U];
    char raw_hi[3U * 26U + 1U];
    Telemetry_BuildPacket(packet);
    /*
     * Refresh the config frame before printing it. This report runs from
     * EEPROM_Write_Config() after the new settings were written, and the
     * previous code printed whatever config_payload held from boot - which is
     * exactly how a stale/zero "reft reason" was being shown.
     */
    Build_Config_Packet();

    /* Decode the frame once, so the report shows what is actually sent. */
    distance_mm = ((uint16_t)packet[24] << 8) | (uint16_t)packet[25];

    temp_raw   = (int16_t)(((uint16_t)packet[26] << 8) | (uint16_t)packet[27]);
    temp_whole = (int16_t)(temp_raw / 100);
    temp_frac  = (int16_t)(temp_raw % 100);
    if (temp_frac < 0)
    {
        temp_frac = (int16_t)(-temp_frac);
    }

    current_ma = ((uint16_t)packet[40] << 8) | (uint16_t)packet[41];
    /* The telemetry frame has no motor status byte; the report prints 0. */
    status     = 0U;

    battery_ma = (int32_t)(((uint32_t)packet[36] << 24) |
                           ((uint32_t)packet[37] << 16) |
                           ((uint32_t)packet[38] << 8) |
                           (uint32_t)packet[39]);

    Telemetry_FormatHex(uid, &packet[2], 12U);
    Telemetry_FormatHex(raw_lo, &packet[0], 24U);
    Telemetry_FormatHex(raw_hi, &packet[24], 26U);

    ULOG_INFO("==================================================");
    ULOG_INFO("CONFIG SAVED - SYSTEM REPORT");
    ULOG_INFO("==================================================");
    ULOG_INFO("%-18s: %08lX %08lX %08lX", "DEVICE SERIAL",
              (unsigned long)HAL_GetUIDw0(),
              (unsigned long)HAL_GetUIDw1(),
              (unsigned long)HAL_GetUIDw2());
    ULOG_INFO("%-18s: 20%02u%02u_%u.%u", "SW VERSION",
              (unsigned)FW_VERSION_YEAR,
              (unsigned)FW_VERSION_MONTH,
              (unsigned)FW_VERSION_MAJOR,
              (unsigned)FW_VERSION_MINOR);
    ULOG_INFO("%-18s: 20%02u-%02u-%02u %02u:%02u:%02u (wd %u)", "RTC DATE/TIME",
              packet[17], packet[18], packet[19],
              packet[20], packet[21], packet[22], packet[23]);
    ULOG_INFO("----------------- EEPROM CONFIG ------------------");
    ULOG_INFO("%-18s: %u/%u", "KG INDEX",
              g_eeprom_config.kg_index, CONFIG_KG_COUNT);
    ULOG_INFO("%-18s: %u/%u", "PELLET INDEX",
              g_eeprom_config.pellet_index, CONFIG_PELLET_COUNT);
    ULOG_INFO("%-18s: %lu s", "ON TIME", (unsigned long)g_eeprom_config.on_time_sec);
    ULOG_INFO("%-18s: %lu s", "OFF TIME", (unsigned long)g_eeprom_config.off_time_sec);
    ULOG_INFO("%-18s: %02u:%02u -> %02u:%02u", "FEED WINDOW",
              g_eeprom_config.start_hour, g_eeprom_config.start_minute,
              g_eeprom_config.stop_hour, g_eeprom_config.stop_minute);
    ULOG_INFO("%-18s: 20%02u-%02u-%02u %02u:%02u:%02u", "SAVED AT",
              g_eeprom_config.year, g_eeprom_config.month, g_eeprom_config.day,
              g_eeprom_config.hour, g_eeprom_config.minute, g_eeprom_config.second);
    ULOG_INFO("----------------- CONFIG PAYLOAD -----------------");
    ULOG_INFO("%-18s: %u", "PELLET SIZE", config_payload[42]);
    ULOG_INFO("%-18s: %u", "PELLET IDX", config_payload[46]);
    ULOG_INFO("%-18s: %02u:%02u", "START WINDOW",
              config_payload[48], config_payload[49]);
    ULOG_INFO("%-18s: %02u:%02u", "STOP WINDOW",
              config_payload[50], config_payload[51]);
    ULOG_INFO("%-18s: %u", "CONFIG SOURCE", g_config_source);
    ULOG_INFO("%-18s: %u", "RESTART FLAG", g_restart_reason);
    ULOG_INFO("%-18s: %02X", "RESTART REASON", config_payload[52]);
    Telemetry_LogConfigPayload(config_payload, CONFIG_PACKET_SIZE);
    ULOG_INFO("----------------- LIVE READINGS -----------------");
    ULOG_INFO("%-18s: %u mm", "DISTANCE", distance_mm);
    ULOG_INFO("%-18s: %d.%02d C", "TEMPERATURE", temp_whole, temp_frac);
    ULOG_INFO("%-18s: %u mA", "CURRENT", current_ma);
    ULOG_INFO("--------------- TELEMETRY FRAME ----------------");
    ULOG_INFO("%-18s: %s", "UID (12 BYTES)", uid);
    ULOG_INFO("%-18s: 20%02u-%02u-%02u %02u:%02u:%02u (wd %u)", "RTC",
              packet[17], packet[18], packet[19],
              packet[20], packet[21], packet[22], packet[23]);
    ULOG_INFO("%-18s: %u mm", "DISTANCE", distance_mm);
    ULOG_INFO("%-18s: %d.%02d C", "TEMPERATURE", temp_whole, temp_frac);
    ULOG_INFO("%-18s: %u", "INTERVAL NO",
              (unsigned)(((uint16_t)packet[28] << 8) | (uint16_t)packet[29]));
    ULOG_INFO("%-18s: %u g", "LAST FEED", (unsigned)(((uint16_t)packet[30] << 8) | (uint16_t)packet[31]));
    ULOG_INFO("%-18s: 0x%02X M1=%s M2=%s PAUSE=%s ESTOP=%s", "STATUS",
              status,
              ((status & 0x01U) != 0U) ? "on" : "off",
              ((status & 0x02U) != 0U) ? "on" : "off",
              ((status & 0x04U) != 0U) ? "yes" : "no",
              ((status & 0x08U) != 0U) ? "yes" : "no");
    ULOG_INFO("%-18s: %u mA", "CURRENT", current_ma);
    ULOG_INFO("%-18s: 20%02u%02u_%u.%u", "SW VERSION",
              (unsigned)packet[42],
              (unsigned)packet[43],
              (unsigned)((packet[44] >> 4) & 0x0FU),
              (unsigned)(packet[44] & 0x0FU));
    ULOG_INFO("%-18s: SOC %u %%, %u mV, %d mA", "BATTERY",
              (unsigned)packet[32],
              (unsigned)(((uint16_t)packet[34] << 8) | (uint16_t)packet[35]),
              (int)battery_ma);
    ULOG_INFO("%-18s: %02X %02X %02X", "RESERVED",
              packet[45], packet[46], packet[47]);
    ULOG_INFO("%-18s: %s", "RAW 00-23", raw_lo);
    ULOG_INFO("%-18s: %s", "RAW 24-49", raw_hi);
    ULOG_INFO("==================================================");
}

uint8_t Telemetry_GetConfigSource(void)
{
    return g_config_source;
}

/*
 * Release the queued boot config frame once the ESP32 has proved its UART is
 * alive.
 *
 * The ESP32 is reset together with the STM32 on every config save and daily
 * restart, so the frame cannot go out while the STM32 is still booting - the
 * ESP32 is in WiFi/NTP/AWS bring-up and its UART is not listening yet. Waiting
 * for its first valid frame (the 0x07 handshake, sent on the first loop after
 * boot) is the same "link is up" rule telemetry and heartbeat already use, and
 * needs no guessed delay. The ESP32 keeps the frame and publishes it as soon
 * as MQTT is connected, so this does not have to wait for the cloud itself.
 *
 * Runs in TelemetryTask, which is the only task that transmits on UART6.
 */
static void Telemetry_SendPendingConfig(void)
{
    if (g_esp_seen == 0U)
    {
        return;
    }

    /*
     * The descriptor goes first: the ESP32 cannot parse telemetry, heartbeat or
     * the config frame until it knows their sizes and topics.
     */
    if (g_protocol_tx_pending != 0U)
    {
        ULOG_INFO("Sending protocol descriptor to ESP32");
        ProtocolConfig_Send();
        g_protocol_tx_pending = 0U;
    }

    if (g_config_tx_pending == 0U)
    {
        osEventFlagsClear(TelemetryPhaseEventHandle, TELEMETRY_CONFIG_SEND);
        return;
    }

    SendConfigToEsp32();

    g_config_tx_pending = 0U;
    osEventFlagsClear(TelemetryPhaseEventHandle, TELEMETRY_CONFIG_SEND);

    /* The boot packet is the one-shot consumer of the saved cause. */
    EEPROM_ConfigCause_Clear();
    EEPROM_ConfigSent_Clear();
    g_config_source = 0U;
    g_restart_reason = 0U;
}

void TelemetryTask(void *argument)
{
    uint8_t packet[TELEMETRY_PACKET_SIZE];
    uint32_t flags;
    uint8_t retry;
    (void)argument;

	ULOG_INFO("Telemetrytask Init");

    while (1)
    {
        /* Release the boot config frame as soon as the ESP32 link is up. */
        Telemetry_SendPendingConfig();

        flags = osEventFlagsWait(TelemetryPhaseEventHandle,
                                 TELEMETRY_PHASE_OFF | TELEMETRY_CONFIG_SEND,
                                 osFlagsWaitAny, TELEMETRY_OFF_WAIT_MS);

        if ((flags & TELEMETRY_CONFIG_SEND) != 0U)
        {
            osEventFlagsClear(TelemetryPhaseEventHandle, TELEMETRY_CONFIG_SEND);
            Telemetry_SendPendingConfig();
        }

        if ((flags & TELEMETRY_PHASE_OFF) != 0U)
        {
            osEventFlagsClear(TelemetryPhaseEventHandle, TELEMETRY_PHASE_OFF);

            if (g_telemetry_post_restart_suppress != 0U && g_esp_seen == 0U)
            {
                g_telemetry_post_restart_suppress = 0U;
                continue;
            }
        }
        else if (g_feed_cycle_active != 0U)
        {
            continue;
        }
        else
        {
            const uint32_t heartbeat_period_ms = (30U* 60U * 1000U);
            uint32_t now = osKernelGetTickCount();
            uint32_t elapsed;
            uint8_t hb_retry;
            uint8_t heartbeat_due;

            elapsed = now - last_heartbeat_send_tick;
            heartbeat_due = (elapsed >= heartbeat_period_ms) ? 1U : 0U;

            if (heartbeat_due == 0U)
            {
                flags = osEventFlagsWait(TelemetryPhaseEventHandle,
                                         TELEMETRY_PHASE_OFF | TELEMETRY_CONFIG_SEND,
                                         osFlagsWaitAny,
                                         heartbeat_period_ms - elapsed);

                if ((flags & TELEMETRY_CONFIG_SEND) != 0U)
                {
                    osEventFlagsClear(TelemetryPhaseEventHandle, TELEMETRY_CONFIG_SEND);
                    Telemetry_SendPendingConfig();
                    continue;
                }

                if ((flags & TELEMETRY_PHASE_OFF) != 0U)
                {
                    osEventFlagsClear(TelemetryPhaseEventHandle, TELEMETRY_PHASE_OFF);
                }
                else
                {
                    heartbeat_due = 1U;
                }
            }

            if (heartbeat_due != 0U)
            {
                osEventFlagsClear(TelemetryAckEventHandle, TELEMETRY_ACK_RECEIVED);

                for (hb_retry = 0U; hb_retry < TELEMETRY_MAX_RETRIES; hb_retry++) {
                    char heartbeat_tag[40];

                    HEARTBEAT_Packet();

                    (void)snprintf(heartbeat_tag, sizeof(heartbeat_tag),
                                   "HEARTBEAT TX %u/%u", hb_retry + 1U,
                                   TELEMETRY_MAX_RETRIES);
                    Telemetry_LogTxFrame(heartbeat_tag, heartbeat_packet,
                                         HEARTBEAT_PACKET_SIZE);

                    if (HAL_UART_Transmit(&huart6, heartbeat_packet, HEARTBEAT_PACKET_SIZE, 100U) != HAL_OK) {
                        ULOG_ERROR("Heartbeat TX failed");
                        continue;
                    }

                    flags = osEventFlagsWait(TelemetryAckEventHandle, TELEMETRY_ACK_RECEIVED, osFlagsWaitAny, TELEMETRY_ACK_TIMEOUT_MS);
                    if ((flags & TELEMETRY_ACK_RECEIVED) != 0U) {
                        break;
                    }
                    ULOG_WARNING("Heartbeat ACK timeout");
                }

                if (hb_retry >= TELEMETRY_MAX_RETRIES) {
                    ULOG_ERROR("Heartbeat failed after %u attempts", TELEMETRY_MAX_RETRIES);
                    g_cloud_connected = 0U;
                }
                else
                {
                    ULOG_INFO("Heartbeat ACK received (attempt %u/%u)",
                              (unsigned)(hb_retry + 1U),
                              (unsigned)TELEMETRY_MAX_RETRIES);
                }
                last_heartbeat_send_tick = osKernelGetTickCount();
                continue;
            }
        }

        if (g_esp_seen == 0U)
        {
            continue;
        }

        /*
         * A telemetry frame is about to go out: this is the next interval.
         * Done before the retry loop so all retries of this frame carry the
         * same number, and only when a frame will actually be attempted.
         * The critical section keeps a reset from another task (config save
         * or end of day) from landing between this read and write.
         */
        taskENTER_CRITICAL();
        if (telemetry_interval_no < 0xFFFFU)
        {
            telemetry_interval_no++;
        }
        taskEXIT_CRITICAL();
        osEventFlagsClear(TelemetryAckEventHandle, TELEMETRY_ACK_RECEIVED);

        for (retry = 0U; retry < TELEMETRY_MAX_RETRIES; retry++) {
            char telemetry_tag[40];

            Telemetry_BuildPacket(packet);

            (void)snprintf(telemetry_tag, sizeof(telemetry_tag),
                           "TELEMETRY TX %u/%u", retry + 1U,
                           TELEMETRY_MAX_RETRIES);
            Telemetry_LogTxFrame(telemetry_tag, packet, TELEMETRY_PACKET_SIZE);

            if (HAL_UART_Transmit(&huart6, packet, TELEMETRY_PACKET_SIZE, 100U) != HAL_OK) {
                ULOG_ERROR("Telemetry TX failed");
                continue;
            }
			flags = osEventFlagsWait(TelemetryAckEventHandle, TELEMETRY_ACK_RECEIVED, osFlagsWaitAny, TELEMETRY_ACK_TIMEOUT_MS);
			if ((flags & TELEMETRY_ACK_RECEIVED) != 0U)
			{
				break;
			}
			ULOG_WARNING("Telemetry ACK timeout");
		}
		if (retry >= TELEMETRY_MAX_RETRIES) {
			ULOG_ERROR("Telemetry failed after %u attempts", TELEMETRY_MAX_RETRIES);

			g_cloud_connected = 0U;
		}
	}
}

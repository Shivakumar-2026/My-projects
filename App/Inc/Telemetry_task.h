/*
 * Telemetry_task.h
 *
 *  Created on: 07-Sept-2026
 *      Author: Shivakumar
 */

#ifndef INC_TELEMETRY_TASK_H_
#define INC_TELEMETRY_TASK_H_

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ----------------------------------------------------------*/
#include "main.h"
#include "cmsis_os.h"
#include "string.h"
#include "stdio.h"
#include "Sensor_task.h"
#include "UartCom_task.h"

/* Define ------------------------------------------------------------*/
#define TELEMETRY_DATA_SIZE                  46U
#define TELEMETRY_PACKET_SIZE     	         50U
#define CONFIG_DATA_SIZE    		         64U
#define CONFIG_PACKET_SIZE                   68U
#define CLOUD_RESPONSE_DATA_SIZE			 43U
#define CLOUD_RESPONSE_PACKET_SIZE           47U
#define HEARTBEAT_PACKET_SIZE                38U
#define HEARTBEAT_DATA_SIZE                  34U
#define DAILY_FEED 							 40U

/*
 * Telemetry frame, bytes 28-29: feed interval number, big-endian and 1-based
 * since the counter was last reset (first frame = 1, 22nd = 22). These two
 * bytes used to carry the configured ON and OFF times. The counter advances
 * once per telemetry send, so a skipped/gapped number means a frame did not
 * reach the ESP32.
 *
 * It restarts at zero for every new configuration and when the daily feed
 * window completes (see Telemetry_ResetInterval()), so bytes 28-29 describe
 * how far into the current day/config the feeder is, not how long the unit
 * has been powered.
 */

/* Macro -------------------------------------------------------------*/
#define TELEMETRY_ACK_RECEIVED     	1U

/*
 * ACK window. A publish on the ESP32 has to reach AWS first - the ESP32 only
 * sends the ACK after client.publish() succeeded - so this has to survive a
 * TLS round trip, not just a UART one. 500 ms used to be too short: the ACK
 * would arrive after the wait had already expired, and the next retry threw
 * it away, so the STM32 logged "ACK timeout" for frames the cloud had
 * received and resent the same frame five times.
 *
 * The ACK keeps the two-byte payload with a fixed 0x00 placeholder in the
 * sequence position (04 02 00 01 0D 0A), so a late ACK can still be accepted
 * for the frame in flight; it just cannot be tied to a specific attempt.
 */
#define TELEMETRY_ACK_TIMEOUT_MS  	5000U
#define TELEMETRY_MAX_RETRIES     	3U

/*
 * Firmware version: YYYYMM_major.minor, e.g. 202611_0.1
 *
 * The telemetry frame reserves three payload bytes for it:
 *   packet[42] = year since 2000  (26 -> 2026)
 *   packet[43] = month            (11 -> November)
 *   packet[44] = major:minor      ((major << 4) | minor, 0.1 -> 0x01)
 *
 * Frames that only have one byte for the version (config frame byte 25)
 * keep carrying the packed major:minor nibble, which is 0x01 for 0.1.
 */
#define FW_VERSION_YEAR             26U
#define FW_VERSION_MONTH            11U
#define FW_VERSION_MAJOR            1U
#define FW_VERSION_MINOR            0U

#define SOFTWARE_VERSION            ((uint8_t)((FW_VERSION_MAJOR << 4) | FW_VERSION_MINOR))

#define HARDWARE_VERSION            1U

/* Typedef -----------------------------------------------------------*/
extern osEventFlagsId_t TelemetryAckEventHandle;
extern osEventFlagsId_t TelemetryPhaseEventHandle;

/*
 * Feed-cycle state shared with the feed scheduler (StartDefaultTask).
 *
 * The scheduler owns the ON/OFF phase machine and raises TELEMETRY_PHASE_OFF
 * as the OFF gap begins, so TelemetryTask sends its frame while the motors are
 * stopped and carries the peak current measured over the ON interval that has
 * just finished. The scheduler updates these once per second; they are volatile
 * because TelemetryTask reads them from its own loop.
 */
#define TELEMETRY_PHASE_OFF       (1U << 0)

/*
 * Raised by UartRxTask when the first valid ESP32 frame arrives while the
 * boot config frame is still queued. TelemetryTask wakes from its (possibly
 * very long) OFF-gap/heartbeat wait and sends the config frame then, instead
 * of guessing how long the ESP32 needs to boot after a reset.
 */
#define TELEMETRY_CONFIG_SEND     (1U << 1)

/* 1 = the boot config frame is waiting for the ESP32 link to come up. */
extern volatile uint8_t g_config_tx_pending;

/*
 * Re-arm the protocol descriptor. The ESP32 sends its 0x07 handshake until it
 * has a valid descriptor, so the STM32 answers each handshake with a fresh
 * copy. Called from UART_ProcessStatusCommand().
 */
void Telemetry_RequestDescriptor(void);

/* True after STM32 restart: suppress telemetry until ESP32 proves its UART is alive. */
extern volatile uint8_t g_telemetry_post_restart_suppress;

/* How long TelemetryTask waits for the OFF gap before falling back to the live
 * reading. Only ever used when the feed cycle is not running at all (outside
 * the daily window, paused, or emergency-stopped). */
#define TELEMETRY_OFF_WAIT_MS     5000U

extern volatile uint8_t  g_feed_cycle_active;    /* feed scheduler running */
extern volatile uint8_t  g_feed_phase_on;        /* 1 = ON interval, 0 = OFF gap */
extern volatile uint16_t g_feed_peak_current_mA; /* peak over last ON interval */
extern volatile uint8_t  g_feed_peak_valid;      /* a peak has been captured */

/* Variables ---------------------------------------------------------*/
extern uint8_t config_payload[CONFIG_PACKET_SIZE];

/* Function prototypes for config packet */
extern void Build_Config_Packet(void);
extern void cloud_response_Config_Packet(void);
extern uint8_t cloud_response_payload[CLOUD_RESPONSE_PACKET_SIZE];

/*
 * Print a config frame as hex on the USB console (through ULOG), splitting it
 * into rows that fit ULOG_MAX_MESSAGE_LENGTH. Call after the frame is built.
 */
void Telemetry_LogConfigPayload(const uint8_t *data, uint16_t len);

/*
 * Reset the feed interval number carried in telemetry bytes 28-29.
 *
 * Called when a new configuration is applied and when the daily feed window
 * completes, so the count is per configuration/day and the next telemetry
 * frame reports interval 1 again. Safe to call from any task.
 */
void Telemetry_ResetInterval(void);

/*
 * Cloud link state. No longer drawn on the panel - the ESP badge and the
 * keypad STATUS LED report the connection state (Telemetry_EspConnected)
 * instead - but still maintained because it is the only thing that says data
 * reached AWS.
 *
 * This is NOT "the ESP32 UART is open". It is set only when the ESP32 actually
 * acknowledges a telemetry frame, which is the difference between a socket
 * that exists and data that is genuinely leaving for the cloud.
 *
 * Set by Telemetry_NoteAck() (called from UartRxTask when the ACK lands) and
 * cleared when the retries are exhausted, so the flag can only be high while
 * frames are really getting through. The panel uses Telemetry_EspConnected()
 * instead - the ESP32's connection handshake is a more direct answer - but
 * this flag is still the fallback for ESP32 firmware that predates it.
 */
extern volatile uint8_t g_cloud_connected;

/*
 * ESP32 link liveness, derived from any valid frame the ESP32 sends.
 *
 * The ESP32 no longer sends a heartbeat every second. What keeps the wire
 * busy during the day is the NTP time push (UART command 0x03) it sends
 * every 5 s between 06:00 and 18:00; the connection handshake (0x07), an
 * ACK or an MQTT reply stamp it too, and UART_HandleEvent() stamps all of
 * them, so any valid frame proves the wire is alive.
 *
 * The timeout spans three time pushes: one missed frame does not turn the
 * panel red, while an unplugged or crashed ESP32 is visible within 15 s.
 *
 * Overnight no time push is expected, so silence is normal: liveness falls
 * back to "we have heard from this ESP32 at least once" and the badge lives
 * off the last handshake until the pushes resume - which is also when a
 * dead ESP32 is finally caught. The expect window is padded by five minutes
 * at each end so clock drift between the two MCUs cannot open a gap where
 * pushes are expected but not yet arriving (a false red at dawn or dusk).
 *
 * This is deliberately separate from g_cloud_connected: frames keep arriving
 * even when Wi-Fi or AWS is down, so the two answer different questions -
 * "is the ESP32 there" versus "is data reaching the cloud".
 */
#define ESP_LINK_TIMEOUT_MS  15000U

/* The ESP32 pushes time from 06:00 to 18:00; the STM32 starts expecting it
 * five minutes late and stops five minutes early (see above). */
#define ESP_PUSH_EXPECT_START_MIN  ((6U * 60U) + 5U)    /* 06:05 */
#define ESP_PUSH_EXPECT_STOP_MIN   ((18U * 60U) - 5U)   /* 17:55 */

extern volatile uint32_t g_esp_last_seen_tick;
extern volatile uint8_t  g_esp_seen;

void Telemetry_NoteEspFrame(void);
uint8_t Telemetry_EspLinkUp(void);

/*
 * ESP32 connection handshake (UART command 0x07), sent once per state
 * change instead of every second:
 *
 *   07 03 <wifi> <cloud> <rssi> 0D 0A
 *
 *   wifi : 0 = down, 2 = connected
 *   cloud: 0 = AWS/MQTT down, 1 = connected
 *   rssi : signed dBm
 *
 * The ESP32 sends it when Wi-Fi comes up or goes down (and once on its
 * first loop after boot), so the panel follows the radio with no
 * per-second traffic at all. UART_ProcessStatusCommand() hands the payload
 * here; Telemetry_EspConnected() combines it with the link timeout, which
 * is what the green/red ESP badge and the STATUS LED follow.
 *
 * g_esp_status_seen is 0 until the first 0x07 arrives. While it is 0 the
 * firmware falls back to the ACK flag, so an ESP32 still running firmware
 * that predates the handshake keeps working - just with the old, slower
 * indication.
 */
extern volatile uint8_t g_esp_status_seen;
extern volatile uint8_t g_esp_wifi_state;
extern volatile uint8_t g_esp_cloud_state;
extern volatile int8_t  g_esp_rssi;

void Telemetry_NoteEspStatus(uint8_t wifi, uint8_t cloud, int8_t rssi);

/* ESP32 says (its own) cloud link is up, and the link itself is alive. */
uint8_t Telemetry_CloudUp(void);

/*
 * Wi-Fi-only connection state, for the panel: green ESP badge and solid
 * STATUS LED when the last handshake reports Wi-Fi up and the link is
 * alive; red badge and blinking LED otherwise. This - not the cloud byte -
 * is the "connected" the front panel shows.
 */
uint8_t Telemetry_EspConnected(void);

/*
 * Telemetry ACK handling.
 *
 * The frame carries no sequence number any more, so an ACK is not tied to a
 * particular attempt: any valid ACK for the frame in flight means the ESP32
 * got it to AWS. UART_ProcessTelemetryAck() calls this from UartRxTask when
 * the ACK lands.
 */
void Telemetry_NoteAck(void);

/* Function prototypes -----------------------------------------------*/
void TelemetryTask(void *argument);

/*
 * Print one aligned report with the device UID, software version, RTC, saved
 * EEPROM config, live sensor readings and the telemetry frame that would go
 * out now. Called by EEPROM_Write_Config() after a verified save, before the
 * restart that applies it.
 */
void Telemetry_PrintConfigReport(void);

#ifdef __cplusplus
}
#endif



#endif /* INC_TELEMETRY_TASK_H_ */

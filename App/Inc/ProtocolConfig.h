/*
 * ProtocolConfig.h
 *
 * Single source of truth for everything the ESP32 needs to know about the
 * UART protocol and the AWS MQTT topic scheme.
 *
 * The ESP32 no longer carries topic strings or packet sizes. At boot it sends
 * the usual 0x07 handshake; the STM32 answers with a chunked 0x09 descriptor
 * built from the definitions below. The ESP32 assembles the chunks, checks the
 * CRC and uses the values from then on.
 *
 * 0x09 is used here (not 0x08) because this firmware build still uses 0x08
 * for the command-result frame sent to the ESP32.
 */

#ifndef INC_PROTOCOL_CONFIG_H_
#define INC_PROTOCOL_CONFIG_H_

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

/* New UART command: STM32 -> ESP32 protocol descriptor (chunked). */
#define PROTOCOL_DESCRIPTOR_CMD     0x09U

/* Version of the descriptor schema itself (not the product firmware version). */
#define PROTOCOL_SCHEMA_VERSION     1U

/* Largest descriptor blob we will ever build. */
#define PROTOCOL_DESCRIPTOR_MAX     512U

/* Payload bytes per 0x09 chunk (excluding total/index/CR/LF). */
#define PROTOCOL_CHUNK_SIZE         60U

/* Device UID size (three 32-bit HAL words). */
#define PROTOCOL_UID_SIZE           12U

/* MQTT cloud-command payload size (UART 0x06 data length). */
#define PROTOCOL_CLOUD_CMD_DATA_SIZE 34U

/* Frames the ESP32 sends to the STM32 (sizes are STM32-owned). */
#define PROTOCOL_RTC_DATA_SIZE      6U   /* HH MM SS DD MM YY */
#define PROTOCOL_STATUS_DATA_SIZE   3U   /* wifi, cloud, rssi */
#define PROTOCOL_ACK_DATA_SIZE      2U

/*
 * Extension records (TLV 0x60 frame / 0x61 topic).
 *
 * Anything declared here is handled by the ESP32 generically: a received frame
 * is published to the topic referenced by its topic id. Adding a new topic or
 * packet only requires adding records in ProtocolConfig.c - the ESP32 does not
 * need a code change.
 */
#define PROTOCOL_EXTRA_FRAME_TLV        0x60U
#define PROTOCOL_EXTRA_TOPIC_TLV        0x61U
#define PROTOCOL_EXTRA_FRAME_FLAG_PUBLISH 0x01U

/*
 * Wi-Fi credentials (TLV 0x70 SSID / 0x71 password).
 *
 * The STM32 pushes these to the ESP32 inside the protocol descriptor, so the
 * network/password is changed here only - rebuild and flash the STM32, and the
 * ESP32 reconnects on its own. No ESP32 code change or reflash is needed.
 *
 * Limits: SSID 1..32 bytes, password 0..63 bytes (0 = open network).
 * The password travels in clear text on the internal UART; it is not a secret
 * from the ESP32, which has to use it to join the network.
 */
#define PROTOCOL_WIFI_SSID_TLV      0x70U
#define PROTOCOL_WIFI_PASSWORD_TLV  0x71U
#define PROTOCOL_WIFI_SSID_MAX      32U
#define PROTOCOL_WIFI_PASSWORD_MAX  63U

#define PROTOCOL_WIFI_SSID          "GUEST_VEIP20011"
#define PROTOCOL_WIFI_PASSWORD      "42196631"

/*
 * Load stored Wi-Fi credentials (or the compile-time defaults) from EEPROM.
 * Called once from main() before the scheduler starts; ProtocolConfig also
 * lazily calls the same loader so the builder is safe if that is ever skipped.
 */
void ProtocolConfig_InitWifiCredentials(void);

/*
 * Runtime Wi-Fi provisioning over the STM32 USB CDC port.
 *
 * The command handler validates the SSID/password, stores them in the STM32
 * EEPROM and calls Telemetry_RequestDescriptor(). The descriptor builder then
 * emits the stored values (falling back to the compile-time defaults above
 * when no valid SSID has been provisioned), so no STM32 reflash or ESP32
 * change is needed.
 *
 * Returns 1 on success (stored and read-back verified), 0 on invalid input or
 * an EEPROM write/verify failure.
 */
uint8_t ProtocolConfig_SetWifiCredentials(const uint8_t *ssid, uint16_t ssidLen,
                                          const uint8_t *password,
                                          uint16_t passLen);

/*
 * Topic templates. The ESP32 replaces "{id}" with the UID-derived device ID,
 * so one STM32 image serves every unit. Keep exactly one "{id}" per template.
 */
#define PROTOCOL_TOPIC_TELEMETRY    "aquafarm/v1/feeder/{id}/telemetry"
#define PROTOCOL_TOPIC_COMMAND      "aquafarm/v1/feeder/{id}/command"
#define PROTOCOL_TOPIC_COMMAND_ACK  "aquafarm/v1/feeder/{id}/command/response"
#define PROTOCOL_TOPIC_HEARTBEAT    "aquafarm/v1/feeder/{id}/heartbeat"
#define PROTOCOL_TOPIC_CONFIG       "aquafarm/v1/feeder/{id}/config"

/* Time source, also owned by the STM32 side. */
#define PROTOCOL_NTP_SERVER_1       "pool.ntp.org"
#define PROTOCOL_NTP_SERVER_2       "time.nist.gov"
#define PROTOCOL_TIMEZONE           "IST-5:30"

/* Timings carried in the descriptor. */
#define PROTOCOL_ACK_TIMEOUT_MS     5000U
#define PROTOCOL_AWS_RETRY_MS       10000U
#define PROTOCOL_DESCRIPTOR_RETRY_MS 2000U
#define PROTOCOL_RTC_MORNING_HOUR   6U
#define PROTOCOL_RTC_EVENING_HOUR   18U

/*
 * Build the descriptor blob (header + TLVs + CRC16).
 * Returns the number of bytes written, or 0 on error.
 */
uint16_t ProtocolConfig_BuildBlob(uint8_t *out, uint16_t maxLen);

/*
 * Transmit the descriptor as one or more 0x09 frames on UART6.
 * Must be called from TelemetryTask, the only task that transmits on UART6.
 */
void ProtocolConfig_Send(void);

#ifdef __cplusplus
}
#endif

#endif /* INC_PROTOCOL_CONFIG_H_ */

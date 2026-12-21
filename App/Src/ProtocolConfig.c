/*
 * ProtocolConfig.c
 *
 * Serialises the UART frame table, MQTT topic templates and time settings into
 * a compact TLV blob and sends it to the ESP32 as chunked 0x09 frames.
 *
 * Blob layout (big-endian multi-byte fields):
 *
 *   [0] 'P'  [1] 'C'  [2] schema  [3..4] total length
 *   [5..]  TLV records: type (1), length (1), value (length)
 *   [end-2..end-1]  CRC16/CCITT-FALSE over everything before the CRC
 *
 * TLV types:
 *   0x01 protocol version (u16)
 *   0x02 UID size (u16)
 *   0x10..0x16 frame records (8 bytes each)
 *   0x20..0x24 topic templates (ASCII)
 *   0x30/0x31 NTP servers, 0x32 timezone
 *   0x40 timings (8 bytes)
 *   0x50 device info (4 bytes)
 *
 * Frame record (8 bytes):
 *   [0] command byte
 *   [1] data length
 *   [2] tail length (CR/LF = 2)
 *   [3] UID offset inside the data payload (0xFF = none)
 *   [4] UTC timestamp offset inside the data payload (0xFF = none)
 *   [5] firmware-version offset inside the data payload (0xFF = none)
 *   [6] restart-reason offset inside the data payload (0xFF = none)
 *   [7] reserved
 */

#include "main.h"
#include "ProtocolConfig.h"
#include "EEPROM.h"
#include "Telemetry_task.h"
#include "UartCom_task.h"
#include "cmsis_os.h"
#include <string.h>

/* Frame ids in the same order the ESP32 expects (see Descriptor.h). */
#define PROTO_FRAME_TELEMETRY   0x10U
#define PROTO_FRAME_HEARTBEAT   0x11U
#define PROTO_FRAME_CONFIG      0x12U
#define PROTO_FRAME_CLOUD_CMD   0x13U
#define PROTO_FRAME_RTC         0x14U
#define PROTO_FRAME_STATUS      0x15U
#define PROTO_FRAME_ACK         0x16U

#define PROTO_TOPIC_TELEMETRY   0x20U
#define PROTO_TOPIC_COMMAND     0x21U
#define PROTO_TOPIC_COMMAND_ACK 0x22U
#define PROTO_TOPIC_HEARTBEAT   0x23U
#define PROTO_TOPIC_CONFIG      0x24U

#define PROTO_NTP_1             0x30U
#define PROTO_NTP_2             0x31U
#define PROTO_TIMEZONE          0x32U
#define PROTO_TIMINGS           0x40U
#define PROTO_DEVICE_INFO       0x50U

/* Extension records (handled generically by the ESP32). */
#define PROTO_EXTRA_FRAME       0x60U
#define PROTO_EXTRA_TOPIC       0x61U

/* Wi-Fi credentials consumed by the ESP32 before it joins the network. */
#define PROTO_WIFI_SSID         0x70U
#define PROTO_WIFI_PASSWORD     0x71U

/*
 * Turn an over-long credential literal into a build error instead of a
 * descriptor that builds to zero bytes at runtime.
 */
typedef char proto_wifi_ssid_size_check[
    (sizeof(PROTOCOL_WIFI_SSID) <= (PROTOCOL_WIFI_SSID_MAX + 1U)) ? 1 : -1];
typedef char proto_wifi_pass_size_check[
    (sizeof(PROTOCOL_WIFI_PASSWORD) <= (PROTOCOL_WIFI_PASSWORD_MAX + 1U)) ? 1 : -1];

/* CRC-16/CCITT-FALSE: poly 0x1021, init 0xFFFF, no reflection, no xor-out. */
static uint16_t proto_crc16(const uint8_t *data, uint16_t len)
{
    uint16_t crc = 0xFFFFU;
    uint16_t i;
    uint8_t bit;

    for (i = 0U; i < len; i++)
    {
        crc ^= (uint16_t)((uint16_t)data[i] << 8);
        for (bit = 0U; bit < 8U; bit++)
        {
            if ((crc & 0x8000U) != 0U)
            {
                crc = (uint16_t)((crc << 1) ^ 0x1021U);
            }
            else
            {
                crc = (uint16_t)(crc << 1);
            }
        }
    }

    return crc;
}

/*
 * Runtime Wi-Fi credentials. Initialised before the scheduler starts from
 * EEPROM (or the compile-time defaults when nothing valid is stored), then
 * updated by the USB 0x09 command.
 */
static char s_wifiSsid[PROTOCOL_WIFI_SSID_MAX + 1U];
static char s_wifiPassword[PROTOCOL_WIFI_PASSWORD_MAX + 1U];
static uint8_t s_wifiLoaded = 0U;

static uint8_t wifi_text_valid(const uint8_t *text, uint16_t len)
{
    uint16_t i;

    if (len == 0U)
    {
        return 1U;
    }
    if (text == NULL)
    {
        return 0U;
    }

    for (i = 0U; i < len; i++)
    {
        if ((text[i] < 0x20U) || (text[i] > 0x7EU))
        {
            return 0U;
        }
    }

    return 1U;
}

static void wifi_load_defaults_and_eeprom(void)
{
    uint8_t ssid[EEPROM_WIFI_SSID_MAX];
    uint8_t pass[EEPROM_WIFI_PASSWORD_MAX];
    uint16_t ssidLen;
    uint16_t passLen;

    if (s_wifiLoaded != 0U)
    {
        return;
    }
    s_wifiLoaded = 1U;

    /* Compile-time fallback; the size checks above guarantee it fits. */
    memcpy(s_wifiSsid, PROTOCOL_WIFI_SSID, sizeof(PROTOCOL_WIFI_SSID));
    memcpy(s_wifiPassword, PROTOCOL_WIFI_PASSWORD, sizeof(PROTOCOL_WIFI_PASSWORD));

    memset(ssid, 0, sizeof(ssid));
    memset(pass, 0, sizeof(pass));
    (void)EEPROM_ReadString(EEPROM_WIFI_SSID_ADDR, ssid, (uint16_t)sizeof(ssid));
    (void)EEPROM_ReadString(EEPROM_WIFI_PASSWORD_ADDR, pass, (uint16_t)sizeof(pass));

    ssidLen = (uint16_t)strlen((const char *)ssid);
    passLen = (uint16_t)strlen((const char *)pass);

    if ((ssidLen >= 1U) && (ssidLen <= PROTOCOL_WIFI_SSID_MAX) &&
        (passLen <= PROTOCOL_WIFI_PASSWORD_MAX) &&
        wifi_text_valid(ssid, ssidLen) && wifi_text_valid(pass, passLen))
    {
        memcpy(s_wifiSsid, ssid, (size_t)ssidLen + 1U);
        memcpy(s_wifiPassword, pass, (size_t)passLen + 1U);
    }
}

void ProtocolConfig_InitWifiCredentials(void)
{
    wifi_load_defaults_and_eeprom();
}

static uint8_t wifi_write_verified(uint16_t addr, const char *text,
                                   uint16_t maxSize)
{
    uint8_t verify[PROTOCOL_WIFI_PASSWORD_MAX + 1U];

    if (EEPROM_WriteString(addr, (const uint8_t *)text) != HAL_OK)
    {
        return 0U;
    }

    memset(verify, 0, sizeof(verify));
    (void)EEPROM_ReadString(addr, verify, maxSize);

    return (strcmp((const char *)verify, text) == 0) ? 1U : 0U;
}

uint8_t ProtocolConfig_SetWifiCredentials(const uint8_t *ssid, uint16_t ssidLen,
                                          const uint8_t *password,
                                          uint16_t passLen)
{
    char newSsid[PROTOCOL_WIFI_SSID_MAX + 1U];
    char newPass[PROTOCOL_WIFI_PASSWORD_MAX + 1U];
    char oldSsid[PROTOCOL_WIFI_SSID_MAX + 1U];
    char oldPass[PROTOCOL_WIFI_PASSWORD_MAX + 1U];

    if ((ssid == NULL) || (ssidLen == 0U) ||
        (ssidLen > PROTOCOL_WIFI_SSID_MAX) ||
        (passLen > PROTOCOL_WIFI_PASSWORD_MAX) ||
        !wifi_text_valid(ssid, ssidLen) ||
        !wifi_text_valid(password, passLen))
    {
        return 0U;
    }

    wifi_load_defaults_and_eeprom();

    taskENTER_CRITICAL();
    memcpy(oldSsid, s_wifiSsid, sizeof(oldSsid));
    memcpy(oldPass, s_wifiPassword, sizeof(oldPass));
    taskEXIT_CRITICAL();

    memset(newSsid, 0, sizeof(newSsid));
    memset(newPass, 0, sizeof(newPass));
    memcpy(newSsid, ssid, ssidLen);
    if (passLen != 0U)
    {
        memcpy(newPass, password, passLen);
    }

    if (wifi_write_verified(EEPROM_WIFI_SSID_ADDR, newSsid,
                            (uint16_t)sizeof(newSsid)) == 0U)
    {
        return 0U;
    }

    if (wifi_write_verified(EEPROM_WIFI_PASSWORD_ADDR, newPass,
                            (uint16_t)sizeof(newPass)) == 0U)
    {
        /* Best-effort rollback so a reboot cannot come up with a half pair. */
        (void)wifi_write_verified(EEPROM_WIFI_SSID_ADDR, oldSsid,
                                  (uint16_t)sizeof(oldSsid));
        (void)wifi_write_verified(EEPROM_WIFI_PASSWORD_ADDR, oldPass,
                                  (uint16_t)sizeof(oldPass));
        return 0U;
    }

    taskENTER_CRITICAL();
    memcpy(s_wifiSsid, newSsid, sizeof(s_wifiSsid));
    memcpy(s_wifiPassword, newPass, sizeof(s_wifiPassword));
    taskEXIT_CRITICAL();

    return 1U;
}

static uint16_t blob_put(uint8_t *out, uint16_t pos, uint16_t maxLen,
                         uint8_t type, const void *value, uint16_t len)
{
    if (((uint32_t)pos + 3U + (uint32_t)len) > (uint32_t)maxLen)
    {
        return 0U;
    }

    out[pos++] = type;
    out[pos++] = (uint8_t)len;

    if (len != 0U)
    {
        memcpy(&out[pos], value, len);
        pos = (uint16_t)(pos + len);
    }

    return pos;
}

static void make_frame_record(uint8_t *rec, uint8_t cmd, uint8_t dataLen,
                              uint8_t uidOffset, uint8_t utcOffset,
                              uint8_t verOffset, uint8_t restartOffset)
{
    rec[0] = cmd;
    rec[1] = dataLen;
    rec[2] = 2U;                 /* CR/LF */
    rec[3] = uidOffset;
    rec[4] = utcOffset;
    rec[5] = verOffset;
    rec[6] = restartOffset;
    rec[7] = 0U;                 /* reserved */
}

uint16_t ProtocolConfig_BuildBlob(uint8_t *out, uint16_t maxLen)
{
    uint16_t pos = 5U;
    uint16_t total;
    uint16_t crc;
    uint8_t tmp[10];

    if ((out == NULL) || (maxLen < 16U))
    {
        return 0U;
    }

    wifi_load_defaults_and_eeprom();

    /* Header: magic + schema version + placeholder for total length. */
    out[0] = (uint8_t)'P';
    out[1] = (uint8_t)'C';
    out[2] = (uint8_t)PROTOCOL_SCHEMA_VERSION;

    /* 0x01 product protocol version. */
    tmp[0] = (uint8_t)(PROTOCOL_SCHEMA_VERSION >> 8);
    tmp[1] = (uint8_t)(PROTOCOL_SCHEMA_VERSION & 0xFFU);
    pos = blob_put(out, pos, maxLen, 0x01U, tmp, 2U);
    if (pos == 0U) return 0U;

    /* 0x02 UID size. */
    tmp[0] = 0U;
    tmp[1] = (uint8_t)PROTOCOL_UID_SIZE;
    pos = blob_put(out, pos, maxLen, 0x02U, tmp, 2U);
    if (pos == 0U) return 0U;

    /* Frame table. Offset 0xFF means "field not present in this frame". */
    make_frame_record(tmp, (uint8_t)UART_CMD_TELEMETRY,
                      (uint8_t)TELEMETRY_DATA_SIZE,
                      0U, 15U, 40U, 0xFFU);
    pos = blob_put(out, pos, maxLen, PROTO_FRAME_TELEMETRY, tmp, 8U);
    if (pos == 0U) return 0U;

    make_frame_record(tmp, (uint8_t)UART_CMD_TELEMETRY,
                      (uint8_t)HEARTBEAT_DATA_SIZE,
                      0U, 15U, 0xFFU, 0xFFU);
    pos = blob_put(out, pos, maxLen, PROTO_FRAME_HEARTBEAT, tmp, 8U);
    if (pos == 0U) return 0U;

    make_frame_record(tmp, (uint8_t)UART_CMD_TELEMETRY,
                      (uint8_t)CONFIG_DATA_SIZE,
                      0U, 15U, 27U, 50U);
    pos = blob_put(out, pos, maxLen, PROTO_FRAME_CONFIG, tmp, 8U);
    if (pos == 0U) return 0U;

    make_frame_record(tmp, (uint8_t)UART_CMD_MQTT,
                      (uint8_t)PROTOCOL_CLOUD_CMD_DATA_SIZE,
                      0U, 12U, 0xFFU, 0xFFU);
    pos = blob_put(out, pos, maxLen, PROTO_FRAME_CLOUD_CMD, tmp, 8U);
    if (pos == 0U) return 0U;

    make_frame_record(tmp, (uint8_t)UART_CMD_RTC,
                      (uint8_t)PROTOCOL_RTC_DATA_SIZE,
                      0xFFU, 0xFFU, 0xFFU, 0xFFU);
    pos = blob_put(out, pos, maxLen, PROTO_FRAME_RTC, tmp, 8U);
    if (pos == 0U) return 0U;

    make_frame_record(tmp, (uint8_t)UART_CMD_STATUS,
                      (uint8_t)PROTOCOL_STATUS_DATA_SIZE,
                      0xFFU, 0xFFU, 0xFFU, 0xFFU);
    pos = blob_put(out, pos, maxLen, PROTO_FRAME_STATUS, tmp, 8U);
    if (pos == 0U) return 0U;

    make_frame_record(tmp, (uint8_t)UART_CMD_TELEMETRY,
                      (uint8_t)PROTOCOL_ACK_DATA_SIZE,
                      0xFFU, 0xFFU, 0xFFU, 0xFFU);
    pos = blob_put(out, pos, maxLen, PROTO_FRAME_ACK, tmp, 8U);
    if (pos == 0U) return 0U;

    /* Topics. */
    pos = blob_put(out, pos, maxLen, PROTO_TOPIC_TELEMETRY,
                   PROTOCOL_TOPIC_TELEMETRY,
                   (uint16_t)strlen(PROTOCOL_TOPIC_TELEMETRY));
    if (pos == 0U) return 0U;

    pos = blob_put(out, pos, maxLen, PROTO_TOPIC_COMMAND,
                   PROTOCOL_TOPIC_COMMAND,
                   (uint16_t)strlen(PROTOCOL_TOPIC_COMMAND));
    if (pos == 0U) return 0U;

    pos = blob_put(out, pos, maxLen, PROTO_TOPIC_COMMAND_ACK,
                   PROTOCOL_TOPIC_COMMAND_ACK,
                   (uint16_t)strlen(PROTOCOL_TOPIC_COMMAND_ACK));
    if (pos == 0U) return 0U;

    pos = blob_put(out, pos, maxLen, PROTO_TOPIC_HEARTBEAT,
                   PROTOCOL_TOPIC_HEARTBEAT,
                   (uint16_t)strlen(PROTOCOL_TOPIC_HEARTBEAT));
    if (pos == 0U) return 0U;

    pos = blob_put(out, pos, maxLen, PROTO_TOPIC_CONFIG,
                   PROTOCOL_TOPIC_CONFIG,
                   (uint16_t)strlen(PROTOCOL_TOPIC_CONFIG));
    if (pos == 0U) return 0U;

    /*
     * Extension records (0x60 frame / 0x61 topic) go here. The ESP32 stores
     * them generically and publishes any received frame to the referenced
     * topic, so future topics/packets are added here only.
     */

    /* Time source. */
    pos = blob_put(out, pos, maxLen, PROTO_NTP_1,
                   PROTOCOL_NTP_SERVER_1,
                   (uint16_t)strlen(PROTOCOL_NTP_SERVER_1));
    if (pos == 0U) return 0U;

    pos = blob_put(out, pos, maxLen, PROTO_NTP_2,
                   PROTOCOL_NTP_SERVER_2,
                   (uint16_t)strlen(PROTOCOL_NTP_SERVER_2));
    if (pos == 0U) return 0U;

    pos = blob_put(out, pos, maxLen, PROTO_TIMEZONE,
                   PROTOCOL_TIMEZONE,
                   (uint16_t)strlen(PROTOCOL_TIMEZONE));
    if (pos == 0U) return 0U;

    /* Timings: ack timeout, AWS retry, descriptor retry, RTC hours. */
    tmp[0] = (uint8_t)(PROTOCOL_ACK_TIMEOUT_MS >> 8);
    tmp[1] = (uint8_t)(PROTOCOL_ACK_TIMEOUT_MS & 0xFFU);
    tmp[2] = (uint8_t)(PROTOCOL_AWS_RETRY_MS >> 8);
    tmp[3] = (uint8_t)(PROTOCOL_AWS_RETRY_MS & 0xFFU);
    tmp[4] = (uint8_t)(PROTOCOL_DESCRIPTOR_RETRY_MS >> 8);
    tmp[5] = (uint8_t)(PROTOCOL_DESCRIPTOR_RETRY_MS & 0xFFU);
    tmp[6] = (uint8_t)PROTOCOL_RTC_MORNING_HOUR;
    tmp[7] = (uint8_t)PROTOCOL_RTC_EVENING_HOUR;
    pos = blob_put(out, pos, maxLen, PROTO_TIMINGS, tmp, 8U);
    if (pos == 0U) return 0U;

    /* Device info: hardware, firmware year, month, major:minor. */
    tmp[0] = (uint8_t)HARDWARE_VERSION;
    tmp[1] = (uint8_t)FW_VERSION_YEAR;
    tmp[2] = (uint8_t)FW_VERSION_MONTH;
    tmp[3] = (uint8_t)SOFTWARE_VERSION;
    pos = blob_put(out, pos, maxLen, PROTO_DEVICE_INFO, tmp, 4U);
    if (pos == 0U) return 0U;

    /*
     * Wi-Fi credentials. The ESP32 uses these instead of credentials compiled
     * into its own image, so changing the network/password is an STM32-only
     * operation (compile-time default or runtime USB 0x09 command). Send the
     * SSID first, then the password (empty = open network).
     */
    {
        char wifiSsid[PROTOCOL_WIFI_SSID_MAX + 1U];
        char wifiPassword[PROTOCOL_WIFI_PASSWORD_MAX + 1U];
        uint16_t wifiSsidLen;
        uint16_t wifiPasswordLen;

        taskENTER_CRITICAL();
        memcpy(wifiSsid, s_wifiSsid, sizeof(wifiSsid));
        memcpy(wifiPassword, s_wifiPassword, sizeof(wifiPassword));
        taskEXIT_CRITICAL();

        wifiSsidLen = (uint16_t)strlen(wifiSsid);
        wifiPasswordLen = (uint16_t)strlen(wifiPassword);

        pos = blob_put(out, pos, maxLen, PROTO_WIFI_SSID,
                       wifiSsid, wifiSsidLen);
        if (pos == 0U) return 0U;

        pos = blob_put(out, pos, maxLen, PROTO_WIFI_PASSWORD,
                       wifiPassword, wifiPasswordLen);
        if (pos == 0U) return 0U;
    }

    /* Fill in the total length and append the CRC. */
    total = (uint16_t)(pos + 2U);
    out[3] = (uint8_t)(total >> 8);
    out[4] = (uint8_t)(total & 0xFFU);

    crc = proto_crc16(out, pos);
    out[pos++] = (uint8_t)(crc >> 8);
    out[pos++] = (uint8_t)(crc & 0xFFU);

    return pos;
}

void ProtocolConfig_Send(void)
{
    uint8_t blob[PROTOCOL_DESCRIPTOR_MAX];
    uint16_t blobLen;
    uint8_t totalChunks;
    uint8_t chunk;

    blobLen = ProtocolConfig_BuildBlob(blob, (uint16_t)sizeof(blob));
    if (blobLen == 0U)
    {
        return;
    }

    totalChunks = (uint8_t)((blobLen + PROTOCOL_CHUNK_SIZE - 1U) /
                            PROTOCOL_CHUNK_SIZE);

    for (chunk = 0U; chunk < totalChunks; chunk++)
    {
        uint8_t frame[PROTOCOL_CHUNK_SIZE + 6U];
        uint16_t offset = (uint16_t)chunk * PROTOCOL_CHUNK_SIZE;
        uint16_t dataLen = (uint16_t)(blobLen - offset);

        if (dataLen > PROTOCOL_CHUNK_SIZE)
        {
            dataLen = PROTOCOL_CHUNK_SIZE;
        }

        frame[0] = PROTOCOL_DESCRIPTOR_CMD;
        frame[1] = (uint8_t)(2U + dataLen);
        frame[2] = totalChunks;
        frame[3] = chunk;
        memcpy(&frame[4], &blob[offset], dataLen);
        frame[4U + dataLen] = 0x0DU;
        frame[5U + dataLen] = 0x0AU;

        (void)HAL_UART_Transmit(&huart6, frame,
                                (uint16_t)(dataLen + 6U), 100U);
    }
}

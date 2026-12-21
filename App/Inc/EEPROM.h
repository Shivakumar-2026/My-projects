/*
 * EEPROM.h
 *
 *  Created on: 05-September-2026
 *      Author: Shivakumar
 */
/* Define to prevent recursive inclusion -----------------------------*/
#ifndef INC_EEPROM_H_
#define INC_EEPROM_H_

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ----------------------------------------------------------*/
#include "main.h"

/* Define ------------------------------------------------------------*/
#define EEPROM_ADDR       		0xA0U
#define EEPROM_MAX_ADDR   		2047U
#define EEPROM_PAGE_SIZE   		16U   /* 24C16 write page - never cross in one transfer */
#define EEPROM_CONFIG_ADDR    	0x0010
/*
 * Latched emergency stop, kept outside the config block on purpose.
 *
 * It is one byte with its own marker, so it can be written and read without
 * touching the feed settings, without a magic/layout change for units already
 * in the field, and without the reboot that a config save performs. 0x0002 is
 * below the config block at 0x0010 and is not used by anything else.
 */
#define EEPROM_ESTOP_ADDR      0x0002U
#define EEPROM_ESTOP_MARK      0x5AU
/*
 * Today's delivered total, so the grams/kg line on HOME survives a reboot
 * (including the reboot that every config save performs).
 *
 * Stored as the date it belongs to plus the auger run time in seconds; the
 * grams on screen are derived from the run time with the same constant th e
 * panel uses, so there is only one number to keep and it cannot disagree with
 * the display. 10 bytes at 0x0030, inside a single 16-byte page. The config
 * block ends at 0x0027, so there is no overlap.
 */
#define EEPROM_DELIVERED_ADDR  0x0030U
#define EEPROM_DELIVERED_MAGIC 0xC3U
#define EEPROM_DELIVERED_MAX_SEC 86400UL

/*
 * Wi-Fi credentials provisioned over the USB CDC command channel.
 *
 * Each string is NUL-terminated. The SSID block holds up to 32 bytes plus the
 * terminator at 0x0040..0x0060; the password block holds up to 63 bytes plus
 * the terminator at 0x0060..0x009F. A non-empty valid SSID marks the pair as
 * provisioned (an empty password is a valid open-network setting); with no
 * valid SSID the descriptor falls back to the compile-time credentials in
 * ProtocolConfig.h.
 */
#define EEPROM_WIFI_SSID_ADDR      0x0040U
#define EEPROM_WIFI_SSID_MAX       33U
#define EEPROM_WIFI_PASSWORD_ADDR  0x0060U
#define EEPROM_WIFI_PASSWORD_MAX   64U
#define EEPROM_MAGIC          	0xA8  /* v4: kg 3 presets / pellet 5 presets */
#define EEPROM_MAGIC_V3       	0xA7  /* v3: kg 5 presets / pellet 3 presets */
#define EEPROM_DEFAULT_ON_SEC  10U   /* default ON time when not set */
#define EEPROM_DEFAULT_OFF_SEC 20U   /* default OFF time when not set */
#define SERIES_RESISTOR 		10000.0f
#define NOMINAL_RESISTANCE    	10000.0f
#define CONFIG_PAYLOAD_LENGTH        14U   /* kg, pellet, on(4B), off(4B), start_h, start_m, stop_h, stop_m */
#define CONFIG_PAYLOAD_LENGTH_HOURS  12U   /* hour-only window frame (minutes forced to :00) */
#define CONFIG_PAYLOAD_LENGTH_LEGACY 10U   /* pre-window format without start/stop hours */

/* Preset tables, in index order. Single source of truth: the display
 * menu and the app mapping index into these.
 *
 * CONFIG_PELLET_KG_VALUES is the user-facing feed-rate selection: the KG page
 * in config mode lets the operator pick 1 kg/hr to 80 kg/hr in 1 kg steps
 * (80 entries). It is stored and reported, but Motor 2 now always runs at a
 * fixed 50 % duty (FEED_MOTOR2_DUTY in main.c), so the kg/hr preset no longer
 * changes the motor speed. */
#define CONFIG_KG_DUTY_VALUES      {50U, 75U, 95U}
#define CONFIG_PELLET_KG_VALUES    {1U, 2U, 3U, 4U, 5U, 6U, 7U, 8U, \
                                    9U, 10U, 11U, 12U, 13U, 14U, 15U, 16U, \
                                    17U, 18U, 19U, 20U, 21U, 22U, 23U, 24U, \
                                    25U, 26U, 27U, 28U, 29U, 30U, 31U, 32U, \
                                    33U, 34U, 35U, 36U, 37U, 38U, 39U, 40U, \
                                    41U, 42U, 43U, 44U, 45U, 46U, 47U, 48U, \
                                    49U, 50U, 51U, 52U, 53U, 54U, 55U, 56U, \
                                    57U, 58U, 59U, 60U, 61U, 62U, 63U, 64U, \
                                    65U, 66U, 67U, 68U, 69U, 70U, 71U, 72U, \
                                    73U, 74U, 75U, 76U, 77U, 78U, 79U, 80U}

/* Table sizes (must match the value lists above) */
#define CONFIG_KG_COUNT         3U
#define CONFIG_PELLET_COUNT     80U

/*
 * Upper bound for ON/OFF times (seconds).
 * Also keeps on_time_sec * 1000U from overflowing uint32_t.
 */
#define CONFIG_TIME_MAX_SEC     86400U
/* Macro -------------------------------------------------------------*/

/* Typedef -----------------------------------------------------------*/

typedef struct
{
    uint8_t magic;
    uint8_t kg_index;
    uint8_t pellet_index;
    uint32_t on_time_sec;
    uint32_t off_time_sec;
    uint8_t day;
    uint8_t month;
    uint8_t year;
    uint8_t hour;         /* config change time stamped from RTC */
    uint8_t minute;
    uint8_t second;
    uint8_t start_hour;   /* daily window open hour   (0-23) */
    uint8_t start_minute; /* daily window open minute (0-59) */
    uint8_t stop_hour;    /* daily window close hour   (0-23) */
    uint8_t stop_minute;  /* daily window close minute (0-59) */

    /*
     * Cloud-issued parameters, stored when an MQTT command arrives: the five
     * reserved bytes (18-22) of the MQTT command payload. Written into
     * config_payload[24..28] only on a cloud-config packet (reason 01);
     * local and restart packets carry zeros there.
     */
    uint8_t cloud_data[5];

} eeprom_config_t;

/* Variables ---------------------------------------------------------*/
extern eeprom_config_t g_eeprom_config;

/*
 * Set by EEPROM_Write_Config() once a save has been verified and the restart
 * that applies it is pending. The display uses it to flush today's delivered
 * total in the half second before the reset, so a config save does not cost
 * the last minute of the grams/kg line.
 */
extern volatile uint8_t g_config_reboot_pending;

/*
 * Config source flag, set by EEPROM_Write_Config() callers:
 *  0 = remote (mobile app / UART / cloud)
 *  1 = local (display & keypad)
 */
/*
 * Restart reason flag, set by main.c at boot:
 *  0 = on-demand (config save or other)
 *  1 = scheduled daily restart (e.g., 6 AM startdefault)
 */
extern volatile uint8_t g_config_source;

/*
 * Carry the config-save cause across the reset that applies a save (RTC backup
 * registers DR2/DR3). Save before resetting, restore at boot before the config
 * packet is built, clear once that boot packet has been sent so an ordinary
 * power cycle starts from the defaults again.
 */
void EEPROM_ConfigCause_Save(void);
void EEPROM_ConfigCause_Restore(void);
void EEPROM_ConfigCause_Clear(void);

/*
 * Config sent flag (persisted across restarts via RTC BKP DR4):
 *  0 = not yet sent (first boot after config save)
 *  1 = already sent (subsequent boots skip re-queue)
 */
void EEPROM_ConfigSent_Save(void);
void EEPROM_ConfigSent_Restore(void);
void EEPROM_ConfigSent_Clear(void);

/*
 * Restart reason flag, set by main.c at boot:
 *  0 = on-demand (config save or other)
 *  1 = scheduled daily restart (e.g., 6 AM startdefault)
 */
extern volatile uint8_t g_restart_reason;
void EEPROM_Init(I2C_HandleTypeDef *hi2c);
void EEPROM_Write_Config(void);
void EEPROM_Read_Config(void);
uint8_t EEPROM_Read_EStop(void);
HAL_StatusTypeDef EEPROM_Write_EStop(uint8_t latched);
uint8_t EEPROM_ReadDelivered(uint32_t *day_serial, uint32_t *on_sec);
HAL_StatusTypeDef EEPROM_WriteDelivered(uint32_t day_serial, uint32_t on_sec);
HAL_StatusTypeDef EEPROM_WriteByte(uint16_t mem_addr, uint8_t data);
uint8_t EEPROM_ReadByte(uint16_t mem_addr);
HAL_StatusTypeDef EEPROM_WriteString(uint16_t mem_addr, const uint8_t *data);
HAL_StatusTypeDef EEPROM_ReadString(uint16_t mem_addr, uint8_t *data, uint16_t size);

#ifdef __cplusplus
}
#endif

#endif

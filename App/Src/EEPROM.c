/*
 * Motor_task.C
 *
 *  Created on: 05-September-2026
 *      Author: Shivakumar
 */

/* Includes ------------------------------------------------------------------*/
#include "EEPROM.h"
#include "Telemetry_task.h"
#include "UartCom_task.h"
#include "stdlib.h"
#include "string.h"
#include "stdio.h"
#include "ulog.h"
#include "cmsis_os.h"

/* Typedef -------------------------------------------------------------------*/
static I2C_HandleTypeDef *eeprom_i2c = NULL;

eeprom_config_t g_eeprom_config = {0};

volatile uint8_t g_config_reboot_pending = 0U;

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
volatile uint8_t g_config_source = 0U;
volatile uint8_t g_restart_reason = 0U;  /* 0=on-demand, 1=scheduled daily */

/*
 * RTC backup registers that carry the save cause across the reset which
 * applies the configuration.
 *
 * g_config_source and g_restart_reason are ordinary RAM globals, so they are
 * lost the moment EEPROM_Write_Config() resets the MCU. Without this the
 * boot-time config packet is rebuilt with both defaults (0), and byte 52
 * always reports 01 (cloud/app) even after a display/keypad save or a
 * scheduled daily restart.
 *
 * DR1 is already used as the RTC clock-valid marker (0x1234), so the config
 * cause lives in the next two registers. Backup registers survive a software
 * reset as long as the backup domain keeps power (VBAT or the main supply).
 */
#define EEPROM_BKP_CONFIG_SOURCE   RTC_BKP_DR2
#define EEPROM_BKP_RESTART_REASON  RTC_BKP_DR3
#define EEPROM_BKP_CONFIG_SENT     RTC_BKP_DR4

void EEPROM_ConfigCause_Save(void)
{
    HAL_PWR_EnableBkUpAccess();
    (void)HAL_RTCEx_BKUPWrite(&hrtc, EEPROM_BKP_CONFIG_SOURCE,
                              (uint32_t)g_config_source);
    (void)HAL_RTCEx_BKUPWrite(&hrtc, EEPROM_BKP_RESTART_REASON,
                              (uint32_t)g_restart_reason);
}

void EEPROM_ConfigCause_Restore(void)
{
    g_config_source = (uint8_t)HAL_RTCEx_BKUPRead(&hrtc, EEPROM_BKP_CONFIG_SOURCE);
    g_restart_reason = (uint8_t)HAL_RTCEx_BKUPRead(&hrtc, EEPROM_BKP_RESTART_REASON);
}

void EEPROM_ConfigCause_Clear(void)
{
    HAL_PWR_EnableBkUpAccess();
    (void)HAL_RTCEx_BKUPWrite(&hrtc, EEPROM_BKP_CONFIG_SOURCE, 0U);
    (void)HAL_RTCEx_BKUPWrite(&hrtc, EEPROM_BKP_RESTART_REASON, 0U);
}

void EEPROM_ConfigSent_Save(void)
{
    HAL_PWR_EnableBkUpAccess();
    (void)HAL_RTCEx_BKUPWrite(&hrtc, EEPROM_BKP_CONFIG_SENT, 1U);
}

void EEPROM_ConfigSent_Restore(void)
{
    g_config_tx_pending = (uint8_t)HAL_RTCEx_BKUPRead(&hrtc, EEPROM_BKP_CONFIG_SENT);
}

void EEPROM_ConfigSent_Clear(void)
{
    HAL_PWR_EnableBkUpAccess();
    (void)HAL_RTCEx_BKUPWrite(&hrtc, EEPROM_BKP_CONFIG_SENT, 0U);
}

extern osMutexId_t I2C3_mtxHandle;

static void I2C3_Lock(void)
{
    if (I2C3_mtxHandle != NULL)
    {
        (void)osMutexAcquire(I2C3_mtxHandle, osWaitForever);
    }
}

static void I2C3_Unlock(void)
{
    if (I2C3_mtxHandle != NULL)
    {
        (void)osMutexRelease(I2C3_mtxHandle);
    }
}

/* Define --------------------------------------------------------------------*/

/* Macro ---------------------------------------------------------------------*/

/* Variables -----------------------------------------------------------------*/

/* Function prototypes -------------------------------------------------------*/

static uint16_t EEPROM_GetDeviceAddress(uint16_t mem_addr);
static void EEPROM_AllowWrites(void);

/*
 * Probed once by EEPROM_Init(). EEPROM_Init runs before ULOG_INIT(), so
 * the result is stored here and reported later from
 * EEPROM_Read_Config(), which runs inside a task with logging live.
 */
static uint8_t eeprom_present = 0U;
static uint16_t eeprom_dev_addr = 0U;

void EEPROM_Init(I2C_HandleTypeDef *hi2c)
{
    uint16_t dev;
    uint8_t  tries;

    eeprom_i2c = hi2c;
    eeprom_present = 0U;

    if (eeprom_i2c == NULL)
    {
        return;
    }

    /* Make sure the part is not left write-protected by a previous state. */
    EEPROM_AllowWrites();

    /*
     * Probe every device address the 24C16 block scheme can select.
     * Without this a disabled part or a mis-strapped WP/A0 line only
     * shows up much later as "config invalid", which reads like data loss.
     */
    for (tries = 0; tries < 4U && eeprom_present == 0U; tries++)
    {
        HAL_Delay(10);

        for (dev = EEPROM_GetDeviceAddress(0);
             dev <= EEPROM_GetDeviceAddress(EEPROM_MAX_ADDR);
             dev += 2U)
        {
            if (HAL_I2C_IsDeviceReady(eeprom_i2c, dev, 2, 100) == HAL_OK)
            {
                eeprom_present = 1U;
                eeprom_dev_addr = dev;
                break;
            }
        }
    }
}

static uint16_t EEPROM_GetDeviceAddress(uint16_t mem_addr)
{
    uint16_t block;
    block = (mem_addr >> 8) & 0x07U;
    return (uint16_t)(EEPROM_ADDR | (block << 1));
}

static uint8_t EEPROM_GetWordAddress(uint16_t mem_addr)
{
    return (uint8_t)(mem_addr & 0xFFU);
}

/*
 * PB4 is the 24Cxx write-protect input and is ACTIVE HIGH. Driving it high
 * does not stop the part from ACKing - reads keep returning the old data and
 * every HAL call returns HAL_OK - so a write-protected EEPROM is completely
 * invisible from the return codes and just looks like the settings stopped
 * saving. Re-assert the correct level immediately before every write.
 */
static void EEPROM_AllowWrites(void)
{
#if EEPROM_WP_IS_ACTIVE_HIGH
    HAL_GPIO_WritePin(EEPROM_ENABLE_GPIO_Port, EEPROM_ENABLE_Pin, GPIO_PIN_RESET);
#else
    HAL_GPIO_WritePin(EEPROM_ENABLE_GPIO_Port, EEPROM_ENABLE_Pin, GPIO_PIN_SET);
#endif
}

HAL_StatusTypeDef EEPROM_WriteByte(uint16_t mem_addr, uint8_t data)
{
    uint16_t dev_addr;
    uint8_t word_addr;
    HAL_StatusTypeDef status;

    if ((eeprom_i2c == NULL) || (mem_addr > EEPROM_MAX_ADDR)){
        ULOG_ERROR("EEPROM WRITE INVALID: addr=0x%04X", mem_addr);
        return HAL_ERROR;
    }

    dev_addr = EEPROM_GetDeviceAddress(mem_addr);
    word_addr = EEPROM_GetWordAddress(mem_addr);
    ULOG_DEBUG("WRITE: MEM=0x%04X DEV=0x%02X DATA=0x%02X",mem_addr, dev_addr, data);

    EEPROM_AllowWrites();
    I2C3_Lock();
    status = HAL_I2C_Mem_Write(eeprom_i2c,dev_addr,word_addr,I2C_MEMADD_SIZE_8BIT, &data,1,100);
    I2C3_Unlock();

    ULOG_DEBUG("WRITE STATUS=%d", status);
    if (status != HAL_OK){
        ULOG_ERROR("WRITE ERROR: HAL_I2C_GetError()=0x%08lX", HAL_I2C_GetError(eeprom_i2c));
        return status;
    }

    return HAL_OK;
}



uint8_t EEPROM_ReadByte(uint16_t mem_addr)
{
	uint16_t dev_addr;
	uint8_t word_addr;
	uint8_t data = 0;

	if((eeprom_i2c == NULL) || (mem_addr > EEPROM_MAX_ADDR)) {
		return 0;
	}

	dev_addr  = EEPROM_GetDeviceAddress(mem_addr);
	word_addr = EEPROM_GetWordAddress(mem_addr);
    I2C3_Lock();
	HAL_I2C_Mem_Read(eeprom_i2c, dev_addr, word_addr, I2C_MEMADD_SIZE_8BIT, &data, 1, 100);
    I2C3_Unlock();

	return data;
}

/*
 * Wait for the 24Cxx internal write cycle to finish after one byte/page write.
 * Without this the next byte is sent while the part is still busy and NACKs,
 * which matters for multi-byte strings (credentials are up to 64 bytes).
 */
static HAL_StatusTypeDef EEPROM_WaitWriteCycle(uint16_t mem_addr)
{
    uint16_t dev_addr = EEPROM_GetDeviceAddress(mem_addr);
    uint32_t start_tick = HAL_GetTick();
    HAL_StatusTypeDef status;

    I2C3_Lock();
    for (;;)
    {
        status = HAL_I2C_IsDeviceReady(eeprom_i2c, dev_addr, 1U, 10U);
        if (status == HAL_OK)
        {
            break;
        }
        if ((HAL_GetTick() - start_tick) >= 50U)
        {
            break;
        }
    }
    I2C3_Unlock();

    return (status == HAL_OK) ? HAL_OK : HAL_TIMEOUT;
}

HAL_StatusTypeDef EEPROM_WriteString(uint16_t mem_addr, const uint8_t *data)
{
    uint16_t i = 0;
    HAL_StatusTypeDef status;

    if(data == NULL) {
        return HAL_ERROR;
    }

    while(data[i] != '\0') {
        if((mem_addr + i) > EEPROM_MAX_ADDR) {
            return HAL_ERROR;
        }

        status = EEPROM_WriteByte(mem_addr + i, data[i]);
        if(status != HAL_OK) {
            ULOG_ERROR("EEPROM_WriteString Error");
            return status;
        }
        status = EEPROM_WaitWriteCycle(mem_addr + i);
        if(status != HAL_OK) {
            ULOG_ERROR("EEPROM_WriteString busy timeout");
            return status;
        }
        i++;
    }

    if((mem_addr + i) > EEPROM_MAX_ADDR) {
        return HAL_ERROR;
    }
    status = EEPROM_WriteByte(mem_addr + i, '\0');
    if(status == HAL_OK) {
        status = EEPROM_WaitWriteCycle(mem_addr + i);
    }
    return status;
}

HAL_StatusTypeDef EEPROM_ReadString(uint16_t mem_addr, uint8_t *data, uint16_t size)
{
    uint16_t i;
    if(data == NULL || size == 0) {
        return HAL_ERROR;
    }

    for(i = 0; i < size - 1U; i++) {
        data[i] = EEPROM_ReadByte(mem_addr + i);
        if(data[i] == '\0') {
            return HAL_OK;
        }
    }
    data[size - 1U] = '\0';
    return HAL_OK;
}
void EEPROM_Write_Config(void)
{

    uint16_t dev_addr;
    uint8_t word_addr;
    HAL_StatusTypeDef status;

    uint8_t  expected[sizeof(g_eeprom_config)];
    uint8_t  verify[sizeof(g_eeprom_config)];

    RTC_TimeTypeDef sTime;
    RTC_DateTypeDef sDate;

    /* The config fields are owned by the callers (UART / display menu), so
     * snapshot them: the padding clear below wipes the whole struct. */
    eeprom_config_t staged = g_eeprom_config;

    /* HAL requires the time read before the date */
    HAL_RTC_GetTime(&hrtc, &sTime, RTC_FORMAT_BIN);
    HAL_RTC_GetDate(&hrtc, &sDate, RTC_FORMAT_BIN);

    /* Rebuild the struct from zero so the padding byte is deterministic and
     * the verify compare below can only fail on a real write fault. */
    memset(&g_eeprom_config, 0, sizeof(g_eeprom_config));

    g_eeprom_config.magic        = EEPROM_MAGIC;
    g_eeprom_config.kg_index     = staged.kg_index;
    g_eeprom_config.pellet_index = staged.pellet_index;
    g_eeprom_config.on_time_sec  = staged.on_time_sec;
    g_eeprom_config.off_time_sec = staged.off_time_sec;
    g_eeprom_config.day          = sDate.Date;
    g_eeprom_config.month        = sDate.Month;
    g_eeprom_config.year         = sDate.Year;
    g_eeprom_config.hour         = sTime.Hours;
    g_eeprom_config.minute       = sTime.Minutes;
    g_eeprom_config.second       = sTime.Seconds;
    g_eeprom_config.start_hour   = staged.start_hour;
    g_eeprom_config.start_minute = staged.start_minute;
    g_eeprom_config.stop_hour    = staged.stop_hour;
    g_eeprom_config.stop_minute  = staged.stop_minute;
    memcpy(g_eeprom_config.cloud_data, staged.cloud_data, 5U);

    uint8_t *ptr = (uint8_t *)&g_eeprom_config;
    uint16_t remaining = (uint16_t)sizeof(g_eeprom_config);

    memcpy(expected, ptr, sizeof(expected));

    /* Never write while the WP pin could be asserting - the part would ACK,
     * return HAL_OK and drop the data on the floor. */
    EEPROM_AllowWrites();

    word_addr = EEPROM_GetWordAddress(EEPROM_CONFIG_ADDR);

    /*
     * Write page by page. A 24Cxx device wraps its address counter
     * inside the current page when a transfer crosses the page
     * boundary. The 24-byte config at 0x10 crosses at 0x20, so a
     * single bulk write used to wrap the trailing window bytes
     * back onto 0x10 and destroy the magic byte - the config then
     * failed validation on every read-back and reboot.
     */
    while (remaining > 0U)
    {
        uint8_t page_left = (uint8_t)(EEPROM_PAGE_SIZE - (word_addr % EEPROM_PAGE_SIZE));
        uint8_t chunk = (remaining < page_left) ? (uint8_t)remaining : page_left;

        dev_addr = EEPROM_GetDeviceAddress(word_addr);

        I2C3_Lock();
        status = HAL_I2C_Mem_Write(eeprom_i2c, dev_addr, word_addr, I2C_MEMADD_SIZE_8BIT,
                                   ptr, chunk, 100);
        if (status == HAL_OK)
        {
            /* Wait until the EEPROM finishes this page write cycle. */
            uint32_t start_tick = HAL_GetTick();
            while (HAL_I2C_IsDeviceReady(eeprom_i2c, dev_addr, 1, 10) != HAL_OK) {
                if ((HAL_GetTick() - start_tick) >= 50U){
                    status = HAL_TIMEOUT;
                    break;
                }
            }
        }
        I2C3_Unlock();

        if (status != HAL_OK){
            ULOG_ERROR("EEPROM CONFIG WRITE ERROR: %d", status);
            return;
        }

        word_addr = (uint8_t)(word_addr + chunk);
        ptr       += chunk;
        remaining  = (uint16_t)(remaining - chunk);
    }

    /*
     * Read the bytes back and compare. This is the only way to catch the
     * failure mode that makes the EEPROM look dead: a write-protected part
     * (WP asserted) still ACKs every transfer and every HAL status is
     * HAL_OK, so without this check a save is silently lost and the next
     * boot reports "config invalid" with nothing to act on.
     */
    memset(verify, 0, sizeof(verify));

    I2C3_Lock();
    status = HAL_I2C_Mem_Read(eeprom_i2c,
                              EEPROM_GetDeviceAddress(EEPROM_CONFIG_ADDR),
                              EEPROM_GetWordAddress(EEPROM_CONFIG_ADDR),
                              I2C_MEMADD_SIZE_8BIT,
                              verify, (uint16_t)sizeof(verify), 100U);
    I2C3_Unlock();

    if (status != HAL_OK)
    {
        ULOG_ERROR("EEPROM CONFIG VERIFY READ ERROR: %d (0x%08lX)",
                   status, HAL_I2C_GetError(eeprom_i2c));
        ULOG_ERROR("EEPROM WRITE MAY NOT HAVE STICKED - check PB4/WP and SCL/SDA pull-ups");
        return;
    }

    if (memcmp(expected, verify, sizeof(expected)) != 0)
    {
        ULOG_ERROR("EEPROM CONFIG VERIFY MISMATCH - write was discarded");
        ULOG_ERROR("Most likely cause: PB4 write-protect asserted (WP is ACTIVE HIGH)");
        ULOG_ERROR("Expected: %02X %02X %02X %02X   Read back: %02X %02X %02X %02X",
                   expected[0], expected[1], expected[2], expected[3],
                   verify[0],   verify[1],   verify[2],   verify[3]);
        return;
    }

    /*
     * Give the terminal one neat block describing what was just saved and the
     * live state of the unit, rather than the same numbers arriving as
     * separate lines on either side of the restart below.
     */
    Telemetry_PrintConfigReport();

    /*
     * A save is only complete once the unit has restarted on it.
     *
     * Tasks copy parts of this structure when they start - the feed scheduler
     * takes the on/off times, the duty indices and the daily window, the
     * display keeps working copies, telemetry builds every frame from it - so
     * a config written mid-run leaves those copies stale until the next power
     * cycle. Restarting here makes "saved" and "in force" the same moment, and
     * covers every save path (raw UART CONFIG, MQTT START with changed
     * parameters, MQTT CONFIGURATION, keypad and display) with one rule.
     *
     * Only the success path reaches this point; a failed or unverified write
     * has already returned above, so an EEPROM fault stays visible and the
     * unit keeps running on the old settings instead of rebooting forever.
     *
     * osDelay, not HAL_Delay: the USB console pump runs at normal priority, and
     * a busy-wait would starve it - losing the very lines that explain the
     * restart. The kernel is always running here (every caller is a task), but
     * the state check keeps this safe if that ever changes.
     */
    /*
     * The config packet is sent once, by the boot packet in main.c after this
     * reset. Pushing a frame here as well made the ESP32 publish the config
     * twice on MQTT (one frame before the reset, one at boot).
     *
     * The boot packet still reports the right reason (1/2/3) because the cause
     * is carried across the reset in the RTC backup registers and restored by
     * EEPROM_ConfigCause_Restore() before that packet is built.
     */
    EEPROM_ConfigCause_Save();

    ULOG_INFO("Rebooting to apply saved configuration...");

    /* Tell the display task a reset is coming, so it can flush the delivered
     * total inside the half second this delay leaves it. */
    g_config_reboot_pending = 1U;

    /* Restart the ESP32 alongside the STM32 so it reconnects and re-syncs on
     * the new settings instead of running on the old ones. */
    ESP32_Reset();
    /* Suppress telemetry until the ESP32 proves its UART is alive. */
    g_telemetry_post_restart_suppress = 1U;

    if (osKernelGetState() == osKernelRunning)
    {
        osDelay(500U);
    }
    else
    {
        HAL_Delay(500U);
    }

    HAL_NVIC_SystemReset();
}

void EEPROM_Read_Config(void)
{
	uint8_t *ptr = (uint8_t *)&g_eeprom_config;
    HAL_StatusTypeDef status;

    memset(&g_eeprom_config, 0, sizeof(g_eeprom_config));

    if (eeprom_i2c == NULL){
        ULOG_ERROR("EEPROM READ ERROR: I2C handle NULL");
        return;
    }

    /*
     * Report the bus probe from EEPROM_Init(). An absent device here
     * means every read below returns 0xFF, which would otherwise be
     * reported as "config invalid" and look like lost settings.
     */
    if (eeprom_present == 0U)
    {
        ULOG_ERROR("EEPROM: no device answered on I2C3 (0x%02X..0x%02X) - "
                   "check PB4 enable, pull-ups and WP pin",
                   EEPROM_ADDR, EEPROM_ADDR | 0x0EU);
    }
    else
    {
        ULOG_INFO("EEPROM: present at 0x%02X", eeprom_dev_addr);
    }

    I2C3_Lock();
    status = HAL_I2C_Mem_Read(eeprom_i2c, EEPROM_GetDeviceAddress(EEPROM_CONFIG_ADDR), EEPROM_GetWordAddress(EEPROM_CONFIG_ADDR), I2C_MEMADD_SIZE_8BIT,ptr,sizeof(g_eeprom_config),100U);
    I2C3_Unlock();

    if (status != HAL_OK){
        ULOG_ERROR("EEPROM CONFIG READ ERROR: %d", status);
        ULOG_ERROR("I2C ERROR: 0x%08lX",HAL_I2C_GetError(eeprom_i2c));
        return;
    }

    ULOG_INFO("========== EEPROM CONFIG READ ==========");
    ULOG_INFO("MAGIC        : 0x%02X", g_eeprom_config.magic);

    /*
     * v3 -> v4 preset migration.
     *
     * v3 stored a 5-entry kg table (50/60/70/80/95) and a 3-entry pellet
     * table (50/75/95). v4 swaps those sizes. Translate the old indices by
     * position so a valid schedule survives the firmware update; an
     * out-of-range v3 index is still rejected below.
     *
     * Only RAM is rewritten. The new magic is stored by the next config
     * save, so this translation repeats harmlessly on every boot until a
     * save happens - and if that save never happens, the old block keeps
     * describing the same thing.
     */
    if (g_eeprom_config.magic == EEPROM_MAGIC_V3)
    {
        if ((g_eeprom_config.kg_index < 5U) &&
            (g_eeprom_config.pellet_index < 3U))
        {
            static const uint8_t kg_v3_to_v4[5]     = {0U, 0U, 1U, 1U, 2U};
            /* v3 pellet duty 50/75/95 % -> v4 kg/hr 30/50/75. The v4 table is
             * 1..80 kg in 1 kg steps, so 30/50/75 kg are indices 29/49/74. */
            static const uint8_t pellet_v3_to_v4[3] = {29U, 49U, 74U};

            g_eeprom_config.kg_index =
                kg_v3_to_v4[g_eeprom_config.kg_index];
            g_eeprom_config.pellet_index =
                pellet_v3_to_v4[g_eeprom_config.pellet_index];
            g_eeprom_config.magic = EEPROM_MAGIC;

            ULOG_INFO("EEPROM: v3 presets migrated to kg=%u/%u pellet=%u/%u",
                      g_eeprom_config.kg_index, CONFIG_KG_COUNT,
                      g_eeprom_config.pellet_index, CONFIG_PELLET_COUNT);
        }
    }

    if (g_eeprom_config.magic != EEPROM_MAGIC){
        ULOG_WARNING("EEPROM CONFIG INVALID");
        ULOG_WARNING("Expected MAGIC: 0x%02X", EEPROM_MAGIC);
        ULOG_INFO("========================================");
        memset(&g_eeprom_config, 0, sizeof(g_eeprom_config));
        return;
    }

    /* Reject values that would index past the duty tables or overflow
     * the ON/OFF timers - never trust raw EEPROM data. */
    if ((g_eeprom_config.kg_index >= CONFIG_KG_COUNT) ||
        (g_eeprom_config.pellet_index >= CONFIG_PELLET_COUNT) ||
        (g_eeprom_config.on_time_sec > CONFIG_TIME_MAX_SEC) ||
        (g_eeprom_config.off_time_sec > CONFIG_TIME_MAX_SEC) ||
        (g_eeprom_config.start_hour >= 24U) ||
        (g_eeprom_config.start_minute >= 60U) ||
        (g_eeprom_config.stop_hour >= 24U) ||
        (g_eeprom_config.stop_minute >= 60U) ||
        (g_eeprom_config.hour >= 24U) ||
        (g_eeprom_config.minute >= 60U) ||
        (g_eeprom_config.second >= 60U)){
        ULOG_WARNING("EEPROM CONFIG OUT OF RANGE");
        memset(&g_eeprom_config, 0, sizeof(g_eeprom_config));
        ULOG_INFO("========================================");
        return;
    }

    if (g_eeprom_config.on_time_sec == 0U)
    {
        g_eeprom_config.on_time_sec = EEPROM_DEFAULT_ON_SEC;
        ULOG_INFO("ON time defaulted to %u sec", EEPROM_DEFAULT_ON_SEC);
    }
    if (g_eeprom_config.off_time_sec == 0U)
    {
        g_eeprom_config.off_time_sec = EEPROM_DEFAULT_OFF_SEC;
        ULOG_INFO("OFF time defaulted to %u sec", EEPROM_DEFAULT_OFF_SEC);
    }


    ULOG_INFO("KG INDEX     : %u",  g_eeprom_config.kg_index);
    ULOG_INFO("PELLET INDEX : %u",  g_eeprom_config.pellet_index);
    ULOG_INFO("ON TIME      : %lu sec", (unsigned long)g_eeprom_config.on_time_sec);
    ULOG_INFO("OFF TIME     : %lu sec", (unsigned long)g_eeprom_config.off_time_sec);
    ULOG_INFO("WINDOW       : %02u:%02u -> %02u:%02u",
              g_eeprom_config.start_hour, g_eeprom_config.start_minute,
              g_eeprom_config.stop_hour,  g_eeprom_config.stop_minute);
    ULOG_INFO("SAVED AT     : %02u/%02u/20%02u %02u:%02u:%02u",
              g_eeprom_config.day, g_eeprom_config.month, g_eeprom_config.year,
              g_eeprom_config.hour, g_eeprom_config.minute, g_eeprom_config.second);
    ULOG_INFO("========================================");
}

/*
 * Latched emergency stop, persisted separately from the feed configuration.
 *
 * The flag lives in RAM (g_estop_latched) and is what every task gates on; this
 * byte is only how it survives a power cycle or the reboot that follows a
 * config save. Without it, the saved schedule would restart feeding the moment
 * the unit restarted, which is precisely what an emergency stop must not allow.
 *
 * A marker rather than a plain 0/1 so an erased (0xFF) or half-written byte is
 * read as "not latched" - the safe reading is the one that does not invent a
 * stop, because a phantom stop that nobody can explain is also a support call.
 */
uint8_t EEPROM_Read_EStop(void)
{
    uint8_t raw = EEPROM_ReadByte(EEPROM_ESTOP_ADDR);

    return (raw == EEPROM_ESTOP_MARK) ? 1U : 0U;
}

HAL_StatusTypeDef EEPROM_Write_EStop(uint8_t latched)
{
    uint8_t  value  = (latched != 0U) ? EEPROM_ESTOP_MARK : 0x00U;
    uint8_t  verify = 0xFFU;
    uint16_t dev_addr;
    uint32_t start_tick;
    HAL_StatusTypeDef status;

    if (eeprom_i2c == NULL)
    {
        ULOG_ERROR("E-STOP SAVE FAILED: EEPROM not initialised");
        return HAL_ERROR;
    }

    dev_addr = EEPROM_GetDeviceAddress(EEPROM_ESTOP_ADDR);

    status = EEPROM_WriteByte(EEPROM_ESTOP_ADDR, value);
    if (status != HAL_OK)
    {
        ULOG_ERROR("E-STOP SAVE FAILED: write error %d", status);
        return status;
    }

    /*
     * The 24Cxx ACKs its address while the internal write cycle is still
     * running and only then starts answering again, so wait for the part to be
     * ready before reading the byte back. Same handshake as the config write.
     */
    start_tick = HAL_GetTick();
    I2C3_Lock();
    while (HAL_I2C_IsDeviceReady(eeprom_i2c, dev_addr, 1, 10) != HAL_OK)
    {
        if ((HAL_GetTick() - start_tick) >= 50U)
        {
            I2C3_Unlock();
            ULOG_ERROR("E-STOP SAVE FAILED: EEPROM stayed busy");
            return HAL_TIMEOUT;
        }
    }

    status = HAL_I2C_Mem_Read(eeprom_i2c, dev_addr,
                              EEPROM_GetWordAddress(EEPROM_ESTOP_ADDR),
                              I2C_MEMADD_SIZE_8BIT, &verify, 1U, 100U);
    I2C3_Unlock();

    if ((status != HAL_OK) || (verify != value))
    {
        ULOG_ERROR("E-STOP SAVE FAILED: verify 0x%02X (wanted 0x%02X)",
                   verify, value);
        ULOG_ERROR("Most likely cause: PB4 write-protect asserted (WP is ACTIVE HIGH)");
        return HAL_ERROR;
    }

    ULOG_INFO("EEPROM: E-STOP %s", (latched != 0U) ? "LATCHED" : "CLEARED");
    return HAL_OK;
}

/*
 * Today's delivered total, persisted so the grams/kg line on HOME survives a
 * restart.
 *
 * The record is "the date it belongs to" plus "seconds the auger ran that day".
 * Storing the seconds rather than the grams keeps one number authoritative: the
 * panel derives grams from it with FEED_GRAMS_PER_HOUR, exactly as it does for
 * the live value, so a restored total reads the same as the one that was on the
 * glass. The date is what makes the restore safe - if the unit was off across
 * midnight, the saved day no longer matches and the display starts the new day
 * at zero instead of adding yesterday's feed to today's.
 *
 * Ten bytes, written as one page write at 0x0030: inside page 0x30-0x3F, so
 * the 24C16 page boundary is never crossed. The magic is the first byte, the
 * last is a checksum over the fields, and the write is verified by reading the
 * whole record back; a torn write (power lost mid-page) fails the magic or the
 * checksum and reads as "no saved total", which is the safe direction - a lost
 * total is better than a number from nowhere.
 */
#define EEPROM_DELIVERED_LEN  10U

uint8_t EEPROM_ReadDelivered(uint32_t *day_serial, uint32_t *on_sec)
{
    uint8_t  buf[EEPROM_DELIVERED_LEN];
    uint16_t dev_addr;
    uint32_t day;
    uint32_t sec;
    HAL_StatusTypeDef status;

    if ((day_serial == NULL) || (on_sec == NULL))
    {
        return 0U;
    }
    if (eeprom_i2c == NULL)
    {
        return 0U;
    }

    dev_addr = EEPROM_GetDeviceAddress(EEPROM_DELIVERED_ADDR);

    I2C3_Lock();
    status = HAL_I2C_Mem_Read(eeprom_i2c, dev_addr,
                              EEPROM_GetWordAddress(EEPROM_DELIVERED_ADDR),
                              I2C_MEMADD_SIZE_8BIT, buf, sizeof(buf), 100U);
    I2C3_Unlock();

    if ((status != HAL_OK) || (buf[0] != EEPROM_DELIVERED_MAGIC))
    {
        return 0U;
    }

    /* Last byte is a checksum over the two fields, so a write cut short by a
     * reset cannot come back as a plausible-but-wrong total. */
    {
        uint8_t sum = 0U;
        uint16_t i;

        for (i = 1U; i < (EEPROM_DELIVERED_LEN - 1U); i++)
        {
            sum = (uint8_t)(sum + buf[i]);
        }

        if (sum != buf[EEPROM_DELIVERED_LEN - 1U])
        {
            ULOG_WARNING("EEPROM: delivered total checksum mismatch, ignoring");
            return 0U;
        }
    }

    day = (uint32_t)buf[1] |
          ((uint32_t)buf[2] << 8) |
          ((uint32_t)buf[3] << 16) |
          ((uint32_t)buf[4] << 24);
    sec = (uint32_t)buf[5] |
          ((uint32_t)buf[6] << 8) |
          ((uint32_t)buf[7] << 16) |
          ((uint32_t)buf[8] << 24);

    if (sec > EEPROM_DELIVERED_MAX_SEC)
    {
        ULOG_WARNING("EEPROM: delivered total out of range (%lu s), ignoring",
                     (unsigned long)sec);
        return 0U;
    }

    *day_serial = day;
    *on_sec     = sec;
    return 1U;
}

HAL_StatusTypeDef EEPROM_WriteDelivered(uint32_t day_serial, uint32_t on_sec)
{
    uint8_t  buf[EEPROM_DELIVERED_LEN];
    uint8_t  verify[EEPROM_DELIVERED_LEN];
    uint16_t dev_addr;
    uint8_t  word_addr;
    uint32_t start_tick;
    HAL_StatusTypeDef status;

    if (on_sec > EEPROM_DELIVERED_MAX_SEC)
    {
        ULOG_ERROR("DELIVERED SAVE FAILED: %lu s out of range",
                   (unsigned long)on_sec);
        return HAL_ERROR;
    }
    if (eeprom_i2c == NULL)
    {
        ULOG_ERROR("DELIVERED SAVE FAILED: EEPROM not initialised");
        return HAL_ERROR;
    }

    buf[0] = EEPROM_DELIVERED_MAGIC;
    buf[1] = (uint8_t)(day_serial);
    buf[2] = (uint8_t)(day_serial >> 8);
    buf[3] = (uint8_t)(day_serial >> 16);
    buf[4] = (uint8_t)(day_serial >> 24);
    buf[5] = (uint8_t)(on_sec);
    buf[6] = (uint8_t)(on_sec >> 8);
    buf[7] = (uint8_t)(on_sec >> 16);
    buf[8] = (uint8_t)(on_sec >> 24);

    /* Checksum over the two fields (magic at [0], checksum at [9]). */
    {
        uint8_t sum = 0U;
        uint8_t i;

        for (i = 1U; i < (EEPROM_DELIVERED_LEN - 1U); i++)
        {
            sum = (uint8_t)(sum + buf[i]);
        }
        buf[EEPROM_DELIVERED_LEN - 1U] = sum;
    }

    dev_addr  = EEPROM_GetDeviceAddress(EEPROM_DELIVERED_ADDR);
    word_addr = EEPROM_GetWordAddress(EEPROM_DELIVERED_ADDR);

    EEPROM_AllowWrites();
    I2C3_Lock();
    status = HAL_I2C_Mem_Write(eeprom_i2c, dev_addr, word_addr,
                               I2C_MEMADD_SIZE_8BIT, buf, sizeof(buf), 100U);
    I2C3_Unlock();

    if (status != HAL_OK)
    {
        ULOG_ERROR("DELIVERED SAVE FAILED: write error %d", status);
        return status;
    }

    /* Wait out the internal write cycle before reading the record back. */
    start_tick = HAL_GetTick();
    I2C3_Lock();
    while (HAL_I2C_IsDeviceReady(eeprom_i2c, dev_addr, 1, 10) != HAL_OK)
    {
        if ((HAL_GetTick() - start_tick) >= 50U)
        {
            I2C3_Unlock();
            ULOG_ERROR("DELIVERED SAVE FAILED: EEPROM stayed busy");
            return HAL_TIMEOUT;
        }
    }

    status = HAL_I2C_Mem_Read(eeprom_i2c, dev_addr, word_addr,
                              I2C_MEMADD_SIZE_8BIT, verify, sizeof(verify), 100U);
    I2C3_Unlock();

    if ((status != HAL_OK) ||
        (memcmp(buf, verify, sizeof(buf)) != 0))
    {
        ULOG_ERROR("DELIVERED SAVE FAILED: verify mismatch");
        return HAL_ERROR;
    }

    /* ULOG_DEBUG("EEPROM: delivered %lu s saved for %lu",
               (unsigned long)on_sec, (unsigned long)day_serial); */
    return HAL_OK;
}

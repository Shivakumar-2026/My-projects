	/*
 * nv3030b.c
 *
 *  Created on: 16-Sept-2026
 *      Author: shiva
 */

#include "nv3030b.h"
#include "cmsis_os.h"

extern SPI_HandleTypeDef hspi3;

#define LCD_DC_PORT   GPIOC
#define LCD_DC_PIN    GPIO_PIN_11

/*
 * Reset.
 *
 * RST is PA15, driven by software. If the panel's RST pin is not separately
 * jumpered the pulse below simply does not reach the glass and the module
 * relies on its own pull-up / power-on reset instead.
 */
#define    LCD_RST_PORT  GPIOA
#define LCD_RST_PIN   GPIO_PIN_15

/*
 * CSX is ACTIVE LOW on the NV3030B: LOW selects the controller, HIGH
 * deselects it. Every transfer below is framed as LOW -> set D/C -> clock the
 * byte(s) -> HIGH, so one HAL_SPI_Transmit() is one complete transaction.
 *
 * The panel's CS-to-GND strap has been REMOVED and CS is now wired to PB8
 * (LCD_CS_Pin), with BL on PB9 (LCD_BL_Pin). That matches the bare-metal
 * controller project, so every byte is framed by a real CS edge here too -
 * the same framing that project relies on.
 *
 * BL is ACTIVE HIGH and is left OFF by NV3030_Init(). The caller wipes GRAM
 * with NV3030_Clear() and only then turns the backlight on; lighting it
 * earlier - or before the wipe - shows the controller's power-on RAM
 * contents as a band of coloured noise.
 *
 * These are spelled out locally (instead of using the CubeMX-generated
 * LCD_CS_GPIO_Port / LCD_BL_GPIO_Port names) so the driver keeps working even
 * if the pin labels get regenerated.
 */
#define LCD_CS_PORT   GPIOB
#define LCD_CS_PIN    GPIO_PIN_8
#define LCD_BL_PORT   GPIOB
#define LCD_BL_PIN    GPIO_PIN_9

#define LCD_CS_LOW()    HAL_GPIO_WritePin(LCD_CS_PORT, LCD_CS_PIN, GPIO_PIN_RESET)
#define LCD_CS_HIGH()   HAL_GPIO_WritePin(LCD_CS_PORT, LCD_CS_PIN, GPIO_PIN_SET)
/*
 * BL (PB9) is no longer used as an LCD backlight: that pin is now wired to
 * the ESP32 reset/enable input. The backlight writes are commented out so the
 * display driver never toggles PB9. PB9 is left at its idle LOW level (set in
 * MX_GPIO_Init) and is driven explicitly only by the ESP32 reset path.
 */
//#define LCD_BL_ON()     HAL_GPIO_WritePin(LCD_BL_PORT, LCD_BL_PIN, GPIO_PIN_SET)
//#define LCD_BL_OFF()    HAL_GPIO_WritePin(LCD_BL_PORT, LCD_BL_PIN, GPIO_PIN_RESET)

#define LCD_DC_COMMAND()  HAL_GPIO_WritePin(LCD_DC_PORT, LCD_DC_PIN, GPIO_PIN_RESET)
#define LCD_DC_DATA()     HAL_GPIO_WritePin(LCD_DC_PORT, LCD_DC_PIN, GPIO_PIN_SET)
#define LCD_RST_LOW()     HAL_GPIO_WritePin(LCD_RST_PORT, LCD_RST_PIN, GPIO_PIN_RESET)
#define LCD_RST_HIGH()    HAL_GPIO_WritePin(LCD_RST_PORT, LCD_RST_PIN, GPIO_PIN_SET)

/*
 * Blocking delay used inside the panel's reset / power-up sequence.
 *
 * The bare-metal project calls HAL_Delay() here, which is correct there
 * because the whole CPU is dedicated to the panel. In this project
 * NV3030_Init() runs inside DisplayTask, and HAL_Delay() busy-waits on the
 * TIM4 HAL tick - that stalls every other task for the ~200 ms the sequence
 * takes. osDelay() gives the same wall-clock delay while letting the
 * scheduler run; the panel only cares that the edges arrive at least this
 * far apart.
 */
#define LCD_DELAY_MS(ms)   osDelay(ms)

/*
 * 100 ms is generous for the largest single transfer (a 512-byte colour
 * block is ~1.4 ms at 3 MHz) but it must stay finite: an unbounded
 * HAL_MAX_DELAY inside a FreeRTOS task can hang the whole scheduler if the
 * bus wedges.
 */
#define SPI_TIMEOUT_MS  100U

/*
 * Backlight.
 *
 * BL is PB9 (LCD_BL_Pin) and is driven by NV3030_SetBacklight(). Note this is
 * on/off only - the NV3030B's F2h PWM command (ledpwm) only reaches the
 * on-die LED_PWM/LED_EN COG pads, so it cannot dim the panel's own backlight
 * from here. For dimming, drive PB9 from a timer PWM output.
 */

/*
 * Row offset between the logical drawing coordinate system and the
 * controller's GRAM. This is 0: logical y 0 maps onto GRAM row 0, which is
 * the top row of the glass on this module. Matches the Waveshare Arduino
 * driver, whose LCD_SetCursor() applies no offset at all.
 *
 * A non-zero value here (20 is the usual "copy from the Waveshare STM32
 * demo" mistake) shifts every drawing window down and leaves the GRAM rows
 * above it unwritten - they keep the panel's power-on contents and show up as
 * the coloured stripe band at the top of the glass. See NV3030_Y_OFFSET in
 * nv3030b.h.
 */
#define LCD_Y_OFFSET    NV3030_Y_OFFSET

/*
 * Bulk transfers: one HAL_SPI_Transmit() per block of pixels instead of one
 * per pixel. The old per-pixel path issued 57600 separate 2 byte transfers
 * for a full screen clear (~2 s) and 7 SPI transactions per drawn pixel,
 * so a screen took seconds to finish - the panel was visible mid-repaint
 * as a black band with untouched grey above and below it.
 */
#define LCD_BLOCK_PIXELS 256U

/* Cached HAL_SPI error bits and a counter of failed transfers. */
static volatile uint32_t lcd_spi_error;
static volatile uint32_t lcd_spi_error_count;

/*
 * Every SPI3 transfer must be serialised, because SPI3 is a shared bus and
 * other tasks (flash, sensors) may drive it too. The mutex is created in
 * main.c before the scheduler starts; it can be NULL only if the display is
 * initialised before osKernelInitialize(), which is not the case here.
 */
static void NV3030_Lock(void)
{
    if (SPI3_mtxHandle != NULL)
    {
        osMutexAcquire(SPI3_mtxHandle, osWaitForever);
    }
}

static void NV3030_Unlock(void)
{
    if (SPI3_mtxHandle != NULL)
    {
        osMutexRelease(SPI3_mtxHandle);
    }
}

/*
 * Single choke point for every byte that goes to the panel.
 *
 * CS is tied to ground and there is no MISO wire, so the panel cannot
 * acknowledge anything: a failed transfer used to be a completely silent
 * no-op and the only symptom was a blank screen. This records the HAL error
 * so Display_task can report it, and on failure forces SPI3 back to a known
 * state - a peripheral left with OVR/MODF set refuses to start the next
 * transfer, so one hiccup would otherwise kill the display for the rest of
 * the run.
 *
 * The bus mutex must already be held by the caller.
 */
static HAL_StatusTypeDef NV3030_Send(const uint8_t *data, uint16_t length)
{
    HAL_StatusTypeDef status;

    status = HAL_SPI_Transmit(&hspi3, (uint8_t *)data, length, SPI_TIMEOUT_MS);

    lcd_spi_error = HAL_SPI_GetError(&hspi3);

    if (status != HAL_OK)
    {
        lcd_spi_error_count++;

        /*
         * Unwedge the peripheral so the next transfer can start cleanly.
         * Only done on failure: __HAL_SPI_CLEAR_OVRFLAG reads DR, which is
         * harmless here (1LINE mode never sets RXNE) but is not free, and
         * doing it on every transfer would hide a genuinely stuck bus.
         */
        (void)HAL_SPI_Abort(&hspi3);
        __HAL_SPI_CLEAR_OVRFLAG(&hspi3);
    }

    return status;
}

uint32_t NV3030_GetBusClockHz(void)
{
    uint32_t pclk1 = HAL_RCC_GetPCLK1Freq();

    switch (hspi3.Init.BaudRatePrescaler)
    {
        case SPI_BAUDRATEPRESCALER_2:   return pclk1 / 2U;
        case SPI_BAUDRATEPRESCALER_4:   return pclk1 / 4U;
        case SPI_BAUDRATEPRESCALER_8:   return pclk1 / 8U;
        case SPI_BAUDRATEPRESCALER_16:  return pclk1 / 16U;
        case SPI_BAUDRATEPRESCALER_32:  return pclk1 / 32U;
        case SPI_BAUDRATEPRESCALER_64:  return pclk1 / 64U;
        case SPI_BAUDRATEPRESCALER_128: return pclk1 / 128U;
        case SPI_BAUDRATEPRESCALER_256: return pclk1 / 256U;
        default:                        return pclk1;
    }
}

uint32_t NV3030_GetLastSpiError(void)
{
    return lcd_spi_error;
}

uint32_t NV3030_GetErrorCount(void)
{
    return lcd_spi_error_count;
}

void NV3030_ClearErrors(void)
{
    lcd_spi_error = HAL_SPI_ERROR_NONE;
    lcd_spi_error_count = 0U;
}

static void NV3030_WriteCommand(uint8_t command)
{
    NV3030_Lock();
    LCD_CS_LOW();
    LCD_DC_COMMAND();
    (void)NV3030_Send(&command, 1U);
    LCD_CS_HIGH();
    NV3030_Unlock();
}

static void NV3030_WriteDataByte(uint8_t data)
{
    NV3030_Lock();
    LCD_CS_LOW();
    LCD_DC_DATA();
    (void)NV3030_Send(&data, 1U);
    LCD_CS_HIGH();
    NV3030_Unlock();
}

static void NV3030_WriteDataWord(uint16_t data)
{
    uint8_t bytes[2] = {
        (uint8_t)(data >> 8),
        (uint8_t)(data & 0xFFU)
    };
    NV3030_Lock();
    LCD_CS_LOW();
    LCD_DC_DATA();
    (void)NV3030_Send(bytes, 2U);
    LCD_CS_HIGH();
    NV3030_Unlock();
}

static void NV3030_Reset(void)
{
    /*
     * Byte-for-byte the same sequence as the bare-metal controller project
     * (NV3030_Reset() in its Core/Src/nv3030b.c):
     *
     *     LCD_CS_LOW();  HAL_Delay(20);
     *     LCD_RST_LOW(); HAL_Delay(20);
     *     LCD_RST_HIGH();HAL_Delay(120);
     *     LCD_CS_HIGH();
     *
     * The controller is held selected (CS low) across the whole pulse and left
     * deselected only once it has completed - matching LCD_Reset() in the
     * ESP32 reference too:
     *
     *     DEV_Digital_Write(DEV_CS_PIN,0);
     *     DEV_Delay_ms(20);
     *     DEV_Digital_Write(DEV_RST_PIN,0);
     *     ...
     *
     * The bare-metal project happens to call NV3030_Reset() twice from
     * NV3030_Init(). That is harmless but redundant, so it runs once here.
     */
    LCD_CS_LOW();

    LCD_DELAY_MS(20);

    LCD_RST_LOW();

    LCD_DELAY_MS(20);

    LCD_RST_HIGH();

    LCD_DELAY_MS(120);

    LCD_CS_HIGH();
}

/*
 * Address a window in logical (drawing) coordinates. The row shift into
 * GRAM is applied here and only here, so every drawing call - Clear
 * excepted, see below - gets the same mapping.
 *
 * The shift is NV3030_Y_OFFSET (0, see nv3030b.h): logical y maps to GRAM
 * row (y + offset). Because the glass sits at GRAM rows 0..279, an offset of
 * 0 puts logical y 0 on the top visible row. A larger offset would slide the
 * picture down over GRAM rows the clear did not touch - and those rows hold
 * the controller's power-on garbage, which is the stripe band at the top of
 * the display.
 *
 * The controller's GRAM is 320 rows. Writing past row 319 wraps the address
 * and corrupts the picture, so the bound below is not negotiable - it is a
 * compile-time check, not a comment, because the failure mode is silent: a
 * wrapped address does not error, it just draws the picture somewhere else on
 * the panel.
 */
#if (NV3030_Y_OFFSET + NV3030_HEIGHT) > NV3030_GRAM_HEIGHT
#error "NV3030_Y_OFFSET + NV3030_HEIGHT exceeds the NV3030B's 240x320 GRAM - the largest row would wrap and corrupt the picture"
#endif

static void NV3030_SetCursor(uint16_t xStart, uint16_t yStart, uint16_t xEnd, uint16_t yEnd)
{
    yStart = (uint16_t)(yStart + LCD_Y_OFFSET);
    yEnd   = (uint16_t)(yEnd   + LCD_Y_OFFSET);

    NV3030_WriteCommand(0x2A);
    NV3030_WriteDataByte((uint8_t)(xStart >> 8));
    NV3030_WriteDataByte((uint8_t)xStart);
    NV3030_WriteDataByte((uint8_t)(xEnd >> 8));
    NV3030_WriteDataByte((uint8_t)xEnd);

    NV3030_WriteCommand(0x2B);
    NV3030_WriteDataByte((uint8_t)(yStart >> 8));
    NV3030_WriteDataByte((uint8_t)yStart);
    NV3030_WriteDataByte((uint8_t)(yEnd >> 8));
    NV3030_WriteDataByte((uint8_t)yEnd);

    NV3030_WriteCommand(0x2C);
}

/*
 * Push pixel_count copies of `color` into the window that was just set.
 * The colour block is built after taking the bus mutex, so the shared
 * buffer can never be written by two callers at once.
 */
static void NV3030_StreamColor(uint16_t color, uint32_t pixel_count)
{
    static uint8_t block[LCD_BLOCK_PIXELS * 2U];
    uint8_t high = (uint8_t)(color >> 8);
    uint8_t low  = (uint8_t)(color & 0xFFU);
    uint32_t i;
    uint32_t sent = 0;

    if (pixel_count == 0U)
    {
        return;
    }

    NV3030_Lock();
    LCD_CS_LOW();
    LCD_DC_DATA();

    for (i = 0U; i < (uint32_t)(LCD_BLOCK_PIXELS * 2U); i += 2U)
    {
        block[i]     = high;
        block[i + 1U] = low;
    }

    while (pixel_count > 0U)
    {
        uint32_t chunk = (pixel_count > LCD_BLOCK_PIXELS) ? LCD_BLOCK_PIXELS : pixel_count;

        /*
         * Stop at the first failed block. This used to ignore the return
         * value and keep pushing into a wedged peripheral, so an aborted
         * transfer left the rest of the window untouched - and on a full
         * screen clear the untouched part of the GRAM is exactly what shows
         * on the glass as noise. Bailing out makes the error counter
         * meaningful and DisplayTask can then report it.
         */
        if (NV3030_Send(block, (uint16_t)(chunk * 2U)) != HAL_OK)
        {
            LCD_CS_HIGH();
            NV3030_Unlock();
            ULOG_ERROR("NV3030: colour stream aborted after %lu of %lu pixels "
                       "(SPI error 0x%08lX)",
                       (unsigned long)sent, (unsigned long)(sent + pixel_count),
                       (unsigned long)lcd_spi_error);
            return;
        }

        sent += chunk;
        pixel_count -= chunk;
    }

    LCD_CS_HIGH();
    NV3030_Unlock();
}

void NV3030_SetBacklight(uint8_t on)
{
    /*
     * BL (PB9) is now used for the ESP32 reset/enable line, not the panel
     * backlight, so this function no longer drives the pin. It is kept as a
     * no-op so existing callers still compile. PB9 stays LOW (idle) here; only
     * the ESP32 reset path is allowed to change it.
     */
    (void)on;
    //if (on)
    //{
    //    LCD_BL_ON();
    //}
    //else
    //{
    //    LCD_BL_OFF();
    //}
}

void NV3030_Init(void)
{
    /* Keep display inactive during initialization */
    LCD_CS_HIGH();
    LCD_DC_DATA();
    LCD_RST_HIGH();
    /* LCD_BL_OFF(); - PB9 is the ESP32 reset line now, not the backlight */

    /* Hardware reset */
    NV3030_Reset();
    HAL_Delay(120);

    /* Software reset */
    NV3030_WriteCommand(0x01);
    HAL_Delay(150);

    /* Sleep out */
    NV3030_WriteCommand(0x11);
    HAL_Delay(120);

    /* Memory access control */
    NV3030_WriteCommand(0x36);
    NV3030_WriteDataByte(0x08);

    /* RGB565 color format */
    NV3030_WriteCommand(0x3A);
    NV3030_WriteDataByte(0x55);

    /* Porch control */
    NV3030_WriteCommand(0xB2);
    NV3030_WriteDataByte(0x0C);
    NV3030_WriteDataByte(0x0C);
    NV3030_WriteDataByte(0x00);
    NV3030_WriteDataByte(0x33);
    NV3030_WriteDataByte(0x33);

    /* Gate control */
    NV3030_WriteCommand(0xB7);
    NV3030_WriteDataByte(0x35);

    /* VCOM setting */
    NV3030_WriteCommand(0xBB);
    NV3030_WriteDataByte(0x28);

    /* LCM control */
    NV3030_WriteCommand(0xC0);
    NV3030_WriteDataByte(0x0C);

    /* VDV and VRH enable */
    NV3030_WriteCommand(0xC2);
    NV3030_WriteDataByte(0x01);
    NV3030_WriteDataByte(0xFF);

    /* VRH setting */
    NV3030_WriteCommand(0xC3);
    NV3030_WriteDataByte(0x10);

    /* VDV setting */
    NV3030_WriteCommand(0xC4);
    NV3030_WriteDataByte(0x20);

    /* Frame rate control */
    NV3030_WriteCommand(0xC6);
    NV3030_WriteDataByte(0x0F);

    /* Power control */
    NV3030_WriteCommand(0xD0);
    NV3030_WriteDataByte(0xA4);
    NV3030_WriteDataByte(0xA1);

    /* Positive gamma correction */
    NV3030_WriteCommand(0xE0);

    NV3030_WriteDataByte(0xD0);
    NV3030_WriteDataByte(0x00);
    NV3030_WriteDataByte(0x02);
    NV3030_WriteDataByte(0x07);
    NV3030_WriteDataByte(0x0A);
    NV3030_WriteDataByte(0x28);
    NV3030_WriteDataByte(0x32);
    NV3030_WriteDataByte(0x44);
    NV3030_WriteDataByte(0x42);
    NV3030_WriteDataByte(0x06);
    NV3030_WriteDataByte(0x0E);
    NV3030_WriteDataByte(0x12);
    NV3030_WriteDataByte(0x14);
    NV3030_WriteDataByte(0x17);

    /* Negative gamma correction */
    NV3030_WriteCommand(0xE1);

    NV3030_WriteDataByte(0xD0);
    NV3030_WriteDataByte(0x00);
    NV3030_WriteDataByte(0x02);
    NV3030_WriteDataByte(0x07);
    NV3030_WriteDataByte(0x0A);
    NV3030_WriteDataByte(0x28);
    NV3030_WriteDataByte(0x31);
    NV3030_WriteDataByte(0x54);
    NV3030_WriteDataByte(0x47);
    NV3030_WriteDataByte(0x0E);
    NV3030_WriteDataByte(0x1C);
    NV3030_WriteDataByte(0x17);
    NV3030_WriteDataByte(0x1B);
    NV3030_WriteDataByte(0x1E);

    /* Display inversion ON */
    NV3030_WriteCommand(0x21);

    /* Normal display mode */
    NV3030_WriteCommand(0x13);
    HAL_Delay(10);

    /* Display ON */
    NV3030_WriteCommand(0x29);
    HAL_Delay(50);

    /* Backlight remains OFF until GRAM is cleared */
}
//void NV3030Init(void)
//{
//    /*
//     * Idle levels first: CS deselected, D/C in command mode, RST released and
//     * the backlight dark - the same prologue the bare-metal project uses.
//     *
//     * The backlight stays off for the whole sequence and after it: GRAM is
//     * still random until the caller wipes it. See the note at the end of this
//     * function.
//     */
//    LCD_CS_HIGH();
//    LCD_DC_DATA();
//    LCD_RST_HIGH();
//    LCD_BL_OFF();
//
//    NV3030Reset();
//
//    /*
//     * Register sequence, byte for byte, from the Waveshare ESP32 example in
//     * Arduino\LCD_1in83\LCD_Driver.cpp (LCD_Init) - the project confirmed
//     * producing an image on THIS module. Verified line by line: all 33
//     * commands appear in the same order with identical parameters, including
//     * the two 0xFD private-access pairs and the 120 ms / 50 ms waits at the
//     * end. SPI is Mode 0 / MSB-first there too, which is what main.c sets up.
//     *
//     * The values in this block used to be annotated "Fixed: ..." and differed
//     * from that working example in 0x36, 0x67, 0x68, 0xE0, 0xE1, 0xE2, 0xE3,
//     * 0xE4, 0xE5 and 0xF6. 0x36 (output orientation) and 0x68/0xF6 (output
//     * and panel-drive control) are not colour tuning - a wrong value there
//     * gives a black or sheared panel, which is exactly the symptom. Do not
//     * re-tune these without a scope or a known-good image to compare against.
//     */
//    /* --- NV3030B power supply / driver strength (0xFD..0x68) ---------- */
//    NV3030WriteCommand(0x36); NV3030WriteDataByte(0x00);  /* normal portrait */
//    NV3030WriteCommand(0xFD); NV3030WriteDataByte(0x06); NV3030WriteDataByte(0x08);
//    NV3030WriteCommand(0x61); NV3030WriteDataByte(0x07); NV3030WriteDataByte(0x04);
//    NV3030WriteCommand(0x62); NV3030WriteDataByte(0x00); NV3030WriteDataByte(0x44); NV3030WriteDataByte(0x45);
//    NV3030WriteCommand(0x63); NV3030WriteDataByte(0x41); NV3030WriteDataByte(0x07); NV3030WriteDataByte(0x12); NV3030WriteDataByte(0x12);
//    NV3030WriteCommand(0x64); NV3030WriteDataByte(0x37);
//    NV3030WriteCommand(0x65); NV3030WriteDataByte(0x09); NV3030WriteDataByte(0x10); NV3030WriteDataByte(0x21);
//    NV3030WriteCommand(0x66); NV3030WriteDataByte(0x09); NV3030WriteDataByte(0x10); NV3030WriteDataByte(0x21);
//    NV3030WriteCommand(0x67); NV3030WriteDataByte(0x21); NV3030WriteDataByte(0x40);
//    NV3030WriteCommand(0x68); NV3030WriteDataByte(0x90); NV3030WriteDataByte(0x4C); NV3030WriteDataByte(0x50); NV3030WriteDataByte(0x70);
//
//    /* --- Gate / frame-rate control (0xB1, 0xB4..0xB6, 0xDF) ---------- */
//    NV3030WriteCommand(0xB1); NV3030WriteDataByte(0x0F); NV3030WriteDataByte(0x02); NV3030WriteDataByte(0x01);
//    NV3030WriteCommand(0xB4); NV3030WriteDataByte(0x01);
//    NV3030WriteCommand(0xB5); NV3030WriteDataByte(0x02); NV3030WriteDataByte(0x02); NV3030WriteDataByte(0x0A); NV3030WriteDataByte(0x14);
//    NV3030WriteCommand(0xB6); NV3030WriteDataByte(0x04); NV3030-WriteDataByte(0x01); NV3030_WriteDataByte(0x9F); NV3030_WriteDataByte(0x00); NV3030_WriteDataByte(0x02);
//    NV3030_WriteCommand(0xDF); NV3030_WriteDataByte(0x11);
//
//    /* --- Gamma correction (0xE0..0xE8) ------------------------------- */
//    NV3030_WriteCommand(0xE2); NV3030_WriteDataByte(0x03); NV3030_WriteDataByte(0x00); NV3030_WriteDataByte(0x00); NV3030_WriteDataByte(0x30); NV3030_WriteDataByte(0x33); NV3030_WriteDataByte(0x3F);
//    NV3030_WriteCommand(0xE5); NV3030_WriteDataByte(0x3F); NV3030_WriteDataByte(0x33); NV3030_WriteDataByte(0x30); NV3030_WriteDataByte(0x00); NV3030_WriteDataByte(0x00); NV3030_WriteDataByte(0x03);
//    NV3030_WriteCommand(0xE1); NV3030_WriteDataByte(0x05); NV3030_WriteDataByte(0x67);
//    NV3030_WriteCommand(0xE4); NV3030_WriteDataByte(0x67); NV3030_WriteDataByte(0x06);
//    NV3030_WriteCommand(0xE0); NV3030_WriteDataByte(0x05); NV3030_WriteDataByte(0x06); NV3030_WriteDataByte(0x0A); NV3030_WriteDataByte(0x0C); NV3030_WriteDataByte(0x0B); NV3030_WriteDataByte(0x0B); NV3030_WriteDataByte(0x13); NV3030_WriteDataByte(0x19);
//    NV3030_WriteCommand(0xE3); NV3030_WriteDataByte(0x18); NV3030_WriteDataByte(0x13); NV3030_WriteDataByte(0x0D); NV3030_WriteDataByte(0x09); NV3030_WriteDataByte(0x0B); NV3030_WriteDataByte(0x0B); NV3030_WriteDataByte(0x05); NV3030_WriteDataByte(0x06);
//    NV3030_WriteCommand(0xE6); NV3030_WriteDataByte(0x00); NV3030_WriteDataByte(0xFF);
//    NV3030_WriteCommand(0xE7); NV3030_WriteDataByte(0x01); NV3030_WriteDataByte(0x04); NV3030_WriteDataByte(0x03); NV3030_WriteDataByte(0x03); NV3030_WriteDataByte(0x00); NV3030_WriteDataByte(0x12);
//    NV3030_WriteCommand(0xE8); NV3030_WriteDataByte(0x00); NV3030_WriteDataByte(0x70); NV3030_WriteDataByte(0x00);
//
//    /* --- Remaining power/sleep control (0xEC, 0xF1, 0xF6, 0xFD) ------ */
//    NV3030_WriteCommand(0xEC); NV3030_WriteDataByte(0x52);
//    NV3030_WriteCommand(0xF1); NV3030_WriteDataByte(0x01); NV3030_WriteDataByte(0x01); NV3030_WriteDataByte(0x02);
//    NV3030_WriteCommand(0xF6); NV3030_WriteDataByte(0x01); NV3030_WriteDataByte(0x30); NV3030_WriteDataByte(0x00); NV3030_WriteDataByte(0x00);
//    NV3030_WriteCommand(0xFD); NV3030_WriteDataByte(0xFA); NV3030_WriteDataByte(0xFC);
//
//    /* --- Addressing / format ----------------------------------------- */
//    NV3030_WriteCommand(0x3A); NV3030_WriteDataByte(0x55);  /* 16-bit RGB565 */
//    NV3030_WriteCommand(0x35); NV3030_WriteDataByte(0x00);  /* TE off */
//    NV3030_WriteCommand(0x21);                               /* inversion off */
//
//    /*
//     * Out of sleep, display on.
//     *
//     * These two waits are datasheet requirements, not politeness: 0x11 needs
//     * 120 ms before the panel will accept commands again, and 0x29 needs a
//     * further 50 ms of settling before the first pixel write lands. The old
//     * code waited 10 ms after 0x29, so the very first NV3030_Clear() was
//     * pushed into a controller that had not finished powering up its
//     * charge-pump - the panel stays black even though every byte was correct.
//     */
//    NV3030_WriteCommand(0x11); LCD_DELAY_MS(120);
//    NV3030_WriteCommand(0x29); LCD_DELAY_MS(50);
//
//    /*
//     * The backlight is deliberately left OFF here. The caller wipes the whole
//     * GRAM and only then calls NV3030_SetBacklight(1), so the glass is never
//     * lit over the controller's power-on RAM contents (which is what a burst
//     * of coloured noise at boot looks like).
//     */
//}

/*
 * Address a window in raw controller coordinates. Unlike NV3030_SetCursor()
 * this does NOT apply NV3030_Y_OFFSET: the clear has to be able to touch
 * rows outside the logical drawing area.
 */
static void NV3030_SetRawWindow(uint16_t xStart, uint16_t yStart,
                                uint16_t xEnd, uint16_t yEnd)
{
    NV3030_WriteCommand(0x2A);
    NV3030_WriteDataByte((uint8_t)(xStart >> 8));
    NV3030_WriteDataByte((uint8_t)xStart);
    NV3030_WriteDataByte((uint8_t)(xEnd >> 8));
    NV3030_WriteDataByte((uint8_t)xEnd);

    NV3030_WriteCommand(0x2B);
    NV3030_WriteDataByte((uint8_t)(yStart >> 8));
    NV3030_WriteDataByte((uint8_t)yStart);
    NV3030_WriteDataByte((uint8_t)(yEnd >> 8));
    NV3030_WriteDataByte((uint8_t)yEnd);

    NV3030_WriteCommand(0x2C);
}

void NV3030_Clear(uint16_t color)
{
    /*
     * Clear in two passes, both ending inside the page range every
     * known-good driver uses:
     *
     *   1. GRAM rows 0..279 - the exact window the working Arduino driver
     *      clears (LCD_SetCursor(0, 0, 239, 279)).
     *   2. GRAM rows 280..319 - the 40 rows the controller has but a
     *      240x280 glass does not show.
     *
     * This still wipes the WHOLE 240 x 320 GRAM, so no offset or layout
     * change can expose power-on contents at either edge of the glass. It
     * just no longer does it through a single 0x2B window ending at 319:
     * that is legal on paper (the datasheet's page limit is 0x13F) but
     * neither the Arduino driver nor either Waveshare demo ever ends a
     * window above 299, and the band this is fixing only survived because
     * the top rows were never written at all.
     *
     * Pass 1 is deliberately byte-for-byte the Arduino clear. If the
     * controller does clamp or reject an end address at the very top of
     * its range, the visible rows are now cleared by the same command
     * sequence that is known to work on this panel.
     */
    uint32_t visible = (uint32_t)NV3030_WIDTH * NV3030_HEIGHT;
    uint32_t tail    = (uint32_t)NV3030_WIDTH *
                       (NV3030_GRAM_HEIGHT - NV3030_HEIGHT);

    NV3030_SetRawWindow(0U, 0U,
                        (uint16_t)(NV3030_WIDTH - 1U),
                        (uint16_t)(NV3030_HEIGHT - 1U));
    NV3030_StreamColor(color, visible);

    if (tail > 0U)
    {
        NV3030_SetRawWindow(0U, (uint16_t)NV3030_HEIGHT,
                            (uint16_t)(NV3030_WIDTH - 1U),
                            (uint16_t)(NV3030_GRAM_HEIGHT - 1U));
        NV3030_StreamColor(color, tail);
    }
}

void NV3030_DrawPixel(uint16_t x, uint16_t y, uint16_t color)
{
    if (x >= NV3030_WIDTH || y >= NV3030_HEIGHT) return;
    NV3030_SetCursor(x, y, x, y);
    NV3030_WriteDataWord(color);
}

void NV3030_FillRectangle(uint16_t x, uint16_t y, uint16_t width, uint16_t height, uint16_t color)
{
    if (!width || !height || x >= NV3030_WIDTH || y >= NV3030_HEIGHT) return;
    if ((uint32_t)x + width > NV3030_WIDTH) width = NV3030_WIDTH - x;
    if ((uint32_t)y + height > NV3030_HEIGHT) height = NV3030_HEIGHT - y;
    NV3030_SetCursor(x, y, x + width - 1U, y + height - 1U);
    NV3030_StreamColor(color, (uint32_t)width * height);
}

void NV3030_DrawChar(uint16_t x, uint16_t y, char character, const sFONT *font, uint16_t foreground, uint16_t background)
{
    /* One SPI transfer per glyph row instead of one per pixel: setting the
     * window once and streaming the whole glyph is ~50x faster, which is
     * what makes a screen redraw finish in tens of milliseconds. */
    uint8_t row_buf[2U * 32U];
    uint16_t bytesPerRow, row, column, width, height;
    uint32_t base;

    if (!font || !font->table) return;
    if (character < 32 || character > 126) character = '?';
    if (font->Width > 32U) return;

    if (x >= NV3030_WIDTH || y >= NV3030_HEIGHT) return;

    width  = font->Width;
    height = font->Height;
    if ((uint32_t)x + width > NV3030_WIDTH)  width  = NV3030_WIDTH - x;
    if ((uint32_t)y + height > NV3030_HEIGHT) height = NV3030_HEIGHT - y;
    if (width == 0U || height == 0U) return;

    bytesPerRow = (uint8_t)((font->Width + 7U) / 8U);
    base = (uint32_t)(character - 32) * font->Height * bytesPerRow;

    NV3030_SetCursor(x, y, (uint16_t)(x + width - 1U), (uint16_t)(y + height - 1U));

    NV3030_Lock();
    LCD_CS_LOW();
    LCD_DC_DATA();

    for (row = 0U; row < height; row++) {
        for (column = 0U; column < width; column++) {
            uint32_t index = base + (uint32_t)row * bytesPerRow + column / 8U;
            uint8_t mask = (uint8_t)(0x80U >> (column % 8U));
            uint16_t color = (font->table[index] & mask) ? foreground : background;

            row_buf[(uint32_t)column * 2U]      = (uint8_t)(color >> 8);
            row_buf[(uint32_t)column * 2U + 1U] = (uint8_t)(color & 0xFFU);
        }
        (void)NV3030_Send(row_buf, (uint16_t)(width * 2U));
    }

    LCD_CS_HIGH();
    NV3030_Unlock();
}

void NV3030_DrawString(uint16_t x, uint16_t y, const char *text, const sFONT *font, uint16_t foreground, uint16_t background)
{
    uint16_t cx = x, cy = y;
    if (!text || !font) return;
    while (*text) {
        if (*text == '\n') { cx = x; cy += font->Height; }
        else {
            if (cx + font->Width > NV3030_WIDTH) { cx = x; cy += font->Height; }
            if (cy + font->Height > NV3030_HEIGHT) return;
            NV3030_DrawChar(cx, cy, *text, font, foreground, background);
            cx += font->Width;
        }
        text++;
    }
}

void NV3030_DrawCharScaled(uint16_t x, uint16_t y, char character, const sFONT *font,
                           uint16_t dst_w, uint16_t dst_h, uint8_t bold,
                           uint16_t foreground, uint16_t background)
{
    /* Nearest-neighbour resample of the font's native bitmap into a dst_w x
     * dst_h cell. One SPI transfer per destination row, same trick as
     * NV3030_DrawChar(). */
    static uint8_t row_buf[2U * NV3030_MAX_SCALED_WIDTH];
    uint8_t bits[(NV3030_MAX_SCALED_WIDTH + 7U) / 8U];
    uint16_t bytesPerRow, row, column, width, height;
    uint32_t base;

    if (!font || !font->table) return;
    if (character < 32 || character > 126) character = '?';
    if ((dst_w == 0U) || (dst_h == 0U)) return;
    if (dst_w > NV3030_MAX_SCALED_WIDTH) return;

    if (x >= NV3030_WIDTH || y >= NV3030_HEIGHT) return;

    width  = dst_w;
    height = dst_h;
    if ((uint32_t)x + width > NV3030_WIDTH)  width  = NV3030_WIDTH - x;
    if ((uint32_t)y + height > NV3030_HEIGHT) height = NV3030_HEIGHT - y;
    if (width == 0U || height == 0U) return;

    bytesPerRow = (uint8_t)((font->Width + 7U) / 8U);
    base = (uint32_t)(character - 32) * font->Height * bytesPerRow;

    NV3030_SetCursor(x, y, (uint16_t)(x + width - 1U), (uint16_t)(y + height - 1U));

    NV3030_Lock();
    LCD_CS_LOW();
    LCD_DC_DATA();

    for (row = 0U; row < height; row++) {
        /* Map the destination row back into the source bitmap. dst_h is the
         * denominator, not height: height may have been clamped at the edge. */
        uint16_t src_row = (uint16_t)(((uint32_t)row * font->Height) / dst_h);
        const uint8_t *src = &font->table[base + (uint32_t)src_row * bytesPerRow];

        for (column = 0U; column < (uint16_t)sizeof(bits); column++) {
            bits[column] = 0U;
        }

        /* Rasterise the scaled row into a 1-bit mask first. Bold is a
         * horizontal smear, which is easiest to do on the mask. */
        for (column = 0U; column < width; column++) {
            uint16_t src_col = (uint16_t)(((uint32_t)column * font->Width) / dst_w);
            if (src[src_col / 8U] & (uint8_t)(0x80U >> (src_col % 8U))) {
                bits[column / 8U] |= (uint8_t)(0x80U >> (column % 8U));
            }
        }

        if (bold != 0U) {
            /* One pass per extra pixel. Each pass runs right to left so the
             * smear cannot feed itself; running it twice therefore adds two
             * clean pixels instead of doubling the first one. This thickens
             * vertical strokes; horizontal strokes are already thick enough
             * that smearing them would just muddy the glyph. */
            uint8_t pass;
            for (pass = 0U; pass < bold; pass++) {
                for (column = width; column > 1U; column--) {
                    uint16_t c = (uint16_t)(column - 1U);
                    if (bits[(c - 1U) / 8U] & (uint8_t)(0x80U >> ((c - 1U) % 8U))) {
                        bits[c / 8U] |= (uint8_t)(0x80U >> (c % 8U));
                    }
                }
            }
        }

        for (column = 0U; column < width; column++) {
            uint16_t color = (bits[column / 8U] & (uint8_t)(0x80U >> (column % 8U)))
                                 ? foreground : background;

            row_buf[(uint32_t)column * 2U]      = (uint8_t)(color >> 8);
            row_buf[(uint32_t)column * 2U + 1U] = (uint8_t)(color & 0xFFU);
        }
        (void)NV3030_Send(row_buf, (uint16_t)(width * 2U));
    }

    LCD_CS_HIGH();
    NV3030_Unlock();
}

void NV3030_DrawStringScaled(uint16_t x, uint16_t y, const char *text, const sFONT *font,
                             uint16_t dst_w, uint16_t dst_h, uint8_t bold,
                             uint16_t foreground, uint16_t background)
{
    uint16_t cx = x, cy = y;
    if (!text || !font) return;
    while (*text) {
        if (*text == '\n') { cx = x; cy += dst_h; }
        else {
            if (cx + dst_w > NV3030_WIDTH) { cx = x; cy += dst_h; }
            if ((uint32_t)cy + dst_h > NV3030_HEIGHT) return;
            NV3030_DrawCharScaled(cx, cy, *text, font, dst_w, dst_h, bold,
                                  foreground, background);
            cx += dst_w;
        }
        text++;
    }
}

void NV3030_DrawImage(uint16_t x,
                      uint16_t y,
                      uint16_t width,
                      uint16_t height,
                      const uint16_t *image)
{
    /* Sized after the mutex is taken, so two callers can never share it. */
    static uint8_t block[LCD_BLOCK_PIXELS * 2U];
    uint32_t pixel_count;

    if ((image == NULL) || (width == 0U) || (height == 0U))
    {
        return;
    }

    if ((x >= NV3030_WIDTH) || (y >= NV3030_HEIGHT))
    {
        return;
    }

    if ((x + width) > NV3030_WIDTH)
    {
        width = NV3030_WIDTH - x;
    }

    if ((y + height) > NV3030_HEIGHT)
    {
        height = NV3030_HEIGHT - y;
    }

    NV3030_SetCursor(
        x,
        y,
        x + width - 1,
        y + height - 1
    );

    NV3030_Lock();
    LCD_CS_LOW();
    LCD_DC_DATA();

    pixel_count = (uint32_t)width * height;

    /*
     * Batched instead of one 2-byte transfer per pixel. Same window, same
     * bytes on the wire, but a 240x280 bitmap now costs ~220 SPI
     * transactions rather than 67200, so it finishes in tens of
     * milliseconds instead of seconds.
     */
    for (uint32_t i = 0U; i < pixel_count; )
    {
        uint32_t remaining = pixel_count - i;
        uint32_t chunk     = (remaining > LCD_BLOCK_PIXELS) ? LCD_BLOCK_PIXELS : remaining;
        uint16_t bytes     = (uint16_t)(chunk * 2U);

        for (uint32_t b = 0U; b < chunk; b++)
        {
            block[b * 2U]      = (uint8_t)(image[i + b] >> 8);
            block[(b * 2U) + 1U] = (uint8_t)(image[i + b] & 0xFFU);
        }

        (void)NV3030_Send(block, bytes);
        i += chunk;
    }

    LCD_CS_HIGH();
    NV3030_Unlock();
}
//trying to increase the scale of each characters and text to the maximum resolution
/* =========================================================
 * Draw one character with an integer scale factor.
 *
 * scale = 1 : Original font size
 * scale = 2 : Double size
 * scale = 3 : Triple size
 * scale = 4 : Four times the size
 * ========================================================= */
void NV3030_DrawCharScale(uint16_t x,
                          uint16_t y,
                          char character,
                          const sFONT *font,
                          uint8_t scale,
                          uint16_t foreground,
                          uint16_t background)
{
    uint32_t dst_w;
    uint32_t dst_h;

    if ((font == NULL) ||
        (font->table == NULL) ||
        (scale == 0U))
    {
        return;
    }

    /* Calculate scaled character dimensions */
    dst_w = (uint32_t)font->Width * scale;
    dst_h = (uint32_t)font->Height * scale;

    /* Check supported width and display height */
    if ((dst_w == 0U) ||
        (dst_h == 0U) ||
        (dst_w > NV3030_MAX_SCALED_WIDTH) ||
        (dst_h > NV3030_HEIGHT))
    {
        return;
    }

    /* Reuse the existing scaled character renderer */
    NV3030_DrawCharScaled(x,
                          y,
                          character,
                          font,
                          (uint16_t)dst_w,
                          (uint16_t)dst_h,
                          0U,
                          foreground,
                          background);
}


/* =========================================================
 * Draw a string with an integer scale factor.
 *
 * scale = 1 : Original font size
 * scale = 2 : Double size
 * scale = 3 : Triple size
 *
 * Uses the existing scaled-string renderer for wrapping
 * and character drawing.
 * ========================================================= */
void NV3030_DrawStringScale(uint16_t x,
                            uint16_t y,
                            const char *text,
                            const sFONT *font,
                            uint8_t scale,
                            uint16_t foreground,
                            uint16_t background)
{
    uint32_t dst_w;
    uint32_t dst_h;

    if ((text == NULL) ||
        (font == NULL) ||
        (font->table == NULL) ||
        (scale == 0U))
    {
        return;
    }

    /* Calculate scaled character-cell dimensions */
    dst_w = (uint32_t)font->Width * scale;
    dst_h = (uint32_t)font->Height * scale;

    if ((dst_w == 0U) ||
        (dst_h == 0U) ||
        (dst_w > NV3030_MAX_SCALED_WIDTH) ||
        (dst_h > NV3030_HEIGHT))
    {
        return;
    }

    /* Draw the complete string at the requested size */
    NV3030_DrawStringScaled(x,
                            y,
                            text,
                            font,
                            (uint16_t)dst_w,
                            (uint16_t)dst_h,
                            0U,
                            foreground,
                            background);
}


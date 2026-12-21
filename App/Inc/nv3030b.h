/*
 * nv3030b.h
 *
 *  Created on: 16-Sept-2026
 *      Author: shiva
 */

#ifndef INC_NV3030B_H_
#define INC_NV3030B_H_

#include "main.h"
#include "cmsis_os.h"
#include "Fonts.h"
#include "ulog.h"
#include <stdint.h>

/*
 * NV3030B, 1.83", 240 x 280.
 *
 * The NV3030B is a 240 x 320 controller, but the glass on this 1.83" module
 * only wires 280 of those rows (Waveshare Rev1 = NV3030B, 240 x 280; the
 * Rev2 module uses an ST7789P and is 284). 280 is also the height the
 * verified Waveshare Arduino driver for this module uses:
 *
 *     C:\Users\shiva\OneDrive\Documents\Arduino\LCD_1in83\LCD_Driver.h
 *     #define LCD_WIDTH   240
 *     #define LCD_HEIGHT  280
 */
#define NV3030_WIDTH   240U
#define NV3030_HEIGHT  280U

/*
 * Row offset between the logical drawing coordinate system and GRAM:
 * logical y maps to GRAM row (y + offset).
 *
 * THIS MUST STAY 0. The Waveshare STM32 demo adds 20 to every 0x2B address;
 * on this panel that pushes the picture 20 rows down and leaves GRAM rows
 * 0..19 - the top 20 rows of the glass - never written. They keep the
 * controller's power-on contents, which is exactly the band of coloured
 * vertical stripes seen at the top of the display. The Waveshare Arduino
 * driver removes that "+20" for this reason, and its LCD_SetCursor() is
 * literally "Ystart = Ystart; Yend = Yend;".
 *
 * If the picture ever needs to sit lower, move the layout rows in
 * Display_task.c. Do not re-introduce an offset here: the offset only moves
 * the drawing window, it does not initialise the rows left above it.
 */
#define NV3030_Y_OFFSET   40U

/*
 * Full GRAM height of the NV3030B controller (a property of the IC, not of
 * the glass). NV3030_Clear() wipes all 320 rows, not just the 280 the glass
 * shows, so no row the glass can ever display is left holding power-on
 * garbage - whatever NV3030_Y_OFFSET happens to be.
 */
#define NV3030_GRAM_HEIGHT  320U

/*
 * The display draws a black background with light text, which is the normal
 * relationship for these RGB565 primaries: a saturated colour is a good
 * foreground when the background is the dark end of the scale.
 *
 * Measured contrast against the black background (WCAG relative luminance):
 *
 *     WHITE  21.0:1     YELLOW 19.6:1    CYAN  16.7:1     GREEN 15.3:1
 *     RED     5.3:1     BLUE   2.4:1  <- too dark to read
 *
 * So the UI uses WHITE for primary text, CYAN for secondary, YELLOW for
 * hints and cautions, GREEN for a healthy state and RED for an alarm. BLUE is
 * defined for completeness but is not used as a foreground here - at 2.4:1 it
 * all but disappears.
 */
#define NV3030_BLACK     0x0000U   /* the background                        */
#define NV3030_WHITE     0xFFFFU   /* primary text, 21:1                    */
#define NV3030_CYAN      0x07FFU   /* secondary text, 16.7:1                */
#define NV3030_YELLOW    0xFFE0U   /* hints and cautions, 19.6:1            */
#define NV3030_GREEN     0x07E0U   /* healthy / connected, 15.3:1           */
#define NV3030_RED       0xF800U   /* alarm / not connected, 5.3:1          */

/* Unused as a foreground on this panel - see above. */
#define NV3030_BLUE      0x001FU
#define NV3030_MAGENTA   0xF81FU

/* SPI bus mutex (created in main.c) */
extern osMutexId_t SPI3_mtxHandle;

/* Actual SCK frequency in Hz, derived from APB1 and the prescaler. */
uint32_t NV3030_GetBusClockHz(void);

/* HAL_SPI error bits from the most recent transfer (HAL_SPI_ERROR_*, or
 * HAL_SPI_ERROR_NONE). With CS tied to ground and no MISO wire there is no
 * read path, so this is the only evidence available that the bus is broken. */
uint32_t NV3030_GetLastSpiError(void);

/* Number of transfers that timed out or errored since boot. */
uint32_t NV3030_GetErrorCount(void);

/* Clears the cached HAL_SPI error bits and the error counter. */
void NV3030_ClearErrors(void);

void NV3030_Init(void);

/* Backlight control. BL is PB9 (LCD_BL_Pin), active HIGH, on/off only.
 *
 * NV3030_Init() leaves the backlight OFF: GRAM still holds the controller's
 * power-on contents at that point. Wipe the panel with NV3030_Clear() first,
 * then call NV3030_SetBacklight(1) - that is the order DisplayTask uses, and
 * it keeps the coloured noise off the glass at boot. */
void NV3030_SetBacklight(uint8_t on);
void NV3030_Clear(uint16_t color);
void NV3030_DrawPixel(uint16_t x, uint16_t y, uint16_t color);
void NV3030_FillRectangle(uint16_t x, uint16_t y, uint16_t width, uint16_t height, uint16_t color);
void NV3030_DrawChar(uint16_t x, uint16_t y, char character, const sFONT *font, uint16_t foreground, uint16_t background);
void NV3030_DrawString(uint16_t x, uint16_t y, const char *text, const sFONT *font, uint16_t foreground, uint16_t background);

/*
 * Arbitrary-size text.
 *
 * Renders each glyph into a dst_w x dst_h cell by nearest-neighbour sampling
 * of the font's native bitmap, so the UI can be bigger than the largest font
 * table in flash without carrying a second table. 1:1 (dst_w == font->Width,
 * dst_h == font->Height) with bold == 0 reproduces NV3030_DrawChar() exactly.
 *
 * dst_w is capped by NV3030_MAX_SCALED_WIDTH, which is the size of the static
 * row buffer. The functions are otherwise unbounded in dst_h.
 *
 * bold is how many destination pixels are added to the right of every stroke:
 * 0 = off, 1 = normal bold, 2 = heavy. The font tables in flash are
 * single-weight, so this is how bold text is produced without a second table
 * per size. The extra pixels are clipped at the glyph's own cell edge, which
 * is where a monospaced font's side bearing sits anyway.
 */
#define NV3030_MAX_SCALED_WIDTH  72U

void NV3030_DrawCharScaled(uint16_t x, uint16_t y, char character, const sFONT *font,
                           uint16_t dst_w, uint16_t dst_h, uint8_t bold,
                           uint16_t foreground, uint16_t background);
void NV3030_DrawStringScaled(uint16_t x, uint16_t y, const char *text, const sFONT *font,
                             uint16_t dst_w, uint16_t dst_h, uint8_t bold,
                             uint16_t foreground, uint16_t background);
void NV3030_DrawCharScale(uint16_t x,
                          uint16_t y,
                          char character,
                          const sFONT *font,
                          uint8_t scale,
                          uint16_t foreground,
                          uint16_t background);

void NV3030_DrawStringScale(uint16_t x,
                            uint16_t y,
                            const char *text,
                            const sFONT *font,
                            uint8_t scale,
                            uint16_t foreground,
                            uint16_t background);



void NV3030_DrawImage(uint16_t x, uint16_t y, uint16_t width, uint16_t height, const uint16_t *image);

#endif

/*
 * Fonts.h
 *
 *  Created on: 16-Sept-2026
 *      Author: shiva
 */

#ifndef INC_FONTS_H_
#define INC_FONTS_H_

#include <stdint.h>

typedef struct
{
    const uint8_t *table;
    uint16_t Width;
    uint16_t Height;
} sFONT;
void NV3030_DrawImage(uint16_t x,
                      uint16_t y,
                      uint16_t width,
                      uint16_t height,
                      const uint16_t *image);
/*
 * Add these only when font20.c and font24.c
 * are included in the STM32 project.
 */
extern sFONT Font20;
extern sFONT Font24;
/* 23x32 Courier New, same family as the two above. This is the UI font: the
 * whole panel runs at Font32, the largest bitmap in the build, which fits 10
 * characters per line on a 240 px panel. Every row in Display_task.c is 32 px
 * tall to match it. */
extern sFONT Font32;

#endif /* INC_FONTS_H_ */


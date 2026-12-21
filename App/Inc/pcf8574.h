/*
 * pcf8574.h
 *
 *  Created on: 16-Sept-2026
 *      Author: shiva
 */
#ifndef PCF8574_H
#define PCF8574_H

#include "stm32f4xx_hal.h"

/* =========================
   PCF8574 ADDRESS
   ========================= */

/*now
 * Preferred 7-bit I2C address (A2..A0 = 101). This is what the driver locks
 * onto first, on every candidate bus, before it falls back to scanning the
 * whole PCF8574 window - see PCF8574_InitAuto().
 */
#define PCF8574_ADDR 0x25U

/*
 * Window probed by PCF8574_Scan(). The A2..A0 straps select 0x20..0x27,
 * so scanning the whole window finds the expander whatever the jumpers
 * on a given board are set to, and tells us the real address.
 */
#define PCF8574_ADDR_FIRST  0x20U
#define PCF8574_ADDR_LAST   0x27U

/* Transfer timeout, and how many consecutive failures trigger a
   DeInit/Init recovery of the I2C peripheral. */
#define PCF8574_TIMEOUT_MS      100U
#define PCF8574_RECOVER_AFTER   3U

/*
 * Timeout used while probing for the expander. A wrong address answers with
 * a NACK after a few bit times, so a short timeout is enough to detect it and
 * keeps the boot-time scan across every bus/address from stalling the startup.
 */
#define PCF8574_PROBE_TIMEOUT_MS 20U

/*
 * Upper bound on candidate buses handled by PCF8574_InitAuto(). The board
 * carries two I2C controllers (I2C1 on PB6/PB7 and I2C3 on PA8/PC9) and the
 * expander has been wired to both across board revisions, so the driver
 * probes a list of buses instead of being told once and forever.
 */
#define PCF8574_BUS_MAX         2U

/*
 * Index of the bus reserved for the expander alone. Probe order in main.c is
 * { &hi2c1, &hi2c3 }, so I2C1 is index 0 and carries nothing else, while I2C3
 * is shared with the EEPROM. The driver will not DeInit/Init a shared bus: that
 * disables the peripheral clock and resets its pins to analog, which would
 * break every other task holding that bus.
 */
#define PCF8574_BUS_EXCLUSIVE    0U

/* =========================
   PIN DEFINITIONS
   Matched to controller schematic
   ========================= */

/* Buttons */
#define BTN_NEXT        (1U << 0)   /* P0 */
#define BTN_ENTER       (1U << 1)   /* P1 */
#define BTN_DOWN        (1U << 2)   /* P2 */
#define BTN_PREV        (1U << 3)   /* P3 */
#define BTN_UP          (1U << 7)   /* P7 */

/* LEDs / other signals */
#define LED_COM         (1U << 6)   /* P4 */
#define LED_LIVE        (1U << 5)   /* P5 */
#define LED_STATUS      (1U << 4)   /* P6 */

/* =========================
   FUNCTIONS
   ========================= */

/*
 * Probe every bus in "buses[0..bus_count)" for the expander and latch onto
 * the first one that ACKs, preferring PCF8574_ADDR before falling back to the
 * rest of the PCF8574 address window.
 *
 * Returns 1 if an expander answered, 0 if none did. In the 0 case the driver
 * still keeps polling (on bus 0 / PCF8574_ADDR) so the keypad comes up on its
 * own if the expander is powered later or the straps differ.
 */
uint8_t              PCF8574_InitAuto(I2C_HandleTypeDef *const *buses,
                                      uint8_t bus_count);

/*
 * Index into the array passed to PCF8574_InitAuto() of the bus currently in
 * use. Callers use it to pick the matching bus mutex.
 */
uint8_t              PCF8574_GetBus(void);

/* Returns 1 if the expander ACKed, 0 if not. */
uint8_t              PCF8574_Init(I2C_HandleTypeDef *hi2c);

void                  PCF8574_Write(uint8_t data);

/* Reads the input port. Returns HAL_OK and writes *keys on success;
   on failure *keys is left at 0xFF (idle) and the status is returned. */
HAL_StatusTypeDef    PCF8574_Read(uint8_t *keys);

/* Bitmask of PCF8574 addresses that answered on the bus currently in use;
   bit n = ADDR_FIRST + n. */
uint8_t              PCF8574_Scan(void);

/* Same bitmask, but probed across every bus given to PCF8574_InitAuto(). */
uint8_t              PCF8574_ScanAll(void);

/* Address this driver is talking to. */
uint8_t              PCF8574_GetAddr(void);

void                  PCF8574_SetPin(uint8_t pin);
void                  PCF8574_ResetPin(uint8_t pin);

/* Drive every output latch high so all pins go back to inputs.
   PCF8574_Read() already re-asserts this on every poll, so this is only needed
   when something else wants the port in the input state deliberately. */
void                  PCF8574_ReleaseAll(void);

#endif /* PCF8574_H */

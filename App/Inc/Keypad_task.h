/*
 * Keypad_task.h
 *
 *  Created on: 16-Sept-2026
 *      Author: shiva
 */

#ifndef INC_KEYPAD_TASK_H_
#define INC_KEYPAD_TASK_H_

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include "cmsis_os.h"
#include "pcf8574.h"

/* Keypad debounce time in ms */
#define KEYPAD_DEBOUNCE_MS  30U

/* Keypad poll interval in ms */
#define KEYPAD_POLL_MS      10U

/* Ceiling for the exponential back-off applied while the I2C bus is failing */
#define KEYPAD_FAIL_MAX_MS  250U

/* COM keeps the LED solid ON when motors are running (self-test indication),
   and OFF otherwise. No I2C bus health check - the task alive indication
   has been removed per firmware simplification. */
#define KEYPAD_LED_PERIOD_MS 1000U
#define KEYPAD_LED_ON_MS     500U

/* Fault rhythm: 2 Hz, 50% duty (250 ms lit, 250 ms dark). This is faster
   than the 1 Hz normal heartbeat, so a fault is visibly different without
   going back to the old 10 Hz speed. */
#define KEYPAD_LED_FAULT_PERIOD_MS 500U
#define KEYPAD_LED_FAULT_ON_MS     250U

/* LIVE (P5), the current-draw LED: solid ON while the measured auger current
   is at or below 600 mA. Once it goes above that, blink at 1 Hz (2 s period,
   1 s lit / 1 s dark) so an over-current is visible at a glance. */
#define KEYPAD_LIVE_CURRENT_LIMIT_MA  2000U
#define KEYPAD_LIVE_ALERT_PERIOD_MS   2000U
#define KEYPAD_LIVE_ALERT_ON_MS       1000U

/* STATUS (P6), the ESP32 connection LED: solid ON while the ESP32's
   connection handshake reports Wi-Fi connected (and the link is alive),
   the 2 Hz fault rhythm otherwise - Wi-Fi down, no handshake yet, or the
   ESP32 silent for ESP_LINK_TIMEOUT_MS while time pushes were expected.

   Two states, not three, and deliberately never dark: the display shows
   the same answer as a green or red ESP badge, and "off" would be
   ambiguous with a dead expander. */

/* Consecutive failed I2C reads before COM reports a fault. One glitch on an
   otherwise healthy bus should not flash the alarm - three will not happen by
   accident. The fault clears on the first read that succeeds. */
#define KEYPAD_FAULT_READS        3U

/* How long DOWN and PREV must BOTH stay held before the display is told to
   enter or leave config mode. Two keys deliberately: a single long hold is
   easy to do by accident when something rests on the panel. */
#define KEYPAD_HOLD_MS  5000U

/* Same duration, UP and DOWN together, to leave config mode. Getting out is
   deliberately its own gesture and not the same chord as getting in: both are
   UP/DOWN style pairs, but only one of them can ever be what an operator means
   by "I am done here". Same 5 s as the enter chord so the two feel identical. */
#define KEYPAD_EXIT_HOLD_MS  5000U

/* How long ENTER must be held on its own to stop both motors.
   Shorter than the two-key holds because it is the one gesture you want to be
   fast to reach. Still a hold rather than a press, so brushing the key while
   navigating cannot stop a feed that is running normally.
   A SHORT press of the same key is the save: see Keypad_task.c for why the two
   can share one key. */
#define KEYPAD_ESTOP_HOLD_MS  2000U

/* How long a press of a gesture key is held back waiting to find out whether
   it is the start of one of the gestures above. Two keys are always pressed a
   few milliseconds apart, so this only has to be longer than a person's hand.
   It is the worst-case extra latency on an ordinary press of DOWN / NEXT /
   PREV, and UP - which is only in the exit chord, not the enter one - is
   delayed by it too. ENTER is not posted from this path at all: it is a
   long-press key, so its press is posted on release instead. */
#define KEYPAD_CHORD_GRACE_MS  100U

void KeypadTask(void *argument);

#ifdef __cplusplus
}
#endif

#endif /* INC_KEYPAD_TASK_H_ */

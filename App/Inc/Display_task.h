 /*
 * Display_task.h
 *
 *  Created on: 16-Sept-2026
 *      Author: shiva
 */

#ifndef INC_DISPLAY_TASK_H_
#define INC_DISPLAY_TASK_H_

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include "cmsis_os.h"
#include "nv3030b.h"


/*
 * The display shows exactly two kinds of page:
 *
 *   SCREEN_HOME  - the status screen. Always what is up outside config mode.
 *   the six settings pages below - reachable only inside config mode, one
 *     setting per page, adjusted with UP / DOWN, written out with ENTER.
 *
 * There is deliberately no separate page for any single sensor reading, and
 * none for soft stop or emergency stop: the sensors are on HOME, and holding
 * ENTER stops the motors from wherever you are. See Keypad_task.h for the
 * gestures that get you in, out, and to save.
 */
typedef enum
{
    SCREEN_HOME = 0,     /* clock, feed status, live sensors    */
    SCREEN_KG,           /* pellet size                         */
    SCREEN_PELLET,       /* kg/hr feed rate                     */
    SCREEN_ON_TIME,      /* feed ON duration                    */
    SCREEN_OFF_TIME,     /* gap OFF duration                    */
    SCREEN_START_TIME,   /* daily window open                   */
    SCREEN_STOP_TIME,    /* daily window close                  */
    SCREEN_COUNT
} DisplayScreen_t;

/* First settings page. Everything from here to SCREEN_COUNT is config-only;
 * the NEXT / PREV cycle wraps inside this range and never visits HOME. */
#define SCREEN_CONFIG_FIRST  SCREEN_KG

/* Display commands from keypad / other tasks */
typedef enum
{
    DISP_CMD_NONE = 0,
    DISP_CMD_NEXT,
    DISP_CMD_PREV,
    DISP_CMD_UP,
    DISP_CMD_DOWN,
    /* A quick press of ENTER inside config mode: write every setting edited
     * this session to EEPROM and STAY on the settings page. Saving is not a
     * way out any more - what gets you out is DISP_CMD_CONFIG_EXIT. */
    DISP_CMD_ENTER,
    /* DOWN and PREV held together for KEYPAD_HOLD_MS: enter or leave config
     * mode. The six settings pages exist only while this is on. */
    DISP_CMD_CONFIG,
    /* UP and DOWN held together for KEYPAD_EXIT_HOLD_MS: leave config mode,
     * discarding anything not saved. If there is no config mode to leave, the
     * same gesture clears a latched emergency stop instead - one chord, two
     * situations, decided where the state is known. */
    DISP_CMD_CONFIG_EXIT,
    /* NEXT and DOWN held together for KEYPAD_HOLD_MS: latch an emergency
     * stop. Unlike the ENTER hold, this one does not clear itself. */
    DISP_CMD_ESTOP_LATCH,
    /* ENTER held for KEYPAD_ESTOP_MS: emergency stop, from any screen. */
    DISP_CMD_ESTOP,
    /* PREV and NEXT held together for KEYPAD_HOLD_MS: pause feed. Motors
     * slow-stop and the PAUSED screen takes the panel until UP+DOWN resumes
     * the schedule. */
    DISP_CMD_PAUSE,
    DISP_CMD_REFRESH
} DisplayCmd_t;

/* Display command message */
typedef struct
{
    DisplayCmd_t cmd;
    uint32_t     value;   /* optional value (e.g., new setting) */
} DisplayMsg_t;

/* Queue handle for display commands */
extern osMessageQueueId_t DisplayCmdQueueHandle;

/* ------------------------------------------------------------------------- */
/* Panel refresh                                                              */
/* ------------------------------------------------------------------------- */
/*
 * Every repaint in the firmware goes through this one call. The three modes
 * are the three things the panel ever needs to do:
 *
 *   DISP_REFRESH_TICK     the periodic update the task loop runs four times a
 *                         second: samples the clock, decides whether the panel
 *                         should be lit, and repaints only what changed.
 *
 *   DISP_REFRESH_FULL     wipe the glass, forget every cached line, and draw
 *                         the current screen from scratch. Used when the
 *                         screen changes or after an emergency-stop latch.
 *
 *   DISP_REFRESH_PARTIAL  redraw the current screen without wiping, keeping
 *                         the caches, so only the lines that changed go out
 *                         over SPI. Used while a setting is being adjusted.
 *
 * The layout itself - cell size, margins and every row position - is one
 * table (g_layout) inside Display_task.c. This is the only entry point that
 * repaints the panel.
 */
typedef enum
{
    DISP_REFRESH_TICK = 0,
    DISP_REFRESH_FULL,
    DISP_REFRESH_PARTIAL
} DisplayRefresh_t;

void Display_Refresh(DisplayRefresh_t mode);

void DisplayTask(void *argument);

#ifdef __cplusplus
}
#endif

#endif /* INC_DISPLAY_TASK_H_ */

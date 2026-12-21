/*
 * Display_task.c
 *
 *  Created on: 16-Sept-2026
 *      Author: shiva
 */

#include "Display_task.h"
#include "nv3030b.h"

/* External variable from Motor_task */
extern volatile uint8_t g_feed_paused;
#include "ulog.h"
#include "Sensor_task.h"
#include "Telemetry_task.h"
#include "EEPROM.h"
#include "Motor_task.h"
#include "stdio.h"
#include "string.h"
#include "stdlib.h"
#include "math.h"

/*
 * Configuration pages retain the existing 30x40-pixel character cell.
 * HOME alone uses Font32 at 3x nominal scale with compact cells to reduce horizontal gaps.
 * HOME rotates between drum percentage, delivered quantity and next motor start. Units are
 * always on the first line (% or KG), and their numeric values on the second.
 */
#define DISP_BASE_CELL_W          30U
#define DISP_BASE_CELL_H          40U
#define DISP_HOME_SCALE           5U
#define DISP_HOME_CELL_W          48U  /* Unit labels: compact 3x-ish width */
#define DISP_HOME_CELL_H          80U  /* Unit row remains smaller */
#define DISP_HOME_BOLD             2U
#define DISP_HOME_NUMBER_CELL_W   48U  /* Tighter digit spacing; keep the full 96-pixel height */
#define DISP_HOME_NUMBER_CELL_H   96U  /* Full 3x Font32 height */
#define DISP_HOME_NUMBER_BOLD      2U
#define DISP_HOME_DECIMAL_CELL_W  24U  /* Narrow cell brings the decimal closer to digits */
#define DISP_HOME_NEXT_CELL_W     38U  /* Six characters such as 86400S fit on 240px */

#if NV3030_MAX_SCALED_WIDTH < DISP_HOME_NUMBER_CELL_W
#error "NV3030_MAX_SCALED_WIDTH must be at least 48 for HOME numbers; increase it in nv3030b.h"
#endif

/*
 * HOME normally rotates between three information groups every IDLE_SWAP_MS.
 * After the motor stops, NEXT is held continuously for the complete configured
 * OFF interval, showing the remaining seconds until the next ON period.
 * The clock stays bottom-left and ESP status bottom-right.
 */

/* ========================================================================= */
/* Layout                                                                     */
/* ========================================================================= */
/*
 * The layout table holds the configuration cell size, clock location and row
 * positions. HOME's 3x font cell dimensions are defined above and shared by
 * its two centered rotating rows.
 *
 * Font32 is the native bitmap: 23 x 32. Content rows are drawn scaled to
 * text.cell_w x text.cell_h by NV3030_DrawStringScaled(), so those two numbers
 * are the size of the whole UI.
 *
 * What each text size costs, because the glass is 240 px wide and 280 px tall:
 *
 *   23 x 32   10 chars/line, 7 rows   native, no scaling artefacts
 *   30 x 40    8 chars/line, 6 rows   configuration pages
 *   48 x 96    5 cells/line maximum; current HOME strings use up to 3 characters
 *
 * Raising them is not free: every string that no longer fits has to be
 * shortened, and NV3030_DrawStringScaled() WRAPS the overflow onto the row
 * below rather than clipping it.
 *
 * HOME uses 3x vertical scaling with a compressed 48-pixel character cell width.
 * This keeps % / KG on the top row and numeric values below, while reducing the
 * large gaps between characters such as 1, 0 and 0.
 *
 * The status row deliberately stays at the native 23 x 32: the clock is
 * independent of HOME's larger text and fits in the bottom 32 pixels.
 */
typedef struct
{
    struct
    {
        uint16_t cell_w;    /* 30: character cell on every content row      */
        uint16_t cell_h;    /* 40                                           */
        uint16_t x;         /*  0: left edge - the panel's "0th location"    */
        uint8_t  bold;      /*  0 off / 1 bold / 2 heavy (synthesised)       */
    } text;

    struct
    {
        uint16_t cell_w;    /* 23: native Font32, not scaled                */
        uint16_t cell_h;    /* 32                                           */
        uint16_t x;         /*  5: clock's left inset                       */
        uint16_t y;         /* 200: the clock's row                         */
        uint16_t gap;       /*  4: wipe margin past the clock's text        */
    } status;

    struct
    {
        uint16_t first_y;    /* 0: unit row starts at the top                */
        uint16_t second_y;   /* 80: number row; ends at y=159                */
        uint16_t toast_y;    /* 144: SAVED row on configuration pages          */
    } home;

    struct
    {
        uint16_t title_y;   /*  0: "CONFIG"                                 */
        uint16_t label_y;   /* 48: label + index                            */
        uint16_t value_y;   /* 96: the value being edited                   */
    } cfg;
} DisplayLayout_t;

static const DisplayLayout_t g_layout =
{
    /* Configuration pages keep their original text size. */
    .text   = { .cell_w = DISP_BASE_CELL_W,
                .cell_h = DISP_BASE_CELL_H,
                .x = 0U, .bold = 1U },
    /* HOME uses the larger rows above; the clock remains native Font32 size. */
    .status = { .cell_w = 23U, .cell_h = 32U, .x = 5U, .y = 200U, .gap = 4U },
    .home   = { .first_y = 0U, .second_y = 80U, .toast_y = 144U },
    .cfg    = { .title_y = 0U, .label_y = 48U, .value_y = 96U },
};

/* ========================================================================= */
/* Panel sleep                                                                */
/* ========================================================================= */
/*
 * Outside its scheduled window the panel is switched off: backlight off, glass
 * black, nothing repainted. Not "dimmed" and not "left showing the last thing"
 * - a feeder that is done for the day should look done, from across the room,
 * with a dark rectangle rather than a clock face that stopped at 19:00.
 *
 * It comes back on in exactly three cases:
 *
 *   1. The daily window is open. That is the whole point of the schedule.
 *   2. It is within DISP_LEADIN_SEC of the window opening - "before feed time".
 *      Fifteen minutes is enough to walk over and read the countdown to the
 *      first feed, without the panel having been awake all afternoon.
 *   3. A key was pressed, and DISP_WAKE_MS has not elapsed yet.
 *
 * Two things deliberately do NOT follow the panel into sleep. The feed
 * accounting keeps running (the clock is sampled before the sleep check), so
 * turning the screen off costs nothing that is remembered; and config mode
 * always holds the panel awake, because a settings page that switched off
 * under your hands would be unusable.
 *
 * A feeder with no usable window configured (close <= open, which is also what
 * an untouched EEPROM holds: 00:00 -> 00:00) never sleeps. Not being able to
 * tell a unit that is switched off from one that is switched on for the wrong
 * reason is worse than a panel that stays lit.
 */
#define DISP_LEADIN_SEC    900U    /* awake 15 min before the window opens */
#define DISP_WAKE_MS     60000U     /* awake 1 min after a keypress      */

/* Whether the glass is currently switched off. Starts awake: the first
 * Display_LiveUpdate() is what decides, and a unit that comes up dark on a
 * bench with no schedule set would look broken. */
static uint8_t  panel_asleep   = 0U;

/* Tick at which a keypress stops holding the panel awake. 0 = no keypress
 * pending, which the wrap-safe comparison below reads correctly on its own. */
static uint32_t wake_until_tick = 0U;

/* Estimated next feed start time (seconds since midnight) used for display
 * countdown when no feed has been observed yet. Initialized to 0 so the
 * first Display_FormatIdleRows() call will set it. */
//static uint32_t estimated_next_sec = 0U;

/* ========================================================================= */
/* HOME                                                                       */
/* ========================================================================= */
/*
 * HOME layout (all y values are pixels on the 240x280 glass):
 *
 *   y   0.. 79   rotating unit (% / KG / NEXT), compact 48x80 cell
 *   y  80..175   rotating value, enlarged 48x96 (NEXT uses 38x96) cell
 *   y 200..231   clock and ESP/cloud status, native Font32 size
 *
 * The enlarged value row ends at y=175, leaving a 24-pixel clear band before
 * the status row at y=200.
 *
 * Percentage and delivered quantity rotate every two seconds during normal
 * display operation. After a motor stop, the NEXT countdown takes priority and
 * remains visible until the next motor-start edge.
 */

/*
 * The drum, from the sharp-IR sensor's point of view.
 *
 * The sensor sits at the bottom of the drum looking up, so what it measures is
 * the height of the feed standing above it: a BIGGER distance is a FULLER drum,
 * and an empty drum reads near zero. That is the opposite of the usual
 * "distance to the surface" intuition, and it is why the buzzer fires when the
 * distance goes DOWN (see BUZZER_DISTANCE_MM).
 *
 * 500 mm is the full drum - 50 cm from the sensor to the top of the feed - and
 * it doubles as the denominator for the percentage shown on HOME. So the
 * buzzer threshold of 240 mm (BUZZER_DISTANCE_MM) is the drum being down to
 * about half, and it is a useful sanity check on this number: if the
 * raw reading and the percentage ever disagree about whether the drum is low,
 * one of the two is wrong.
 */
#define DRUM_FULL_MM       500U

/* How long each of the three HOME values stays visible. Percentage, delivered
 * quantity and next-start countdown therefore make a complete six-second cycle.
 *
 * The repaint interval (DISP_LIVE_MS) divides this, so the swap lands on the
 * same paint every time instead of drifting.
 */
#define IDLE_SWAP_MS    5000U

/*
 * Delivered quantity model.
 *
 * 2 kg for every hour the auger has been running: 1 h -> 2 KG, 2 h -> 4 KG.
 * A placeholder rate, not a measurement - nothing in the firmware weighs the
 * feed, and the level sensor in the drum moves by less than its own noise per
 * dose. It is here so the panel can show the shape of the number ("did it feedAA
 * today, and how much") while a real figure is worked out; replace the one
 * constant and everything that reads the total follows.
 */
#define FEED_GRAMS_PER_HOUR  2000U

/*
 * Transient "SAVED" row. Below the idle band (which ends at 119) and above the
 * clock, so the confirmation never has to displace a live reading to appear.
 * The row is g_layout.home.toast_y.
 */

/*
 * Bottom row of the HOME screen: the clock, and nothing else.
 *
 * The clock used to repeat a copy higher up the screen. It does not any more,
 * so this is now the only time on the panel, and it stays lowest and leftmost:
 * the copy you read from across the room, and the least likely to be covered
 * by whatever is in front of the unit. The row is g_layout.status.y.
 */

/* ========================================================================= */
/* Config mode                                                                */
/* ========================================================================= */

/*
 * The settings pages are their own layout, not the HOME rows. HOME needs four
 * rows and a settings page needs three, so aliasing one onto the other (as this
 * file used to) only ever fit by leaving both cramped.
 *
 * Every settings page is exactly three rows:
 *
 *   row 0  "CONFIG"         the mode itself
 *   row 1  label + index    "PEL 1/3", "KG 1/5", "ON TIME", ...
 *   row 2  the value        "95%", "3600 S", "08:00"
 *
 * The rows are at y=0, 48 and 96, so each 40 px line has 8 px of clear space
 * under it and the three read as one block rather than three floating lines.
 *
 * What is deliberately not on a settings page any more:
 *
 *   - the per-page title (FEED RATE, PELLET SIZE, FEED OFF TIME, ...). The top
 *     row belongs to the mode now, and the row under it already names the
 *     setting being edited, so a second heading was saying the same thing
 *     twice at the cost of a row.
 *   - the key hints ("UP/DN: SET", "NEXT+DN: SAVE"). They were the same two
 *     lines on all six pages, so they described the mode rather than the page,
 *     and the mode is what row 0 is for. The gestures are still logged once at
 *     boot.
 *   - the "CONFIG MODE" badge in the middle of the screen. It is the top row,
 *     shortened to "CONFIG" because the row only fits 8 characters.
 *
 * The bottom row is shared with HOME, so the time is still readable while the
 * unit is being set up.
 *
 * The three rows are g_layout.cfg.title_y, .label_y and .value_y.
 */

#define CONFIG_MODE_TEXT   "CONFIG"

/* Left margin and character budget for every line of text on every screen.
 *
 * The panel is 240 px wide. At g_layout.text.cell_w (30 px per character) with
 * no margin there are exactly 8 characters per line and not one more
 * (8 x 30 = 240). The margin is 0 so text starts at the panel's first column -
 * the 0th location - which is also what buys the 8th character.
 *
 * Every string drawn at this size has been checked against that limit. Keep it
 * that way when adding text: a 9th character is NOT clipped.
 * NV3030_DrawStringScaled() reaches its own wrap check first and moves the
 * character to the left margin of the next row, over whatever is there.
 * Shorten the string, do not widen the panel.
 *
 * The margin itself is g_layout.text.x.
 */


#define DISP_LIVE_MS    250U


/* Step for the daily window START/STOP pages. 5 min (was 30): the value is
 * always a multiple of this, so 1410 (23:30) remains the top of the range and
 * still divides evenly. */
#define WINDOW_STEP_MIN   5U
#define WINDOW_MIN_MAX    1439U


/*
 * 0 = showing HOME, 1 = showing the six settings pages.
 *
 * Entering and leaving is the two-key hold in Keypad_task and never a timeout.
 * There is deliberately no idle timeout: an operator who walks away with the
 * unit in config mode has left it in a state where the next thing that touches
 * the panel can change the feeding schedule, and that is the worse failure of
 * the two.
 *
 * Edits made while this is on live in the working copies below and go nowhere
 * until ENTER writes them out - and ENTER does not leave, so saving and
 * carrying on editing are both available without losing the page. Leaving with
 * UP+DOWN, or with the DOWN+PREV toggle, throws unsaved edits away and
 * re-reads EEPROM, so an abandoned edit cannot half-apply.
 */
static uint8_t config_mode = 0U;
extern uint8_t config_entered_via; /* 1=PREV+DOWN, 2=NEXT+DOWN */

/* Shown for a moment after a successful save, then cleared by the task loop. */
static uint8_t save_confirmed = 0U;

static DisplayScreen_t current_screen = SCREEN_HOME;


static uint8_t  kg_index = 0;
static uint8_t  pellet_index = 0;
static uint32_t on_time_sec = EEPROM_DEFAULT_ON_SEC;
static uint32_t off_time_sec = EEPROM_DEFAULT_OFF_SEC;
static uint16_t start_min = 0;    /* daily window open, minutes from 00:00 */
static uint16_t stop_min = 0;     /* daily window close, minutes from 00:00 */


static const uint8_t kg_values[CONFIG_KG_COUNT] = CONFIG_KG_DUTY_VALUES;
/* User-facing feed rate on the KG page: 1..80 kg/hr in 1 kg steps. */
static const uint8_t pellet_kg_values[CONFIG_PELLET_COUNT] = CONFIG_PELLET_KG_VALUES;


/* ========================================================================= */
/* What the idle screen counts                                                */
/* ========================================================================= */
/*
 * Nothing in this firmware runs the feed schedule - the auger is started and
 * stopped by a command from the ESP32 or the UART - so the display cannot ask
 * anyone how the feed is going. It watches the motors instead, which is the one
 * thing both of those paths have in common:
 *
 *   - auger running  -> feed time is accumulating
 *   - auger stopped  -> the gap before the next feed is running down
 *
 * Watching rather than calculating is deliberate. A schedule worked out from
 * the clock alone would look right until the ESP32 started a feed thirty
 * seconds late, and then the panel would be confidently wrong for the rest of
 * the day. Every observed feed start re-anchors the countdown, so the display
 * cannot drift further than one feed.
 */

/* One reading of the clock, in the two forms the panel needs: seconds since
 * midnight (to count intervals) and a serial number for the date (to know when
 * "today" ended). The hours and minutes are kept too so the bottom row can be
 * drawn without a second trip to the RTC. */
typedef struct
{
	uint32_t sec_of_day;    /* 0 .. 86399 */
    uint32_t day_serial;    /* YYYYMMDD, so a date change is one compare */
    uint8_t  hours;
    uint8_t  minutes;
} DisplayClock_t;

/* The most recent sample, kept here because the panel draws from it several
 * places and only one of them may do the reading. Sampling is deliberately not
 * tied to drawing: see Display_SampleClock(). */
static DisplayClock_t clock_now;

/* Whether the auger is turning, as commanded (target) or still spinning down
 * (current). Either one counts: the feed has not actually stopped while the
 * shaft is still coasting. */
static uint8_t feed_running     = 0U;
static uint8_t feed_running_seen = 0U;

/* Tick of the last poll, and what the elapsed time is measured against. */
static uint32_t feed_last_tick = 0U;

/* Seconds since midnight at the moment this feed started. Kept beside the tick
 * counter because a tick only means anything until the day rolls over, and a
 * feed that starts at 23:59:50 finishes on the following day - worked out from
 * ticks alone, the elapsed time would come back as a whole day. */
static uint32_t feed_start_sec = 0U;

/* Milliseconds the auger has run today, and the day they belong to.
 * Made non-static so it can be accessed by TelemetryTask for matching
 * the "today's delivered" value in telemetry packets. */
uint32_t on_ms_today     = 0U;
static uint32_t today_serial    = 0U;
static uint8_t  today_seen      = 0U;

/*
 * The delivered total as it is stored in EEPROM: the seconds last written and
 * the day they belong to, plus whether the read at boot produced a usable
 * record. These are the mirror of the EEPROM record, not the live value - the
 * live value is on_ms_today, and the two are compared to decide whether there
 * is anything worth writing.
 */
#define DELIVERED_SAVE_MS  60000U

static uint32_t delivered_saved_sec   = 0U;
static uint32_t delivered_saved_day   = 0U;
static uint32_t delivered_save_tick   = 0U;
static uint8_t  delivered_saved_valid = 0U;
static uint8_t  delivered_save_now    = 0U;   /* force the next write */

/*
 * Write today's delivered total to EEPROM if it differs from what is stored.
 *
 * Called on a timer while the auger runs, and immediately when a feed ends or
 * the day changes. The timer is what keeps the wear sane: one 9-byte page write
 * per minute of running is a few hundred writes on a six-hour feeding day,
 * which is years of endurance on a 24C16, while losing at most a minute of run
 * time (about 33 g at the display's 2 kg/h) if power is cut. Every write is
 * verified by the EEPROM layer.
 */
/*
 * Write today's delivered total to EEPROM if it differs from what is stored.
 *
 * Called on a timer while the auger runs, and immediately when a feed ends or
 * the day changes. The timer is what keeps the wear sane: one 9-byte page write
 * per minute of running is a few hundred writes on a six-hour feeding day,
 * which is years of endurance on a 24C16, while losing at most a minute of run
 * time (about 33 g at the display's 2 kg/h) if power is cut. Every write is
 * verified by the EEPROM layer.
 */
static void Display_PersistDelivered(void)
{
    uint32_t sec;

    if (today_seen == 0U) {
        return;                     /* no clock sample yet - no day to store */
    }

    sec = on_ms_today / 1000U;

    if ((delivered_saved_valid != 0U) &&
        (sec == delivered_saved_sec) &&
        (today_serial == delivered_saved_day)) {
        return;                     /* EEPROM already says this */
    }

    if (EEPROM_WriteDelivered(today_serial, sec) == HAL_OK) {
        delivered_saved_sec   = sec;
        delivered_saved_day   = today_serial;
        delivered_saved_valid = 1U;
    }
}

/* Seconds since midnight when the next feed is due, derived from the last
 * observed feed plus the configured gap. Not an absolute timestamp: a value
 * above 86400 means tomorrow, which is how a feed that ends after midnight is
 * counted down without any date arithmetic here. 0xFFFFFFFF until the window
 * open time is known. */
static uint32_t next_feed_sec = 0xFFFFFFFFU;

/* Which HOME information group is on screen, and since when. The order is
 * percentage -> delivered total -> next motor start, then repeat. */
static uint8_t  idle_index = 0U;
static uint32_t idle_tick  = 0U;
/* Keep NEXT visible for the complete OFF interval after the motor stops. */
static uint8_t  off_countdown_active = 0U;

typedef enum
{
    IDLE_LINE_PERCENT = 0,     /* drum percentage                          */
    IDLE_LINE_DELIVERED,       /* delivered quantity                       */
    IDLE_LINE_NEXT,            /* seconds until the next motor start       */
    IDLE_LINE_COUNT
} IdleLine_t;


typedef enum
{
    LINE_TITLE = 0,       /* "CONFIG"                                   */
    LINE_LABEL,           /* settings page label + index                */
    LINE_VALUE,           /* the value being edited                     */
    LINE_HOME_TOP,        /* HOME heading or emergency state             */
    LINE_HOME_PERCENT,    /* HOME drum percentage / emergency prompt     */
    LINE_SAVED,           /* "SAVED" toast on configuration pages        */
    LINE_COUNT
} DispLine_t;

#define DISP_LINE_CACHE_LEN 24
static char line_cache[LINE_COUNT][DISP_LINE_CACHE_LEN];

/* Track each line's last geometry as well as its text. The 100% layout uses
 * a shorter cell and a higher second row; remembering the previous rectangle
 * prevents old pixels from being left behind when the display rotates. */
static uint8_t  line_cache_valid[LINE_COUNT];
static uint16_t line_cache_x[LINE_COUNT];
static uint16_t line_cache_y[LINE_COUNT];
static uint16_t line_cache_w[LINE_COUNT];
static uint16_t line_cache_h[LINE_COUNT];
static uint16_t line_cache_color[LINE_COUNT];
static uint8_t  line_cache_bold[LINE_COUNT];

/* Last string drawn by Display_DrawHomeClock(). Kept beside line_cache so
 * Display_Render() can invalidate both in the same place - it wipes the panel,
 * and every cache that skips an unchanged redraw has to be told so. */
#define CLOCK_CACHE_LEN 8
static char clock_cache[CLOCK_CACHE_LEN];

/* Current taken display at bottom-right of status row, beside the clock.
 * Shows the auger current in mA drawn from the ADC current sensor.
 * DISABLED: the current readout is no longer drawn on the status row. */
#if 0
static uint8_t disp_current_cache = 0xFFU;
static uint32_t current_update_tick = 0U;
#endif

/* --------------------------------------------------------------------------
 * ESP badge on the status row: enabled at bottom-right beside the clock.
 * Green = the ESP32's handshake says Wi-Fi is connected, red = not
 * connected (or the ESP32 itself has stopped answering).
 * -------------------------------------------------------------------------- */
#define DISPLAY_ESP_BADGE 0

#if DISPLAY_ESP_BADGE
/* Last state drawn by Display_DrawEspStatus(): 0 = red (not connected),
 * 1 = green (connected), 0xFF = nothing drawn yet. Reset by
 * Display_Render() with the other caches, because a wipe leaves the "ESP"
 * pixels gone even though the state has not changed. */
#define ESP_STATUS_NONE  0xFFU
static uint8_t esp_status_cache = ESP_STATUS_NONE;
#endif

/* Function prototypes */
static void Display_HandleCommand(DisplayMsg_t *msg);
static void Display_DrawCurrentScreen(void);
static void Display_Render(void);
static void Display_Update(void);
static void Display_LiveUpdate(void);
static void Display_SyncFromConfig(void);
static void Display_Adjust(int8_t dir);
static void Display_Save(void);
static void Display_EnterConfigMode(void);
static void Display_LeaveConfigMode(void);
static void Display_EmergencyStop(void);
static void Screen_Move(int8_t step);
static void Display_FormatIdleRows(char *top, uint8_t top_size,
                                   char *bottom, uint8_t bottom_size,
                                   uint16_t *top_color,
                                   uint16_t *bottom_color);
static void Display_ReadClock(DisplayClock_t *clk);
static void Display_SampleClock(uint32_t now);
#if 0   /* Current mA readout disabled */
static void Display_DrawCurrentTaken(void);
#endif

static void Display_DrawStatusRow(const DisplayClock_t *clk);
static void Display_DrawHomeClock(const char *text);
#if DISPLAY_ESP_BADGE
static void Display_DrawEspStatus(void);
#endif

/* ==========================================================================
 * Emergency stop
 * ==========================================================================
 * There are two stops on this panel and they are not the same thing.
 *
 *   ENTER held 2 s  momentary. Both motors stop now and nothing else changes.
 *                   This is the way to stop a feed quickly, and it is not
 *                   confirmed by anything.
 *   NEXT+DOWN 5 s   REQUEST. The panel shows "E-STOP?" / "SAVE?".
 *                   ENTER then latches: both motors stop, g_estop_latched is
 *                   set (the flag the feed scheduler gates on and Motor_task
 *                   refuses to start through) and the latch is written to
 *                   EEPROM. Any other key cancels.
 *
 * Because the latch is in EEPROM as well as RAM, the auger will not turn again
 * on its own schedule even after a reboot - including the reboot that follows
 * a config save - until it is cleared on purpose with UP+DOWN or an explicit
 * START from the app.
 *
 * Only the latched state is a mode with its own screen line. That matters: a
 * latched stop with nothing on the panel looks exactly like a feeder that has
 * decided not to feed, and the settings are all still correct and still
 * saveable - the point of the latch is that a wrong value cannot be caused by
 * setting something, it can only be cleared on purpose.
 */
static uint8_t estop_mode = 0U;

/*
 * Paused state, kept alongside the emergency-stop mode for the same reason:
 * the panel needs its own copy of the state so a repaint can decide what to
 * show without reading another task's variable in the middle of a frame. The
 * authoritative flag is g_feed_paused in Motor_task.c; this only mirrors it.
 */
static uint8_t pause_mode = 0U;

/*
 * "Save the emergency stop?" state.
 *
 * The NEXT+DOWN hold no longer latches the stop on its own. It raises this
 * request, the panel shows "E-STOP?" / "SAVE?", and only ENTER acts on
 * it: it stops both motors, latches the flag and writes the EEPROM byte. Any
 * other key, or the timeout below, cancels and leaves the feeder exactly as it
 * was. A five-second chord followed by a deliberate save is two actions that
 * cannot both happen by leaning on the panel.
 *
 * The momentary stop on ENTER held is untouched and still immediate - that is
 * the gesture for "stop it now", and it was never meant to be confirmed.
 */
static uint8_t  estop_confirm_pending = 0U;
static uint32_t estop_confirm_tick    = 0U;

/* How long the request waits for ENTER before giving up. Long enough to read
 * the prompt and reach for the key, short enough that a request nobody meant
 * does not sit on the screen indefinitely. */
#define ESTOP_CONFIRM_TIMEOUT_MS  15000U

static void Display_LatchEmergencyStop(void);
static void Display_ClearEmergencyStop(void);
static void Display_RequestEmergencyStop(void);
static void Display_UpdateFeedState(uint32_t now, const DisplayClock_t *clk);
static uint8_t Display_InSchedule(const DisplayClock_t *clk);
static uint8_t Display_ShouldBeOn(const DisplayClock_t *clk);
static void Display_SetPanelSleep(uint8_t asleep);
static void Display_NoteKeyActivity(void);
static uint8_t Display_MotorsRunning(void);
static uint8_t Display_DrumPercent(void);

/* ========================================================================= */
/* Menu order: NEXT walks forward, PREV walks backward, both wrap around.   */
/* ========================================================================= */
/* The six settings pages, in the order NEXT walks them.
 *
 * HOME is not in this list and cannot be reached from it. NEXT / PREV cycle
 * inside config mode and wrapping takes you from the last setting back to the
 * first; getting out is the UP+DOWN hold or the DOWN+PREV toggle, never a
 * single keypress and never a save. That is deliberate - there should be no
 * one-key route out of an edit, so a half-finished change cannot be walked away
 * from by accident, and a save must not be the price of a wrong turn.
 *
 * The list is written out rather than derived from the enum so that the page
 * order is something you can read and reorder here, in one place. */
static const DisplayScreen_t config_order_with_onoff[] =
{
    SCREEN_KG,
    SCREEN_PELLET,
    SCREEN_ON_TIME,
    SCREEN_OFF_TIME,
    SCREEN_START_TIME,
    SCREEN_STOP_TIME
};

static const DisplayScreen_t config_order_no_onoff[] =
{
    SCREEN_KG,
    SCREEN_PELLET,
    SCREEN_START_TIME,
    SCREEN_STOP_TIME
};

#define CONFIG_ORDER_COUNT_WITH_ONOFF  (sizeof(config_order_with_onoff) / sizeof(config_order_with_onoff[0]))
#define CONFIG_ORDER_COUNT_NO_ONOFF    (sizeof(config_order_no_onoff) / sizeof(config_order_no_onoff[0]))

/* ========================================================================= */
/* Change-detected line painting, including geometry changes.                */
/* ========================================================================= */
static uint8_t Display_LineNeedsRedraw(DispLine_t line, uint16_t x,
                                       uint16_t y, const char *text,
                                       uint16_t color, uint16_t cell_w,
                                       uint16_t cell_h, uint8_t bold)
{
    if (line_cache_valid[line] == 0U)
    {
        return 1U;
    }

    return (uint8_t)((strncmp(line_cache[line], text,
                              DISP_LINE_CACHE_LEN) != 0) ||
                     (line_cache_x[line] != x) ||
                     (line_cache_y[line] != y) ||
                     (line_cache_w[line] != cell_w) ||
                     (line_cache_h[line] != cell_h) ||
                     (line_cache_color[line] != color) ||
                     (line_cache_bold[line] != bold));
}

static void Display_LineClearOldAndNew(DispLine_t line, uint16_t x,
                                       uint16_t y, uint16_t cell_h)
{
    uint16_t old_y;
    uint16_t old_h;
    uint16_t clear_h;

    (void)x; /* Rows are cleared full width to remove old centered text. */

    /* Content row clears must never cross into the clock/ESP status band.
     * Keep this guard even if a future font/layout change increases cell_h. */
    if (line_cache_valid[line] != 0U)
    {
        old_y = line_cache_y[line];
        old_h = line_cache_h[line];
        if ((old_y < g_layout.status.y) &&
            ((uint32_t)old_y + old_h > g_layout.status.y))
        {
            old_h = (uint16_t)(g_layout.status.y - old_y);
        }
        NV3030_FillRectangle(0U, old_y, NV3030_WIDTH, old_h, NV3030_BLACK);
    }

    clear_h = cell_h;
    if ((y < g_layout.status.y) &&
        ((uint32_t)y + clear_h > g_layout.status.y))
    {
        clear_h = (uint16_t)(g_layout.status.y - y);
    }
    NV3030_FillRectangle(0U, y, NV3030_WIDTH, clear_h, NV3030_BLACK);
}

static void Display_LinePaint(DispLine_t line, uint16_t x, uint16_t y,
                              const char *text, uint16_t color,
                              uint16_t cell_w, uint16_t cell_h, uint8_t bold)
{
    strncpy(line_cache[line], text, DISP_LINE_CACHE_LEN - 1U);
    line_cache[line][DISP_LINE_CACHE_LEN - 1U] = '\0';
    line_cache_valid[line] = 1U;
    line_cache_x[line] = x;
    line_cache_y[line] = y;
    line_cache_w[line] = cell_w;
    line_cache_h[line] = cell_h;
    line_cache_color[line] = color;
    line_cache_bold[line] = bold;

    /* Keep the HOME value tall, but draw digits in narrower cells and the decimal point narrower still.
     * This reduces the visible gap in values such as 1.5 without shrinking the
     * digits or changing the formatting used by other screens. */
    if ((line == LINE_HOME_PERCENT) &&
        (cell_w == DISP_HOME_NUMBER_CELL_W) &&
        (cell_h == DISP_HOME_NUMBER_CELL_H) &&
        (strchr(text, '.') != NULL))
    {
        uint16_t cursor_x = x;
        const char *ch = text;

        while (*ch != '\0')
        {
            uint16_t glyph_w = (*ch == '.')
                                   ? DISP_HOME_DECIMAL_CELL_W : cell_w;

            NV3030_DrawCharScaled(cursor_x, y, *ch, &Font32,
                                  glyph_w, cell_h, bold,
                                  color, NV3030_BLACK);
            cursor_x = (uint16_t)(cursor_x + glyph_w);
            ch++;
        }
    }
    else
    {
        NV3030_DrawStringScaled(x, y, text, &Font32, cell_w, cell_h,
                                bold, color, NV3030_BLACK);
    }
}

/* ========================================================================= */
/* Copies the persisted config into the editable working copies.            */
/* ========================================================================= */
static void Display_SyncFromConfig(void)
{
    kg_index = (g_eeprom_config.kg_index < CONFIG_KG_COUNT)
                   ? g_eeprom_config.kg_index : 0U;
    pellet_index = (g_eeprom_config.pellet_index < CONFIG_PELLET_COUNT)
                       ? g_eeprom_config.pellet_index : 0U;

    on_time_sec = ((g_eeprom_config.on_time_sec > 0U) &&
                   (g_eeprom_config.on_time_sec <= CONFIG_TIME_MAX_SEC))
                      ? g_eeprom_config.on_time_sec : EEPROM_DEFAULT_ON_SEC;
    off_time_sec = ((g_eeprom_config.off_time_sec > 0U) &&
                    (g_eeprom_config.off_time_sec <= CONFIG_TIME_MAX_SEC))
                       ? g_eeprom_config.off_time_sec : EEPROM_DEFAULT_OFF_SEC;

    start_min = ((g_eeprom_config.start_hour < 24U) &&
                 (g_eeprom_config.start_minute < 60U))
                    ? (uint16_t)((g_eeprom_config.start_hour * 60U) +
                                 g_eeprom_config.start_minute)
                    : 0U;
    stop_min = ((g_eeprom_config.stop_hour < 24U) &&
                (g_eeprom_config.stop_minute < 60U))
                   ? (uint16_t)((g_eeprom_config.stop_hour * 60U) +
                                g_eeprom_config.stop_minute)
                   : 0U;
}

/* ========================================================================= */
/* NEXT / PREV, and only ever called inside config mode.                      */
/* ========================================================================= */
static int8_t Screen_Position(DisplayScreen_t screen, uint8_t entered_via)
{
    /* Use appropriate screen order based on how config was entered */
    if (entered_via == 2) /* NEXT+DOWN: no ON/OFF times */
    {
        for (size_t i = 0; i < CONFIG_ORDER_COUNT_NO_ONOFF; i++)
        {
            if (config_order_no_onoff[i] == screen)
            {
                return (int8_t)i;
            }
        }
    }
    else /* PREV+DOWN: with ON/OFF times */
    {
        for (size_t i = 0; i < CONFIG_ORDER_COUNT_WITH_ONOFF; i++)
        {
            if (config_order_with_onoff[i] == screen)
            {
                return (int8_t)i;
            }
        }
    }
    return -1;
}

static void Screen_Move(int8_t step)
{
    /* Determine which screen order to use based on how config was entered */
    uint8_t entered_via = config_entered_via;
    
    int8_t pos = Screen_Position(current_screen, entered_via);
    int8_t count;
    
    if (entered_via == 2) /* NEXT+DOWN: no ON/OFF times */
    {
        count = (int8_t)CONFIG_ORDER_COUNT_NO_ONOFF;
    }
    else /* PREV+DOWN: with ON/OFF times */
    {
        count = (int8_t)CONFIG_ORDER_COUNT_WITH_ONOFF;
    }

    /* Landing outside the list - which can only happen if current_screen was
     * left pointing at HOME - starts the cycle at the first setting rather
     * than indexing off a bogus position. */
    if (pos < 0)
    {
        pos = 0;
    }
    else
    {
        pos = (int8_t)((pos + step + count) % count);
    }

    /* Get the screen from the appropriate array */
    if (entered_via == 2)
        current_screen = config_order_no_onoff[pos];
    else
        current_screen = config_order_with_onoff[pos];
}

/* ========================================================================= */
/* UP / DOWN - per screen value editing. dir is +1 or -1.                    */
/* ========================================================================= */
static void Display_Adjust(int8_t dir)
{
    switch (current_screen)
    {
    case SCREEN_KG:
        if ((dir > 0) && (kg_index < (CONFIG_KG_COUNT - 1U)))
            kg_index++;
        else if ((dir < 0) && (kg_index > 0U))
            kg_index--;
        break;

    case SCREEN_PELLET:
        if ((dir > 0) && (pellet_index < (CONFIG_PELLET_COUNT - 1U)))
            pellet_index++;
        else if ((dir < 0) && (pellet_index > 0U))
            pellet_index--;
        break;

    case SCREEN_ON_TIME:
        /* 1 s resolution, never 0 (EEPROM_Read_Config() treats 0 as "use
         * the default", so saving 0 would come back as 30 s). */
        if ((dir > 0) && (on_time_sec < CONFIG_TIME_MAX_SEC))
            on_time_sec++;
        else if ((dir < 0) && (on_time_sec > 1U))
            on_time_sec--;
        break;

    case SCREEN_OFF_TIME:
        if ((dir > 0) && (off_time_sec < CONFIG_TIME_MAX_SEC))
            off_time_sec++;
        else if ((dir < 0) && (off_time_sec > 1U))
            off_time_sec--;
        break;

    case SCREEN_START_TIME:
    case SCREEN_STOP_TIME:
    {
        uint16_t *mins = (current_screen == SCREEN_START_TIME)
                             ? &start_min : &stop_min;
        int32_t value = (int32_t)*mins + ((int32_t)WINDOW_STEP_MIN * dir);

        if (value < 0)
            value = 0;
        if (value > WINDOW_MIN_MAX)
            value = WINDOW_MIN_MAX;

        *mins = (uint16_t)value;
        break;
    }

    default:
        /* Live sensor and safety screens are view only */
        break;
    }
}

/* ========================================================================= */
/* ENTER pressed: write every edit made this session to EEPROM, stay here.    */
/* ========================================================================= */
/*
 * Saving no longer leaves config mode.
 *
 * It used to be the NEXT+DOWN hold, and that hold did two things at once: it
 * wrote the settings and it dropped back to the status screen. That made every
 * save an exit, so the only way to keep adjusting after writing was to hold the
 * chord again and walk the whole menu from the top - and, worse, it made
 * "I have finished configuring" and "please write what I have done" the same
 * gesture, so an operator who wanted to check one more page had to either save
 * early or lose the edits.
 *
 * They are separate now: ENTER saves and stays, UP+DOWN held for 5 s leaves.
 * Editing, committing and leaving are three different intentions and get three
 * different keys.
 *
 * The confirmation still goes up on the page it was saved from, at the toast
 * row - which on a settings page is the empty band between the value row and
 * the clock, so nothing is displaced to say it happened.
 */
static void Display_Save(void)
{
    g_eeprom_config.kg_index = kg_index;
    g_eeprom_config.pellet_index = pellet_index;
    g_eeprom_config.on_time_sec = on_time_sec;
    g_eeprom_config.off_time_sec = off_time_sec;
    g_eeprom_config.start_hour = (uint8_t)(start_min / 60U);
    g_eeprom_config.start_minute = (uint8_t)(start_min % 60U);
    g_eeprom_config.stop_hour = (uint8_t)(stop_min / 60U);
    g_eeprom_config.stop_minute = (uint8_t)(stop_min % 60U);

    /* Saving the config reboots the unit, so flush the delivered total first -
     * otherwise a save in the middle of the day would cost up to a minute of
     * today's grams. */
    Display_PersistDelivered();

    g_config_source = 1U;
    /* New configuration = new interval count (telemetry bytes 28-29). */
    Telemetry_ResetInterval();
    EEPROM_Write_Config();

    ULOG_INFO("DISPLAY: saved PEL=%d%% KG=%uKG ON=%lus OFF=%lus "
              "WINDOW=%02u:%02u-%02u:%02u (stayed in config mode)",
              kg_values[kg_index], pellet_kg_values[pellet_index],
              (unsigned long)on_time_sec, (unsigned long)off_time_sec,
              (unsigned)g_eeprom_config.start_hour,
              (unsigned)g_eeprom_config.start_minute,
              (unsigned)g_eeprom_config.stop_hour,
              (unsigned)g_eeprom_config.stop_minute);

    /* Notify ESP32 of config change so it can forward to STM32 and echo to AWS.
     * Disabled: the config frame now goes out exactly once, as the boot packet
     * in main.c after EEPROM_Write_Config() (called just above) reboots the
     * unit. Calling SendConfigToEsp32() here as well sent a duplicate frame and
     * the ESP32 published the config twice. */
    ULOG_INFO("DISPLAY: Config notification deferred to boot packet");
    /* SendConfigToEsp32(); */

    /* Config mode and the current page are deliberately left alone. The page
     * you were editing is the page you keep looking at, and a save that threw
     * you back to the clock would be a second thing to notice at the same
     * moment as "SAVED". */
    save_confirmed = 1U;
    Display_Refresh(DISP_REFRESH_FULL);

    /* Held long enough to read from where the operator is standing. A delay
     * rather than a timestamp, so the display task has no timer running for
     * a message that only ever matters for a second and a half. */
    osDelay(1500U);

    save_confirmed = 0U;
    Display_Refresh(DISP_REFRESH_FULL);
}

/* ========================================================================= */
/* Entering config mode re-reads EEPROM, so an edit abandoned last time is not */
/* resumed by accident, and so changes made over the UART while the unit was  */
/* running are picked up rather than being overwritten by stale working copies.*/
/* ========================================================================= */
static void Display_EnterConfigMode(void)
{
    Display_SyncFromConfig();
    config_mode = 1U;
    
    /* Use appropriate screen order based on how config was entered */
    if (config_entered_via == 2) /* NEXT+DOWN: no ON/OFF times */
    {
        /*
         * NEXT+DOWN is the fixed-schedule mode: Motor 2 always runs at 50 %
         * and the burst timing is always 10 s ON / 20 s OFF. The ON/OFF pages
         * are not shown here, and these working copies are forced so a save
         * from this mode stores the fixed timing even if an earlier PREV+DOWN
         * session had set something else.
         */
        on_time_sec  = EEPROM_DEFAULT_ON_SEC;
        off_time_sec = EEPROM_DEFAULT_OFF_SEC;

        current_screen = config_order_no_onoff[0];
        ULOG_INFO("DISPLAY: Config entered via NEXT+DOWN - fixed 10s/20s, ON/OFF excluded");
    }
    else /* PREV+DOWN: with ON/OFF times */
    {
        current_screen = config_order_with_onoff[0];
        ULOG_INFO("DISPLAY: Config entered via PREV+DOWN - ON/OFF times included");
    }
    
    save_confirmed = 0U;

    Display_Refresh(DISP_REFRESH_FULL);
}

/* Leaving without saving. The working copies are deliberately left untouched -
 * the next Display_EnterConfigMode() overwrites them from EEPROM, so there is
 * no path where a discarded edit can be written out later. */
static void Display_LeaveConfigMode(void)
{
    config_mode = 0U;
    current_screen = SCREEN_HOME;

    ULOG_INFO("DISPLAY: config mode OFF, unsaved edits discarded");
}

/* ========================================================================= */
/* ENTER held: stop both motors, from any screen.                            */
/*                                                                           */
/* This replaces the EMERGENCY screen that used to need ENTER pressed while  */
/* that page happened to be up. It posts the same MOTOR_CMD_EMERGENCY_STOP  */
/* the old screen did and deliberately does NOT set g_estop_latched, so a    */
/* stop from the panel stays recoverable without going back to the UART -    */
/* the latch is the UART's decision, and latching it here would leave a unit */
/* that could only be restarted from a laptop.                              */
/* ========================================================================= */
static void Display_EmergencyStop(void)
{
    Motor_Input_t cmd;
    uint8_t already_stopped = (g_estop_latched != 0U) ? 1U : 0U;

    cmd.motor = MOTOR_1;
    cmd.command = MOTOR_CMD_EMERGENCY_STOP;
    cmd.dir = FORWARD;
    cmd.speed = 0;
    osMessageQueuePut(MotorCommandQueueHandle, &cmd, 0U, 100U);

    cmd.motor = MOTOR_2;
    osMessageQueuePut(MotorCommandQueueHandle, &cmd, 0U, 100U);

    g_estop_latched = 1U;
    estop_mode = 1U;

    ULOG_WARNING("DISPLAY: EMERGENCY STOP LATCHED - feeding inhibited, "
                 "settings unchanged and still saveable. Clear it with "
                 "UP+DOWN, or from the app.");

    /* Tell the ESP32 so it can publish the event to /command/response. */
    UART_SendKeypadAck(0x04U,
                       (already_stopped != 0U)
                       ? CMD_ACK_STATUS_ALREADY_STOPPED
                       : CMD_ACK_STATUS_APPLIED);

    /* Repaint so the panel reflects that the motors have stopped. */
    Display_Refresh(DISP_REFRESH_FULL);
}

/*
 * Latch the emergency stop: motors stopped, and stopped staying stopped.
 *
 * Sets the same g_estop_latched that the UART emergency stop and the app's STOP
 * use, rather than a flag of its own. That is deliberate - three ways to stop
 * the auger have to agree about whether it is stopped, and a panel-only flag
 * would be a fourth thing the scheduler and the telemetry knew nothing about.
 * The flag is:
 *
 *   - gated on by the feed scheduler, so an open window stops feeding
 *   - refused by Motor_task for every START command
 *   - reported as bit 3 of the telemetry status byte, so the app sees it
 *   - cleared by an explicit START from the app, or by the panel gesture below
 *
 * The settings are untouched. This is a motor inhibit, not a configuration
 * change: the saved schedule is still there and still correct, it just cannot
 * drive the auger while the latch is set. The latch is written to EEPROM as
 * well as RAM, so "still there" includes across a reboot - the point of the
 * latch is that nobody should be able to make the feeder run again by changing
 * a setting or by power cycling it, only by clearing the stop on purpose.
 */
static void Display_LatchEmergencyStop(void)
{
    Motor_Input_t cmd;

    estop_confirm_pending = 0U;

    if (estop_mode != 0U) {
        ULOG_INFO("DISPLAY: emergency stop already latched - ignoring");
        UART_SendKeypadAck(0x04U, CMD_ACK_STATUS_ALREADY_STOPPED);
        return;
    }

    /*
     * A latched stop replaces whatever the panel was doing. If the request was
     * raised from a settings page, leave config mode so the EMERGENCY STOP line
     * is the thing on the glass - a latched stop with a settings page still up
     * reads as if the save simply did not happen. Unsaved edits are discarded,
     * exactly as they are when UP+DOWN leaves the mode.
     */
    if (config_mode != 0U) {
        Display_LeaveConfigMode();
        ULOG_WARNING("DISPLAY: config mode left - unsaved edits discarded by E-STOP");
    }

    /* Stop both motors now rather than waiting for the scheduler's next
     * one-second pass to notice the flag. */
    cmd.motor = MOTOR_1;
    cmd.command = MOTOR_CMD_EMERGENCY_STOP;
    cmd.dir = FORWARD;
    cmd.speed = 0;
    (void)osMessageQueuePut(MotorCommandQueueHandle, &cmd, 0U, 100U);

    cmd.motor = MOTOR_2;
    (void)osMessageQueuePut(MotorCommandQueueHandle, &cmd, 0U, 100U);

    g_estop_latched = 1U;
    estop_mode      = 1U;

    /* Persist it. A failed write is reported by the EEPROM layer but does not
     * stop the latch being set in RAM - stopping the auger wins over keeping
     * the stored copy in step. */
    (void)EEPROM_Write_EStop(1U);

    ULOG_WARNING("DISPLAY: EMERGENCY STOP LATCHED - feeding inhibited, "
                 "settings unchanged and still saveable. Clear it with "
                 "UP+DOWN, or from the app.");

    /* Tell the ESP32 so it can publish the event to /command/response. */
    UART_SendKeypadAck(0x04U, CMD_ACK_STATUS_APPLIED);
}

/*
 * Raise the request that ENTER turns into a latched stop.
 *
 * Nothing is stopped and nothing is written here: this gesture is confirmed
 * before it acts, on purpose, so a tool resting on the panel cannot take the
 * feeder out of service. The immediate stop is the ENTER hold and is a
 * different gesture with a different meaning.
 */
static void Display_RequestEmergencyStop(void)
{
    if (estop_mode != 0U) {
        ULOG_INFO("DISPLAY: emergency stop already latched - request ignored");
        return;
    }

    if (estop_confirm_pending != 0U) {
        ULOG_INFO("DISPLAY: emergency stop already awaiting ENTER");
        return;
    }

    estop_confirm_pending = 1U;
    estop_confirm_tick    = osKernelGetTickCount();

    ULOG_WARNING("DISPLAY: emergency stop requested - press ENTER to save and "
                 "activate, any other key cancels");

    Display_Refresh(DISP_REFRESH_FULL);
}

/*
 * Clear the latched stop.
 *
 * Clearing the flag is all that is needed: the scheduler re-evaluates its
 * window once a second, so if the window is open the next feed happens on its
 * own schedule, and if it is not, nothing happens until the window opens. There
 * is no "resume now" here, and that is deliberate - clearing a stop means the
 * normal rules apply again, it does not mean feed immediately.
 */
static void Display_ClearEmergencyStop(void)
{
    estop_confirm_pending = 0U;
    g_estop_latched = 0U;
    estop_mode      = 0U;

    /* Clearing is as deliberate as setting, so the stored copy is cleared in
     * the same action - otherwise the next reboot would latch again. */
    (void)EEPROM_Write_EStop(0U);

    ULOG_INFO("DISPLAY: emergency stop cleared - back on the schedule");

    /* Resume is a START from the panel: report it to /command/response. */
    UART_SendKeypadAck(0x01U, CMD_ACK_STATUS_APPLIED);
}

static void Display_PauseFeed(void)
{
    Motor_Input_t cmd;

    if (g_feed_paused != 0U) {
        ULOG_INFO("DISPLAY: feed already paused - ignoring");
        UART_SendKeypadAck(0x02U, CMD_ACK_STATUS_ALREADY_PAUSED);
        return;
    }

    /* A pause takes the panel the same way an E-STOP does. If it was raised
     * from a settings page, leave that page so PAUSED is what is on the glass
     * rather than a half-edited setting. */
    if (config_mode != 0U) {
        Display_LeaveConfigMode();
        ULOG_WARNING("DISPLAY: config mode left - unsaved edits discarded by PAUSE");
    }

    /* Slow-stop both motors - set target RPM to 0 with ramp-down */
    cmd.motor = MOTOR_1;
    cmd.command = MOTOR_CMD_STOP;
    cmd.dir = FORWARD;
    cmd.speed = 0;
    (void)osMessageQueuePut(MotorCommandQueueHandle, &cmd, 0U, 100U);

    cmd.motor = MOTOR_2;
    (void)osMessageQueuePut(MotorCommandQueueHandle, &cmd, 0U, 100U);

    /* Set pause flag - START commands will be blocked while paused */
    g_feed_paused = 1U;
    pause_mode    = 1U;

    /* Do NOT write to EEPROM - this is a temporary pause, not a config change.
     * The pause persists only while the control application runs. */
    ULOG_WARNING("DISPLAY: PAUSED - press UP+DOWN to resume, "
                 "otherwise will resume on next scheduled window");

    /* Tell the ESP32 so it can publish the event to /command/response. */
    UART_SendKeypadAck(0x02U, CMD_ACK_STATUS_APPLIED);

    /* Repaint so the panel shows PAUSED instead of the old screen. */
    Display_Refresh(DISP_REFRESH_FULL);
}

/* ========================================================================= */
static void Display_HandleCommand(DisplayMsg_t *msg)
{
    /* Trace: proves on the console that a key made it from KeypadTask
     * through the queue to the display task (and which screen was shown). */
    ULOG_INFO("Display: cmd=%u screen=%u",
              (unsigned)msg->cmd, (unsigned)current_screen);

    /* Every command here came from the keypad, so it is a keypress: hold the
     * panel awake for a while. Done before anything else, so that the E-stop
     * below has a lit panel to draw its effect on. */
    if (msg->cmd != DISP_CMD_REFRESH) {
        Display_NoteKeyActivity();

        /* Bring it up now rather than at the next live update. The check is up
         * to 250 ms away, and a screen that comes up after you have already let
         * go of the key feels broken even when it is only a quarter second. */
        if ((panel_asleep != 0U) && (Display_ShouldBeOn(&clock_now) != 0U)) {
            Display_SetPanelSleep(0U);
        }
    }

    if (msg->cmd == DISP_CMD_REFRESH)
    {
        Display_Refresh(DISP_REFRESH_FULL);
        return;
    }

    /*
     * A pending emergency stop owns the panel. ENTER is the save; everything
     * else is a cancel. It is handled before the gesture switch below because
     * a request is not a key gesture of its own - the operator is answering a
     * question, and no normal screen navigation should be possible until they
     * have answered it.
     */
    if (estop_confirm_pending != 0U)
    {
        if (msg->cmd == DISP_CMD_ENTER)
        {
            Display_LatchEmergencyStop();
            Display_Refresh(DISP_REFRESH_FULL);
        }
        else if (msg->cmd == DISP_CMD_ESTOP)
        {
            /* The ENTER hold is the unconfirmed, immediate stop. Somebody who
             * reaches for that while the question is up wants the motors
             * stopped now, not a latched stop saved - so give them exactly
             * that and drop the request. */
            estop_confirm_pending = 0U;
            Display_EmergencyStop();
        }
        else
        {
            estop_confirm_pending = 0U;
            ULOG_INFO("DISPLAY: emergency stop cancelled");
            Display_Refresh(DISP_REFRESH_FULL);
        }
        return;
    }

    /*
     * The held gestures are handled before anything else. They have to be: the
     * gesture that stops the motors has to work from whatever screen the panel
     * happens to be showing, and the two config gestures have to work from
     * anywhere so an operator can go straight into the settings or straight
     * back out of them.
     */
    switch (msg->cmd)
    {
    case DISP_CMD_ESTOP:
        Display_EmergencyStop();
        return;

    case DISP_CMD_PAUSE:
        /* PREV+NEXT held: slow-stop and show PAUSED. Not latched like E-STOP -
         * the schedule resumes when UP+DOWN clears it, and the settings are
         * never touched. */
        Display_PauseFeed();
        return;

    case DISP_CMD_CONFIG:
        if (config_mode != 0U)
        {
            Display_LeaveConfigMode();
        }
        else
        {
            Display_EnterConfigMode();
        }
        Display_Refresh(DISP_REFRESH_FULL);
        return;

    case DISP_CMD_CONFIG_EXIT:
        /* One chord, two situations: leave config mode if there is one to leave,
         * otherwise clear a latched emergency stop. Held from anywhere, so it
         * has to answer for every screen rather than assume where it landed.
         * Config mode is checked first because the two can be true at the same
         * time - the stop can be latched while settings are being edited - and
         * leaving an edit is the thing the operator asked for by being in it. */
        if (config_mode != 0U) {
            Display_LeaveConfigMode();
            Display_Refresh(DISP_REFRESH_FULL);
            return;
        }

        if (estop_mode != 0U) {
            Display_ClearEmergencyStop();
            Display_Refresh(DISP_REFRESH_FULL);
            return;
        }

        /* Also clear a paused feed if active. This is the resume action: it
         * only re-enables START, so the feeder still waits for its scheduled
         * window rather than restarting the auger on the keypress. */
        if (g_feed_paused != 0U) {
            g_feed_paused = 0U;
            pause_mode    = 0U;
            ULOG_INFO("DISPLAY: pause cleared - back on schedule");

            /* Resume is a START from the panel: report it to /command/response. */
            UART_SendKeypadAck(0x01U, CMD_ACK_STATUS_APPLIED);

            Display_Refresh(DISP_REFRESH_FULL);
            return;
        }

        ULOG_INFO("Display: exit ignored - not in config mode, no latched stop");
        return;

    case DISP_CMD_ESTOP_LATCH:
        Display_RequestEmergencyStop();
        return;

    default:
        break;
    }

    /*
     * Everything below is config-mode only.
     *
     * Outside config mode the display is a status screen: HOME, showing what
     * the feeder is doing. NEXT and PREV have nowhere to go and UP / DOWN have
     * nothing to change, so they are ignored rather than made to do something
     * plausible - a key that does something on a status screen is a key that
     * can be hit by whatever is leaning on the panel.
     */
    if (config_mode == 0U)
    {
        return;
    }

    switch (msg->cmd)
    {
    case DISP_CMD_NEXT:
        Screen_Move(1);
        Display_Refresh(DISP_REFRESH_FULL);          /* new page: full repaint */
        break;

    case DISP_CMD_PREV:
        Screen_Move(-1);
        Display_Refresh(DISP_REFRESH_FULL);
        break;

    case DISP_CMD_UP:
        Display_Adjust(1);
        Display_Refresh(DISP_REFRESH_PARTIAL);          /* only the changed line repaints */
        break;

    case DISP_CMD_DOWN:
        Display_Adjust(-1);
        Display_Refresh(DISP_REFRESH_PARTIAL);
        break;

    case DISP_CMD_ENTER:
        /* ENTER is the save key. Outside config mode there is nothing to save
         * and it does nothing: the long hold of the same key is the emergency
         * stop, and Keypad_task decides between them - it only posts this
         * command for a press that was released before the stop threshold, so
         * a save can never be the first half of a stop.
         *
         * Logged rather than repainted when there is no config mode open: the
         * screen is already correct, and a flash of "SAVED" here would claim a
         * write that did not happen. */
        if (config_mode == 0U)
        {
            ULOG_INFO("Display: save ignored - not in config mode");
            return;
        }
        Display_Save();        /* does its own rendering, stays on the page */
        break;

    default:
        break;
    }
}

/* ========================================================================= */
/* Full repaint: clear the panel and forget every cached line.               */
/* ========================================================================= */
static void Display_Render(void)
{
    /*
     * Wipe, then forget every cache that skips an unchanged redraw.
     *
     * The clock sample is not taken here: Display_DrawCurrentScreen() takes it
     * once, after the caches have been reset, and every screen draws from that
     * one sample.
     */
    NV3030_Clear(NV3030_BLACK);
    memset(line_cache, 0, sizeof(line_cache));
    memset(line_cache_valid, 0, sizeof(line_cache_valid));

    /* The panel has just been wiped, so anything that skips drawing an
     * unchanged string must be told the screen is empty - otherwise the clock
     * would not reappear after a full repaint. */
    clock_cache[0] = '\0';

    /* The wipe cleared the ESP link indicator, so the next paint must draw it
     * even if the link state has not changed. */
#if DISPLAY_ESP_BADGE
    esp_status_cache = ESP_STATUS_NONE;
#endif

    /* Same for the idle rotation: it is not cached against anything, so it is
     * restarted from the first line instead of carrying on wherever it had got
     * to. A repaint is a response to something the operator just did, and the
     * first line is the one they acted on. */
    idle_index = 0U;
    idle_tick  = osKernelGetTickCount();

    Display_DrawCurrentScreen();
}

/* ========================================================================= */
/* Partial repaint: keeps the cache, so unchanged lines are untouched.       */
/* ========================================================================= */
static void Display_Update(void)
{
    Display_DrawCurrentScreen();
}

/* ========================================================================= */
/* Frame                                                                      */
/* ========================================================================= */
/*
 * A screen is a frame: an ordered set of rows, each carrying the cache slot it
 * owns, the y it sits on, its colour and its text.
 *
 * This is the single place a screen is described. Display_BuildFrame() fills
 * one frame from the current state, Display_PaintFrame() is the only caller of
 * Display_Line() in the file, and Display_Refresh() is the only way a frame
 * reaches the glass.
 *
 * Every frame carries every row its screen owns, including the ones that are
 * empty. Display_Line() skips an unchanged string, so an empty row costs
 * nothing after the first wipe - and a row that stops being wanted is blanked
 * instead of being left behind.
 */
#define DISP_FRAME_ROWS  4U

typedef struct
{
    DispLine_t line;                    /* cache slot                    */
    uint16_t   x;                       /* text start x                  */
    uint16_t   y;                       /* row position                  */
    uint16_t   color;                   /* foreground                    */
    uint16_t   cell_w;                  /* per-character cell width      */
    uint16_t   cell_h;                  /* per-character cell height     */
    uint8_t    bold;                    /* synthetic bold passes         */
    char       text[DISP_LINE_CACHE_LEN];
} DisplayRow_t;

typedef struct
{
    DisplayRow_t row[DISP_FRAME_ROWS];
    uint8_t      count;
} DisplayFrame_t;

static void Display_FrameRowSized(DisplayFrame_t *frame, DispLine_t line,
                                  uint16_t x, uint16_t y, uint16_t color,
                                  const char *text, uint16_t cell_w,
                                  uint16_t cell_h, uint8_t bold)
{
    DisplayRow_t *row;

    if (frame->count >= DISP_FRAME_ROWS)
    {
        return;
    }

    row = &frame->row[frame->count++];
    row->line   = line;
    row->x      = x;
    row->y      = y;
    row->color  = color;
    row->cell_w = cell_w;
    row->cell_h = cell_h;
    row->bold   = bold;
    strncpy(row->text, text, DISP_LINE_CACHE_LEN - 1U);
    row->text[DISP_LINE_CACHE_LEN - 1U] = '\0';
}

/* Configuration pages keep their original cell size and left alignment. */
static void Display_FrameRow(DisplayFrame_t *frame, DispLine_t line,
                             uint16_t y, uint16_t color, const char *text)
{
    Display_FrameRowSized(frame, line, g_layout.text.x, y, color, text,
                          g_layout.text.cell_w, g_layout.text.cell_h,
                          g_layout.text.bold);
}

/* HOME uses large Font32 cells and centers each short string horizontally. */
static void Display_FrameHomeRowSized(DisplayFrame_t *frame, DispLine_t line,
                                      uint16_t y, uint16_t color,
                                      const char *text, uint16_t cell_w,
                                      uint16_t cell_h, uint8_t bold)
{
    uint32_t text_width = (uint32_t)strlen(text) * cell_w;

    /* The decimal character uses a narrower cell when drawing the large KG
     * value (for example "1.5"). Center using that compact width as well. */
    if ((line == LINE_HOME_PERCENT) &&
        (cell_w == DISP_HOME_NUMBER_CELL_W) &&
        (strchr(text, '.') != NULL))
    {
        text_width -= (cell_w - DISP_HOME_DECIMAL_CELL_W);
    }

    uint16_t x = (text_width < NV3030_WIDTH)
                     ? (uint16_t)((NV3030_WIDTH - text_width) / 2U)
                     : 0U;

    Display_FrameRowSized(frame, line, x, y, color, text,
                          cell_w, cell_h, bold);
}

static void Display_FrameHomeRow(DisplayFrame_t *frame, DispLine_t line,
                                 uint16_t y, uint16_t color, const char *text)
{
    Display_FrameHomeRowSized(frame, line, y, color, text,
                              DISP_HOME_CELL_W, DISP_HOME_CELL_H,
                              DISP_HOME_BOLD);
}

/*
 * Build the whole screen as one frame.
 *
 * Every string the panel can show is formatted here and nowhere else. The
 * only thing outside this function that produces text is the clock, which is
 * drawn as part of the same paint by Display_PaintFrame().
 */
static void Display_BuildFrame(DisplayFrame_t *frame)
{
    char    text[DISP_LINE_CACHE_LEN];
    uint8_t prompt = (estop_confirm_pending != 0U) ? 1U : 0U;

    frame->count = 0U;

    if (current_screen == SCREEN_HOME)
    {
        /* HOME content occupies the same central area and rotates as a group.
         * The current-reading row is intentionally not shown. */
        if (prompt != 0U)
        {
            /* Keep the longer emergency prompt at the base font so it remains
             * readable; normal HOME values alone use the 3x scale. */
            Display_FrameRow(frame, LINE_HOME_TOP, g_layout.home.first_y,
                             NV3030_RED, "E-STOP?");
            Display_FrameRow(frame, LINE_HOME_PERCENT, g_layout.home.second_y,
                             NV3030_YELLOW, "SAVE?");
        }
        else if (estop_mode != 0U)
        {
            Display_FrameRow(frame, LINE_HOME_TOP, g_layout.home.first_y,
                             NV3030_RED, "E-STOP");
            Display_FrameRow(frame, LINE_HOME_PERCENT, g_layout.home.second_y,
                             NV3030_RED, "STOPPED");
        }
        else if (pause_mode != 0U)
        {
            /* Paused feed: same takeover as E-STOP, different wording and
             * colour so the two are not confused at a glance. */
            Display_FrameRow(frame, LINE_HOME_TOP, g_layout.home.first_y,
                             NV3030_YELLOW, "PAUSED");
            Display_FrameRow(frame, LINE_HOME_PERCENT, g_layout.home.second_y,
                             NV3030_CYAN, "RESUME");
        }
        else
        {
            char top[DISP_LINE_CACHE_LEN];
            char bottom[DISP_LINE_CACHE_LEN];
            uint16_t top_color;
            uint16_t bottom_color;

            Display_FormatIdleRows(top, (uint8_t)sizeof(top),
                                   bottom, (uint8_t)sizeof(bottom),
                                   &top_color, &bottom_color);

            /* Always keep the unit on the top row and the changing number on
             * the bottom row. Use the same HOME cell dimensions for every value,
             * including 100%, so the layout never jumps when the sensor changes. */
            Display_FrameHomeRow(frame, LINE_HOME_TOP,
                                 g_layout.home.first_y, top_color, top);
            if (idle_index == IDLE_LINE_NEXT)
            {
                /* NEXT can be as long as 86400S (six characters). Keep its
                 * full 96-pixel height but use 38-pixel cells so it fits. */
                Display_FrameHomeRowSized(frame, LINE_HOME_PERCENT,
                                          g_layout.home.second_y, bottom_color,
                                          bottom, DISP_HOME_NEXT_CELL_W,
                                          DISP_HOME_NUMBER_CELL_H,
                                          DISP_HOME_NUMBER_BOLD);
            }
            else
            {
                Display_FrameHomeRowSized(frame, LINE_HOME_PERCENT,
                                          g_layout.home.second_y, bottom_color,
                                          bottom, DISP_HOME_NUMBER_CELL_W,
                                          DISP_HOME_NUMBER_CELL_H,
                                          DISP_HOME_NUMBER_BOLD);
            }
        }

    }
    else if (prompt != 0U)
    {
        /* The settings-page emergency-stop question. It keeps the three rows
         * the page normally owns, so a partial repaint cannot leave a setting
         * showing underneath the question. */
        Display_FrameRow(frame, LINE_TITLE, g_layout.cfg.title_y,
                         NV3030_RED, "E-STOP?");
        Display_FrameRow(frame, LINE_LABEL, g_layout.cfg.label_y,
                         NV3030_CYAN, "CONFIRM");
        Display_FrameRow(frame, LINE_VALUE, g_layout.cfg.value_y,
                         NV3030_YELLOW, "SAVE?");
    }
    else if (pause_mode != 0U)
    {
        /* Settings-page variant of PAUSED. Normally unreachable because the
         * pause leaves config mode, but drawn anyway so a pause arriving while
         * a page is up can never leave a setting showing under the message. */
        Display_FrameRow(frame, LINE_TITLE, g_layout.cfg.title_y,
                         NV3030_YELLOW, "PAUSED");
        Display_FrameRow(frame, LINE_LABEL, g_layout.cfg.label_y,
                         NV3030_CYAN, "FEED STOP");
        Display_FrameRow(frame, LINE_VALUE, g_layout.cfg.value_y,
                         NV3030_GREEN, "RESUME");
    }
    else
    {
        /* A settings page: CONFIG on top, then label + index, then value. */
    	/* Display mode name based on entry combination */
    	const char *mode_text = (config_entered_via == 1U)
    	                            ? "MANUAL"
    	                            : "CONFIG";

    	Display_FrameRow(frame, LINE_TITLE, g_layout.cfg.title_y,
    	                 NV3030_YELLOW, mode_text);

        switch (current_screen)
        {
        case SCREEN_KG:
            /* kg_index really indexes the pellet-size presets (the 3-entry
             * table - see the mapping tables in UartCom_task.c), so this page
             * reads PEL. Only the displayed value changed; the index logic and
             * the duty values sent to the motor are untouched. */
            Display_FrameRow(frame, LINE_LABEL, g_layout.cfg.label_y,
                             NV3030_CYAN, "PEL SIZE");

            /* Show the pellet size as a selection number (1/2/3) rather than
             * the motor duty percentage. The mapping is unchanged:
             *   1 -> 50 %, 2 -> 75 %, 3 -> 95 %  (see CONFIG_KG_DUTY_VALUES) */
            snprintf(text, sizeof(text), "%u",
                     (unsigned)(kg_index + 1U));
            Display_FrameRow(frame, LINE_VALUE, g_layout.cfg.value_y,
                             NV3030_GREEN, text);
            break;

        case SCREEN_PELLET:
            /* Heading only: pellet_index really indexes the kg/hr feed-rate
             * presets (the 80-entry 1..80 kg/hr table - see the mapping
             * tables in UartCom_task.c), so this page reads KG. */
            snprintf(text, sizeof(text), "KG %u/%u",
                     (unsigned)pellet_kg_values[pellet_index],
                     (unsigned)pellet_kg_values[CONFIG_PELLET_COUNT - 1U]);
            Display_FrameRow(frame, LINE_LABEL, g_layout.cfg.label_y,
                             NV3030_CYAN, text);

            /* Show the selected feed rate in kg/hr, not the motor duty. */
            snprintf(text, sizeof(text), "%u KG",
                     (unsigned)pellet_kg_values[pellet_index]);
            Display_FrameRow(frame, LINE_VALUE, g_layout.cfg.value_y,
                             NV3030_GREEN, text);
            break;

        case SCREEN_ON_TIME:
            /* The unit rides on the value row. It used to have a row of its
             * own under the number, which put the unit further from the thing
             * it qualifies than the label above it. */
            Display_FrameRow(frame, LINE_LABEL, g_layout.cfg.label_y,
                             NV3030_CYAN, "ON TIME");

            snprintf(text, sizeof(text), "%lu S",
                     (unsigned long)on_time_sec);
            Display_FrameRow(frame, LINE_VALUE, g_layout.cfg.value_y,
                             NV3030_GREEN, text);
            break;

        case SCREEN_OFF_TIME:
            Display_FrameRow(frame, LINE_LABEL, g_layout.cfg.label_y,
                             NV3030_CYAN, "OFF TIME");

            snprintf(text, sizeof(text), "%lu S",
                     (unsigned long)off_time_sec);
            Display_FrameRow(frame, LINE_VALUE, g_layout.cfg.value_y,
                             NV3030_GREEN, text);
            break;

        case SCREEN_START_TIME:
            Display_FrameRow(frame, LINE_LABEL, g_layout.cfg.label_y,
                             NV3030_CYAN, "START");

            /* WINDOW_STEP_MIN (5 min) steps, so the value is always a
             * multiple of the step and it does not need saying. */
            snprintf(text, sizeof(text), "%02u:%02u",
                     (unsigned)(start_min / 60U),
                     (unsigned)(start_min % 60U));
            Display_FrameRow(frame, LINE_VALUE, g_layout.cfg.value_y,
                             NV3030_GREEN, text);
            break;

        case SCREEN_STOP_TIME:
            Display_FrameRow(frame, LINE_LABEL, g_layout.cfg.label_y,
                             NV3030_CYAN, "STOP");

            snprintf(text, sizeof(text), "%02u:%02u",
                     (unsigned)(stop_min / 60U),
                     (unsigned)(stop_min % 60U));
            Display_FrameRow(frame, LINE_VALUE, g_layout.cfg.value_y,
                             NV3030_GREEN, text);
            break;

        default:
            break;
        }
    }

    /* Configuration pages retain the SAVED toast. HOME's middle information
     * band is reserved for the rotating feed/next-start values. */
    if (current_screen != SCREEN_HOME)
    {
        Display_FrameRow(frame, LINE_SAVED, g_layout.home.toast_y,
                         NV3030_GREEN,
                         (save_confirmed != 0U) ? "SAVED" : "");
    }
}

/* Paint a frame: every row first, then the clock on the bottom row. This is
 * the only place Display_Line() is called. */
static void Display_PaintFrame(const DisplayFrame_t *frame)
{
    uint8_t i;
    uint8_t redraw[LINE_COUNT] = {0U};

    /* Clear every old/new rectangle first. This two-pass approach matters for
     * the compact 100% layout: its second line moves up and shrinks, and must
     * not erase the first line when the display rotates to kilograms or back. */
    for (i = 0U; i < frame->count; i++)
    {
        const DisplayRow_t *row = &frame->row[i];

        if (Display_LineNeedsRedraw(row->line, row->x, row->y, row->text,
                                    row->color, row->cell_w, row->cell_h,
                                    row->bold) != 0U)
        {
            redraw[row->line] = 1U;
            Display_LineClearOldAndNew(row->line, row->x, row->y,
                                       row->cell_h);
        }
    }

    /* Draw only after all clears have completed, so one changed row cannot
     * wipe another row's freshly painted pixels. */
    for (i = 0U; i < frame->count; i++)
    {
        const DisplayRow_t *row = &frame->row[i];

        if (redraw[row->line] != 0U)
        {
            Display_LinePaint(row->line, row->x, row->y, row->text,
                              row->color, row->cell_w, row->cell_h,
                              row->bold);
        }
    }

    /* Always restore the bottom status row after content, on HOME and CONFIG. */
    Display_DrawStatusRow(&clock_now);
}

/* Build and paint, without taking a new clock sample: for callers that have
 * just sampled (the live update, which needs the clock to decide sleep). */
static void Display_PaintCurrent(void)
{
    DisplayFrame_t frame;

    Display_BuildFrame(&frame);
    Display_PaintFrame(&frame);
}

/*
 * The one paint pipeline: sample the clock once, build the whole frame, paint
 * it. Every screen goes through here, so no screen can forget the clock row or
 * draw a line the frame does not describe.
 */
static void Display_DrawCurrentScreen(void)
{
    Display_SampleClock(osKernelGetTickCount());
    Display_PaintCurrent();
}

/* ========================================================================= */
/* Periodic refresh.                                                          */
/*                                                                           */
/* Four times a second: take a clock sample, feed the accounting, decide      */
/* whether the panel should be lit, and only then draw.                        */
/* ========================================================================= */
static void Display_LiveUpdate(void)
{
    static uint32_t last_tick = 0;
    uint32_t now = osKernelGetTickCount();

    if ((now - last_tick) < DISP_LIVE_MS)
        return;

    last_tick = now;

    /*
     * The latch also changes outside this task: the app's STOP latches it, and
     * an explicit START from the app or the wired link clears it. Keep the
     * panel's copy in step, or EMERGENCY STOP would either outlive the state it
     * describes or fail to appear when the feeder was stopped from the phone.
     *
     * A latch arriving from elsewhere takes the panel the same way a confirmed
     * one does: out of config mode and onto the one line that says why the
     * auger is not turning. A clear never changes the screen the operator is on.
     */
    if ((estop_mode == 0U) && (g_estop_latched != 0U))
    {
        estop_mode = 1U;
        estop_confirm_pending = 0U;

        if (config_mode != 0U)
        {
            Display_LeaveConfigMode();
            ULOG_WARNING("Display: config mode left - E-STOP latched elsewhere");
        }

        ULOG_WARNING("Display: E-STOP latched elsewhere - showing EMERGENCY STOP");
        Display_Refresh(DISP_REFRESH_FULL);
    }
    else if ((estop_mode != 0U) && (g_estop_latched == 0U))
    {
        estop_mode = 0U;
        ULOG_INFO("Display: E-STOP cleared elsewhere - back on the schedule");
        Display_Refresh(DISP_REFRESH_FULL);
    }

    /*
     * The pause flag also changes outside this task: the app's PAUSE sets it
     * and a START clears it. Mirror it here so the PAUSED screen appears and
     * disappears with the state, exactly as EMERGENCY STOP does above.
     */
    if ((pause_mode == 0U) && (g_feed_paused != 0U))
    {
        pause_mode = 1U;

        if (config_mode != 0U)
        {
            Display_LeaveConfigMode();
            ULOG_WARNING("Display: config mode left - pause raised elsewhere");
        }

        ULOG_WARNING("Display: feed paused elsewhere - showing PAUSED");
        Display_Refresh(DISP_REFRESH_FULL);
    }
    else if ((pause_mode != 0U) && (g_feed_paused == 0U))
    {
        pause_mode = 0U;
        ULOG_INFO("Display: pause cleared elsewhere - back on the schedule");
        Display_Refresh(DISP_REFRESH_FULL);
    }

    /* A verified config save is about to reset the unit. Flush today's total
     * while the reset delay still leaves time - the minute that is invisible on
     * a normal power cut would otherwise be lost on every remote save. The
     * helper is a no-op if EEPROM already matches. */
    if (g_config_reboot_pending != 0U)
    {
        Display_PersistDelivered();
    }

    /*
     * Sampled before the sleep decision, and on every screen, whatever the
     * panel is doing. Two things depend on it happening even when nothing will
     * be drawn: the feed accounting (a screen that is off must not stop the
     * feeder being counted) and the sleep decision itself.
     */
    Display_SampleClock(now);

    if (Display_ShouldBeOn(&clock_now) == 0U) {
        Display_SetPanelSleep(1U);
        return;                     /* asleep: no repaint, no SPI traffic */
    }

    Display_SetPanelSleep(0U);

    if (current_screen == SCREEN_HOME) {
        /* Picks up UART driven config changes while showing the clock */
        Display_SyncFromConfig();
    }

    /* One frame, built from the state above and painted in one pass. The
     * clock was sampled before the sleep decision, so this does not read the
     * RTC a second time. */
    Display_PaintCurrent();
}

/*
 * Read the RTC once, in the only order that is legal, and fill in everything the
 * panel needs from it.
 *
 * Reading the time register locks the calendar shadow registers until the date
 * register is read - that is the hardware keeping time and date consistent for
 * a reader that wants both. This task wants both (the clock on the bottom row,
 * and the interval countdowns in the middle), and it is also the task that
 * reads the clock most often, so if it ever stopped reading the date it would
 * be the one leaving the shadow locked and the clock would sit showing the same
 * second until some other task happened to read the date.
 *
 * So: read both, in that order, every time. Same pair, same order as
 * Telemetry_task.
 */
static void Display_ReadClock(DisplayClock_t *clk)
{
    RTC_TimeTypeDef rtc_time;
    RTC_DateTypeDef rtc_date;

    HAL_RTC_GetTime(&hrtc, &rtc_time, RTC_FORMAT_BIN);
    HAL_RTC_GetDate(&hrtc, &rtc_date, RTC_FORMAT_BIN);

    clk->hours      = rtc_time.Hours;
    clk->minutes    = rtc_time.Minutes;
    clk->sec_of_day = ((uint32_t)rtc_time.Hours * 3600U) +
                      ((uint32_t)rtc_time.Minutes * 60U) +
                      (uint32_t)rtc_time.Seconds;
    clk->day_serial = ((uint32_t)rtc_date.Year * 10000U) +
                      ((uint32_t)rtc_date.Month * 100U) +
                      rtc_date.Date;
}

/*
 * Take one clock sample and let the feed accounting have it.
 *
 * Called from every repaint of every screen, not just from the idle screen.
 * That is the whole reason it is separate: the auger keeps turning while
 * somebody is in config mode, and if the count of today's feed time were only
 * updated when HOME happened to be on screen, a feed that started and finished
 * during a long config session would be missed entirely - both edges gone, the
 * running flag stale, and the panel quietly under-reporting the day.
 */
static void Display_SampleClock(uint32_t now)
{
    Display_ReadClock(&clock_now);
    Display_UpdateFeedState(now, &clock_now);
}

/*
 * Bottom row: the clock on the left and the ESP/cloud status badge on the right.
 *
 * This function is called unconditionally by Display_PaintFrame(), so both
 * items appear on HOME, every configuration page, and the emergency prompt.
 * Both use the original native Font32 character size (23 x 32 pixels), which
 * is the same size used for the earlier time/date text. The HOME-only 3x scale
 * never affects this status row.
 *
 * HOME's large two-line card ends at y=183; configuration content ends at
 * y=184. Both leave a gap before the status row at y=200.
 */
static void Display_DrawStatusRow(const DisplayClock_t *clk)
{
    char text[DISP_LINE_CACHE_LEN];

    /*
     * Clock pinned to the bottom-left.
     *
     * Hours and minutes only - no seconds. A seconds field here would be the
     * one thing on the panel that changes faster than anyone can usefully read
     * it, and redrawing the whole clock 60 times a minute to show it is not
     * worth the SPI traffic on a 320-row GRAM. It also makes the readout
     * readable from further away, which is what this row is for.
     *
     * It is drawn directly rather than through Display_Line() because it has
     * its own change detection and its own native cell size.
     */
    snprintf(text, sizeof(text), "%02u:%02u", clk->hours, clk->minutes);
    Display_DrawHomeClock(text);

    /* Keep the ESP/cloud indicator at the bottom-right, beside the clock. */
#if DISPLAY_ESP_BADGE
    Display_DrawEspStatus();
#else
    /* Display_DrawCurrentTaken(); -- current mA readout disabled */
#endif

}

/*
 * Bottom-left clock, drawn directly at Font32's native 23 x 32. Change-
 * detected: the frame pipeline runs four times a second while the displayed
 * time only changes once a minute, so skipping the unchanged redraw is what
 * keeps the clock from being wiped and redrawn - and therefore visibly
 * flickering - on every single frame.
 *
 * An unchanged string is safe proof that the pixels are still on the glass:
 * content-row clears cannot reach this band because Display_LineClearOldAndNew()
 * clips them at g_layout.status.y, and every path that wipes the whole panel
 * (Display_Render(), the panel sleep/wake transition, boot) empties
 * clock_cache first, so a full repaint always draws the clock again.
 */
static void Display_DrawHomeClock(const char *text)
{
    const uint16_t y   = g_layout.status.y;
    const uint16_t len = (uint16_t)strlen(text);

    /* Nothing changed since the last paint: leave the glass untouched. */
    if ((clock_cache[0] != '\0') &&
        (strncmp(clock_cache, text, CLOCK_CACHE_LEN) == 0))
    {
        return;
    }

    strncpy(clock_cache, text, CLOCK_CACHE_LEN - 1U);
    clock_cache[CLOCK_CACHE_LEN - 1U] = '\0';

    /* Wipe only the clock's half of the row: the wipe starts at the clock's
     * own inset and is one gap wider than the text, so a shorter time leaves
     * no residue and nothing to the right of the gap is touched. */
    NV3030_FillRectangle(g_layout.status.x, y,
                         (uint16_t)((len * g_layout.status.cell_w) +
                                    g_layout.status.gap),
                         g_layout.status.cell_h, NV3030_BLACK);

    NV3030_DrawStringScaled(g_layout.status.x, y, text, &Font32,
                            g_layout.status.cell_w, g_layout.status.cell_h,
                            1U, NV3030_WHITE, NV3030_BLACK);
}

/*
 * Link state, bottom-right of the status row.
 *
 *   GREEN  - ESP32 is sending its 1 Hz status frame and reports AWS up
 *   YELLOW - ESP32 is talking to us, but Wi-Fi/AWS is down
 *   RED    - nothing valid received for ESP_LINK_TIMEOUT_MS
 *
 * All three follow the ESP32's status frame (command 0x07), so the colour
 * tracks a Wi-Fi drop in about a second instead of waiting for the next
 * telemetry ACK - which may be a whole OFF-gap interval, or a long ON
 * interval, away.
 *
 * Link liveness still comes from any valid frame, not only the heartbeat, so
 * a unit whose ESP32 has older firmware (no 0x07) keeps the old two-state
 * green/red behaviour: Telemetry_CloudUp() falls back to the ACK flag.
 *
 * Drawn directly rather than through Display_Line(): that wipes the whole row
 * and left-aligns, and this row is shared with the clock. Right-aligned with
 * the clock's own inset so the two halves look like one row.
 *
 * Change-detected. The panel repaints four times a second and the link state
 * changes far less often, so SPI is only touched when the colour changes;
 * Display_Render() resets the cache after a wipe so the indicator always comes
 * back on a full repaint.
 *
 * Enabled: see DISPLAY_ESP_BADGE above.
 */
#if DISPLAY_ESP_BADGE
#define ESP_STATUS_TEXT  "ESP"

static void Display_DrawEspStatus(void)
{
    const uint16_t len   = (uint16_t)(sizeof(ESP_STATUS_TEXT) - 1U);
    const uint16_t width = (uint16_t)(len * g_layout.status.cell_w);
    const uint16_t x      = (uint16_t)(NV3030_WIDTH - width - g_layout.status.x);
    const uint16_t y     = g_layout.status.y;
    uint8_t  state;
    uint16_t color;

    if (Telemetry_EspConnected() != 0U)
    {
        state = 1U;                     /* Wi-Fi connected          */
        color = NV3030_GREEN;
    }
    else
    {
        state = 0U;                     /* not connected            */
        color = NV3030_RED;
    }

    /* Change-detected, like the clock beside it: the panel repaints four
     * times a second and the link state changes far less often, so SPI is
     * only touched when the state changes. Display_Render() empties
     * esp_status_cache after a wipe so a full repaint always draws it. */
    if (esp_status_cache == state)
    {
        return;
    }

    esp_status_cache = state;

    NV3030_FillRectangle(x, y, width, g_layout.status.cell_h, NV3030_BLACK);
    /* Match the clock: native Font32 cell dimensions and the same bold pass. */
    NV3030_DrawStringScaled(x, y, ESP_STATUS_TEXT, &Font32,
                            g_layout.status.cell_w, g_layout.status.cell_h,
                            1U, color, NV3030_BLACK);
}
#endif

/*
 * Are the motors running?
 *
 * Either commanded or still coasting counts as running. target_rpm is what the
 * auger was asked to do and current_rpm is what it is still doing, and the
 * feed has not really finished while the shaft is still turning - counting the
 * ramp-down as feed time would put a second or two of coasting into today's
 * total on every single feed.
 */
static uint8_t Display_MotorsRunning(void)
{
    return (uint8_t)((gMotor1.target_rpm != 0U) || (gMotor2.target_rpm != 0U) ||
                     (gMotor1.current_rpm != 0U) || (gMotor2.current_rpm != 0U));
}

#if 0   /* Current mA readout disabled: not called from Display_DrawStatusRow() */
static void Display_DrawCurrentTaken(void)
{
    static uint8_t last_mA = 0xFFU;
    uint16_t mA = gSensorData.current_mA;
    char txt[8U];   /* "9999mA" + NUL; the old 6-byte buffer cut off the "A" */

    /* Only update once per second to reduce SPI traffic */
    if ((osKernelGetTickCount() - current_update_tick) < 1000U)
        return;
    current_update_tick = osKernelGetTickCount();

    if (mA == last_mA)
        return;
    last_mA = mA;

    /* Format: "1234mA" or "0mA" or "---mA" if invalid */
    if (mA > 9999U) {
        mA = 9999U;
    }
    snprintf(txt, sizeof(txt), "%4u%smA", (unsigned)mA, "");

    const uint16_t len   = (uint16_t)strlen(txt);
    const uint16_t width = (uint16_t)(len * g_layout.status.cell_w);
    const uint16_t x     = (uint16_t)(NV3030_WIDTH - width - g_layout.status.x);
    const uint16_t y     = g_layout.status.y;

    NV3030_FillRectangle(x, y, width, g_layout.status.cell_h, NV3030_BLACK);
    NV3030_DrawStringScaled(x, y, txt, &Font32,
                            g_layout.status.cell_w, g_layout.status.cell_h,
                            1U, NV3030_WHITE, NV3030_BLACK);
}
#endif

/* The configured window, in seconds since midnight. */
static void Display_WindowSecs(uint32_t *open_sec,
                               uint32_t *close_sec)
{
    *open_sec = ((uint32_t)g_eeprom_config.start_hour * 3600U) +
                ((uint32_t)g_eeprom_config.start_minute * 60U);

    *close_sec = ((uint32_t)g_eeprom_config.stop_hour * 3600U) +
                 ((uint32_t)g_eeprom_config.stop_minute * 60U);
}

/*
 * The next feed is this one's end plus the configured gap.
 *
 * Anchored to the observed feed rather than to the schedule on purpose: it is
 * what keeps the countdown honest when whoever starts the feed is not
 * punctual. If the result lands past today's window close then there is no
 * successor today, and the next feed is tomorrow's window open - which is
 * stored as open + 86400, i.e. past midnight, so nothing here has to know what
 * day it is.
 */
static void Display_SetNextFeedFrom(uint32_t start_sec)
{
	uint32_t open_sec;
	uint32_t close_sec;

    Display_WindowSecs(&open_sec, &close_sec);

    /* While a feed is running, estimate the next start from its observed
     * start plus the configured ON and OFF durations. The actual motor-stop
     * edge below re-anchors the countdown to stop_time + OFF duration. */
    next_feed_sec = (uint32_t)start_sec +
                    g_eeprom_config.on_time_sec +
                    g_eeprom_config.off_time_sec;

    if ((close_sec <= open_sec) || (next_feed_sec > (uint32_t)close_sec))
    {
        next_feed_sec = (uint32_t)open_sec + 86400U;
    }
}

/*
 * The OFF countdown begins when the motor actually becomes idle.
 * For example, ON=10 s and OFF=20 s: when the 10-second run ends,
 * next_feed_sec is set to the stop time + 20 seconds, so HOME shows 20S
 * and counts down to 0S. This avoids assuming that the motor stopped at
 * exactly start_time + configured ON time.
 */
static void Display_SetNextFeedAfterStop(uint32_t stop_sec)
{
	uint32_t open_sec;
	uint32_t close_sec;

    Display_WindowSecs(&open_sec, &close_sec);

    /* The OFF duration is meaningful even when the daily window has not
     * been configured. In that case, count the configured OFF seconds from
     * the actual stop time without applying a window boundary. */
    next_feed_sec = (uint32_t)stop_sec + g_eeprom_config.off_time_sec;

    if (close_sec > open_sec)
    {
        /* Do not schedule another ON interval beyond today's permitted window. */
        if (next_feed_sec > (uint32_t)close_sec)
        {
            next_feed_sec = (uint32_t)open_sec + 86400U;
        }
    }
}

/*
 * Keep next_feed_sec pointing at a time in the future.
 *
 * Two things can leave it in the past: a feed that never came (nobody started
 * the auger), and the end of the day's window. A missed run is skipped a whole
 * number of cycles at once rather than one per poll - with a two second cycle
 * and an hour of missed feeds, one per poll would take the better part of an
 * hour to catch up and the countdown would sit reading a time in the past the
 * whole time. Once today's window is spent the count jumps to tomorrow's open,
 * which is always in the future, so this returns rather than looping.
 */
static void Display_AdvanceNextFeed(uint32_t now_sec)
{
	uint32_t open_sec;
	uint32_t close_sec;
    uint32_t cycle;

    Display_WindowSecs(&open_sec, &close_sec);

    /* A window that does not advance (unset, or close <= open) has no schedule
     * to count down to. Leave next_feed_sec invalid so the panel says so
     * instead of counting down to a feed that is never coming. */
    if (close_sec <= open_sec)
    {
        if (off_countdown_active == 0U)
        {
            next_feed_sec = 0xFFFFFFFFU;
        }
        return;
    }

    /* While waiting for the next real motor-start event, keep the target
     * fixed. The formatter will show 0S if the OFF interval expires before
     * the motor actually starts; it must not silently jump to another cycle. */
    if (off_countdown_active != 0U)
    {
        return;
    }

    if (next_feed_sec == 0xFFFFFFFFU)
    {
        /* Nothing observed yet: the window open time is the only thing known. */
        next_feed_sec = open_sec;
    }

    cycle = g_eeprom_config.on_time_sec + g_eeprom_config.off_time_sec;
    if (cycle == 0U)
    {
        cycle = 1U;
    }

    if (next_feed_sec <= (uint32_t)now_sec)
    {
        uint32_t behind = (uint32_t)now_sec - next_feed_sec;

        /* +1 lands strictly in the future, so the result never sits in the past
         * waiting for the next poll to move it again. */
        next_feed_sec += ((behind / cycle) + 1U) * cycle;

        if (next_feed_sec > (uint32_t)close_sec)
        {
            next_feed_sec = (uint32_t)open_sec + 86400U;
        }
    }
}

/*
 * Work out what the feeder is doing, from what the motors are actually doing.
 *
 * Three things come out of this: whether the panel is showing the feed state or
 * the idle lines, how long the auger has run today, and when the next feed is
 * due.
 *
 * The feed start is timestamped from the RTC as well as the tick counter. Ticks
 * are only good until the day rolls over, and a feed that starts at 23:59:50
 * finishes on the following day - with a tick-only timestamp the elapsed time
 * would come back as 86400 - the feed would look like it had run for a day.
 */
static void Display_UpdateFeedState(uint32_t now, const DisplayClock_t *clk)
{
    uint8_t running = Display_MotorsRunning();
    uint8_t started  = 0U;

    /* Midnight: the daily total belongs to the day it was fed in, and a feed
     * that crosses midnight is split rather than counted twice or lost. On the
     * first sample after boot the same check decides whether the total read
     * from EEPROM belongs to today or to a day that has already ended. */
    if ((today_seen == 0U) || (today_serial != clk->day_serial))
    {
        /* next_feed_sec stores tomorrow's target as seconds + 86400. When the
         * RTC date rolls over, move that target into the new day's time base. */
        if ((today_seen != 0U) &&
            (next_feed_sec != 0xFFFFFFFFU) &&
            (next_feed_sec >= 86400U))
        {
            next_feed_sec -= 86400U;
        }

        if ((today_seen == 0U) &&
            (delivered_saved_valid != 0U) &&
            (delivered_saved_day == clk->day_serial))
        {
            on_ms_today = delivered_saved_sec * 1000U;
        }
        else
        {
            if (today_seen != 0U)
            {
                ULOG_INFO("DISPLAY: new day, delivered total back to zero");
            }
            on_ms_today = 0U;
        }

        today_serial = clk->day_serial;
        today_seen   = 1U;

        /* The day this total belongs to changed, so EEPROM has to be brought
         * in line before anything else - even when the total itself is zero,
         * because the date is half of the record. */
        delivered_save_now = 1U;

        /* The restored total is drawn on HOME; no separate boot line. */
    }

    if (feed_running_seen == 0U)
    {
        /* First sample after boot: adopt whatever the motors are already doing
         * rather than reporting a feed that started while the panel was off. */
        feed_running_seen = 1U;
        feed_running      = running;
        feed_last_tick    = now;
        if (running != 0U)
        {
            feed_start_sec = clk->sec_of_day;
            /* If the MCU boots while the motor is already running, anchor the
             * next-start countdown to this observed running interval. */
            Display_SetNextFeedFrom(feed_start_sec);
        }
    }
    else if (running != feed_running)
    {
        feed_running = running;

        if (running != 0U)
        {
            /* The motor has actually started: the OFF countdown is complete.
             * Resume the normal HOME information rotation while it runs. */
            off_countdown_active = 0U;
            idle_index = IDLE_LINE_PERCENT;
            idle_tick  = now;

            started        = 1U;
            feed_start_sec = clk->sec_of_day;
            ULOG_INFO("DISPLAY: feed started at %02u:%02u:%02u, ON=%lus "
                      "OFF=%lus", (unsigned)feed_start_sec / 3600U,
                      (unsigned)(feed_start_sec % 3600U) / 60U,
                      (unsigned)(feed_start_sec % 60U),
                      (unsigned long)g_eeprom_config.on_time_sec,
                      (unsigned long)g_eeprom_config.off_time_sec);
        }
        else
        {
            ULOG_INFO("DISPLAY: feed stopped, %lu s fed today",
                      (unsigned long)(on_ms_today / 1000U));

            /* Start and hold the OFF countdown from the actual motor-stop
             * time. ON=10 s / OFF=20 s therefore displays 20S immediately and
             * remains on NEXT for the entire 20-second OFF interval. */
            Display_SetNextFeedAfterStop(clk->sec_of_day);
            off_countdown_active = (next_feed_sec != 0xFFFFFFFFU) ? 1U : 0U;
            idle_index = (off_countdown_active != 0U)
                             ? IDLE_LINE_NEXT : IDLE_LINE_PERCENT;
            idle_tick  = now;

            delivered_save_now = 1U;
        }
    }

    /* Elapsed time is accumulated per poll rather than derived from a change
     * timestamp at each stop: a poll that lands late, or a task preempted for a
     * second, costs the same either way, and this way a reset or a wrap in any
     * tick cannot silently delete a whole feed. */
    if (now > feed_last_tick)
    {
        if (feed_running != 0U)
        {
            on_ms_today += (now - feed_last_tick);
        }
        feed_last_tick = now;
    }

    if (started != 0U)
    {
        Display_SetNextFeedFrom(feed_start_sec);
    }

    Display_AdvanceNextFeed(clk->sec_of_day);

    /*
     * Keep EEPROM within a minute of the panel. The forced flag covers the two
     * moments where waiting would be wrong - a feed ended, or the day rolled
     * over - and the timer covers the rest of a long feed. The helper does
     * nothing when the stored copy already matches, so this is free on idle
     * days.
     */
    if ((delivered_save_now != 0U) ||
        ((now - delivered_save_tick) >= DELIVERED_SAVE_MS))
    {
        Display_PersistDelivered();
        delivered_save_tick = now;
        delivered_save_now  = 0U;
    }
}

/*
 * How full the drum is, as a percentage.
 *
 * The sensor measures the height of feed standing above it, so the reading runs
 * from about 0 (empty) up to DRUM_FULL_MM (full) and the percentage is the
 * reading over that span. There is no zero-offset subtraction: the sensor is
 * looking at the feed, and an empty drum reads low rather than at some
 * calibrated "empty" distance.
 *
 * Clamped at 100, because a sensor that reports out of range reports 1500 mm
 * (Sensor_task.c) and 1500/500 would otherwise put "300%" on the panel.
 * The clamp is what makes an unplugged sensor read as full rather than as an
 * absurd number; the buzzer and the raw DIST line are what say there is
 * something wrong with it.
 */
static uint8_t Display_DrumPercent(void)
{
    uint32_t pct = ((uint32_t)gSensorData.distance_mm * 100U) / DRUM_FULL_MM;

    return (uint8_t)((pct > 100U) ? 100U : pct);
}

/* Estimated delivered quantity based on FEED_GRAMS_PER_HOUR.
 * Format the numeric KG value only; HOME prints "KG" on its second 3x row.
 * Below 10 kg use one decimal place (for example 0.5, 1.5, 9.9). At 10 kg
 * and above, whole kilograms keep the value within three large characters. */
static void Display_FormatDeliveredAmount(char *out, uint8_t out_len)
{
    uint32_t fed_sec  = on_ms_today / 1000U;
    uint32_t fed_hour = fed_sec / 3600U;
    uint32_t grams = (uint32_t)(((uint64_t)fed_sec *
                                 (uint64_t)FEED_GRAMS_PER_HOUR) / 3600U);
    uint32_t tenths_kg;

    /* Preserve the original safety clamp if the RTC date fails to advance. */
    if (fed_hour > 99U)
    {
        grams = 99U * FEED_GRAMS_PER_HOUR;
    }

    tenths_kg = (grams + 50U) / 100U;

    if (tenths_kg < 100U)
    {
        snprintf(out, out_len, "%lu.%lu",
                 (unsigned long)(tenths_kg / 10U),
                 (unsigned long)(tenths_kg % 10U));
    }
    else
    {
        snprintf(out, out_len, "%lu",
                 (unsigned long)((grams + 500U) / 1000U));
    }
}

/*
 * Is now inside the daily window, or close enough to the front of it?
 *
 * The window is start_hour:start_minute to stop_hour:stop_minute. A window
 * whose close is not after its open is treated as "no window configured"
 * rather than as a window that wraps midnight - the same reading
 * Display_AdvanceNextFeed() takes, so the panel and the countdown never
 * disagree about whether the feeder is scheduled at all.
 */
static uint8_t Display_InSchedule(const DisplayClock_t *clk)
{
	uint32_t open_sec;
	uint32_t close_sec;
    uint32_t now = clk->sec_of_day;

    Display_WindowSecs(&open_sec, &close_sec);

    if (close_sec <= open_sec) {
        return 1U;                    /* no usable schedule: stay lit */
    }

    if ((now >= (uint32_t)open_sec) && (now <= (uint32_t)close_sec)) {
        return 1U;                    /* in the window */
    }

    /* Before the window opens, but not so long before that it is not "before
     * feed time" any more. */
    if ((now < (uint32_t)open_sec) &&
        (((uint32_t)open_sec - now) <= DISP_LEADIN_SEC)) {
        return 1U;
    }

    return 0U;
}

/* Should the panel be lit right now? */
static uint8_t Display_ShouldBeOn(const DisplayClock_t *clk)
{
    uint32_t now_tick = osKernelGetTickCount();

    /* A settings page holds the panel awake unconditionally: being halfway
     * through an edit when the glass goes black is not a thing to allow. */
    if (config_mode != 0U) {
        return 1U;
    }

    /* A latched emergency stop holds the panel awake for the same reason, and
     * harder: the whole point of showing EMERGENCY STOP is that somebody can
     * read it, and a feeder that switched its display off outside the feed
     * window would hide the one line that says why it is not feeding. The stop
     * has to be cleared deliberately, so there is nothing to be saved by
     * dimming it. A request waiting for ENTER is kept awake for the same
     * reason - it is a question that has to be answered. */
    if ((estop_mode != 0U) || (estop_confirm_pending != 0U)) {
        return 1U;
    }

    /* A paused feed keeps the panel lit for the same reason: PAUSED is the
     * line that explains why the auger is not turning, so it must not be
     * hidden by the sleep timer outside the feed window. */
    if (pause_mode != 0U) {
        return 1U;
    }

    if (Display_InSchedule(clk) != 0U) {
        return 1U;
    }

    /* Wrap-safe: a zero here means "no keypress pending" and reads as expired,
     * because the tick counter cannot be behind itself. */
    if ((int32_t)(now_tick - wake_until_tick) < 0) {
        return 1U;
    }

    return 0U;
}

/*
 * Switch the panel off, or bring it back.
 *
 * Both transitions wipe the glass first. Waking into whatever was on the GRAM
 * before it went to sleep would flash the last idle line for a moment, and the
 * repaint that follows writes every line anyway.
 *
 * Sleep clears before dropping the backlight rather than after: an LCD showing
 * its last frame with the light gone reads as a dead panel, which is what we
 * are trying to avoid.
 */
static void Display_SetPanelSleep(uint8_t asleep)
{
    if (panel_asleep == asleep) {
        return;
    }

    if (asleep != 0U) {
        NV3030_Clear(NV3030_BLACK);
        NV3030_SetBacklight(0U);
        panel_asleep = 1U;
        ULOG_INFO("DISPLAY: panel off - out of feed time");
        return;
    }

    NV3030_SetBacklight(1U);
    panel_asleep = 0U;
    ULOG_INFO("DISPLAY: panel on");

    /* The glass was just wiped, so the caches that skip unchanged lines have to
     * be told the screen is empty - Display_Render() does exactly that. */
    Display_Refresh(DISP_REFRESH_FULL);
}

/*
 * A key was pressed.
 *
 * Every command that reaches the display comes from the keypad, so there is no
 * need to know which key it was or how long it was held: one wake timeout for
 * all of them. That also means a chord - DOWN+PREV for config mode, ENTER to
 * stop the motors - wakes the panel exactly once, when the command is posted,
 * rather than once per key in it.
 */
static void Display_NoteKeyActivity(void)
{
    wake_until_tick = osKernelGetTickCount() + DISP_WAKE_MS;
}

/*
 * Format the currently selected HOME information group into two lines.
 * The order is percentage, delivered quantity, then seconds until the next
 * motor start. During idle, the value is the remaining OFF interval until
 * the next ON transition. NEXT uses a compact numeric cell so a six-character
 * seconds value (for example 86400S) fits on the 240-pixel panel.
 */
static void Display_FormatIdleRows(char *top, uint8_t top_size,
                                   char *bottom, uint8_t bottom_size,
                                   uint16_t *top_color,
                                   uint16_t *bottom_color)
{
    uint32_t now = osKernelGetTickCount();
    uint16_t drum_color;

    if (off_countdown_active != 0U)
    {
        /* The countdown must stay visible from OFF start through 0S. */
        idle_index = IDLE_LINE_NEXT;
    }
    else if ((now - idle_tick) >= IDLE_SWAP_MS)
    {
        idle_tick  = now;
        idle_index = (uint8_t)((idle_index + 1U) % IDLE_LINE_COUNT);
    }

    /* Default to an empty lower line. Display_Line() clears its previous
     * contents when the rotation changes from quantity to percentage. */
    top[0] = '\0';
    bottom[0] = '\0';

    drum_color = (gSensorData.distance_mm < BUZZER_DISTANCE_MM)
                     ? NV3030_YELLOW : NV3030_WHITE;

    switch ((IdleLine_t)idle_index)
    {
    case IDLE_LINE_PERCENT:
    {
        uint8_t pct = Display_DrumPercent();

        /* Unit first, value below it. This is done for every sensor reading,
         * not just 100%, so the layout stays fixed as the percentage changes. */
        snprintf(top, top_size, "%%");
        snprintf(bottom, bottom_size, "%u", (unsigned)pct);

        *top_color = drum_color;
        *bottom_color = drum_color;
        break;
    }

    case IDLE_LINE_DELIVERED:
    {
        /* Unit first and estimated delivered amount below it. Runtime is not
         * displayed. The amount is kept to at most three characters at 3x. */
        snprintf(top, top_size, "KG");
        Display_FormatDeliveredAmount(bottom, bottom_size);
        *top_color = NV3030_GREEN;
        *bottom_color = NV3030_GREEN;
        break;
    }

    case IDLE_LINE_NEXT:
    default:
    {
        /* NEXT is the countdown to the next motor start, not a wall-clock
         * time. The maintained next_feed_sec is updated from the observed
         * motor start and the configured ON/OFF interval. */
        uint32_t remaining;

        snprintf(top, top_size, "NEXT");

        if (next_feed_sec == 0xFFFFFFFFU)
        {
            /* No valid next ON target is known (for example, no usable daily
             * window is configured). Do not invent a countdown value. */
            snprintf(bottom, bottom_size, "--S");
        }
        else if (next_feed_sec > (uint32_t)clock_now.sec_of_day)
        {
            remaining = next_feed_sec - (uint32_t)clock_now.sec_of_day;
            snprintf(bottom, bottom_size, "%luS", (unsigned long)remaining);
        }
        else
        {
            /* Display_UpdateFeedState() advances expired targets before this
             * formatter is called. Keep a safe fallback for a boundary tick. */
            snprintf(bottom, bottom_size, "0S");
        }

        *top_color = NV3030_CYAN;
        *bottom_color = NV3030_CYAN;
        break;
    }
    }
}

/* ========================================================================= */
/* Public API                                                                 */
/* ========================================================================= */
/*
 * The one entry point that repaints the panel.
 *
 * The three modes are the three internal paths, so a caller never has to know
 * whether a change needs the glass wiped or just one line redrawn - and there
 * is no second way in.
 */
void Display_Refresh(DisplayRefresh_t mode)
{
    switch (mode)
    {
    case DISP_REFRESH_FULL:
        Display_Render();
        break;

    case DISP_REFRESH_PARTIAL:
        Display_Update();
        break;

    case DISP_REFRESH_TICK:
    default:
        Display_LiveUpdate();
        break;
    }
}

/* ========================================================================= */
void DisplayTask(void *argument)
{
    (void)argument;

    ULOG_INFO("DisplayTask Init");

    /* DisplayCmdQueueHandle is created in main.c before the scheduler starts,
       so KeypadTask can post to it even if it runs before this task. */
    if (DisplayCmdQueueHandle == NULL)
    {
        /*
         * Do NOT return. The queue is created in main.c before the scheduler
         * starts, so this is not expected - but exiting here is a one-way
         * door that leaves the keypad reading and posting into the void, and
         * the visible symptom is "keypad does nothing" with no further log.
         * Retry instead.
         */
        for (;;)
        {
            ULOG_ERROR("DisplayCmdQueueHandle is NULL, retrying");
            osDelay(1000U);

            if (DisplayCmdQueueHandle != NULL)
            {
                break;
            }
        }
    }

    /* Initialize display */
    NV3030_Init();

    /*
     * Panel self-report (NV3030B size, GRAM offset, SCK and pin states) used
     * to be printed here. The panel is still write-only, so a real init fault
     * is reported by the SPI error check below; the detailed bus line is kept
     * for the debugger rather than the boot log.
     */

    NV3030_Clear(NV3030_BLACK);

    /*
     * Backlight on only now. NV3030_Init() deliberately leaves it off, and the
     * full-GRAM clear above has just replaced the controller's power-on
     * contents (the coloured stripe band at the top of the glass) with black,
     * so the first thing the panel ever shows is a clean screen.
     */
    NV3030_SetBacklight(1U);

    if (NV3030_GetErrorCount() > 0U)
    {
        ULOG_ERROR("Display: %lu SPI3 transfers failed during init "
                   "(HAL_SPI error 0x%08lX) - check SCK/MOSI wiring, VCC and "
                   "that RST is actually reaching the panel",
                   (unsigned long)NV3030_GetErrorCount(),
                   (unsigned long)NV3030_GetLastSpiError());
    }

    NV3030_ClearErrors();

    /*
     * The keypad help and panel-power notes used to be printed on every boot.
     * They are documented in the keypad/display headers; keep the boot log
     * quiet and still advertise the emergency-stop gesture below.
     */
    ULOG_INFO("Display: NEXT+DOWN 5 s then ENTER latches the emergency stop "
              "and saves it to EEPROM");

    /*
     * Today's delivered total, if the last run left one. The first clock sample
     * (inside the render below) compares the stored date with today and either
     * restores the total or starts the day at zero, so this has to be read
     * before anything paints the HOME line.
     */
    delivered_saved_valid = EEPROM_ReadDelivered(&delivered_saved_day,
                                                 &delivered_saved_sec);

    Display_SyncFromConfig();

    /*
     * A stop latched before the last restart comes back with the panel already
     * showing it. main.c loads the flag before the tasks start; the panel only
     * has to read the same flag, so the screen and the scheduler can never
     * disagree about whether the feeder is inhibited.
     */
    estop_mode            = (g_estop_latched != 0U) ? 1U : 0U;
    estop_confirm_pending = 0U;
    pause_mode            = (g_feed_paused != 0U) ? 1U : 0U;

    if (estop_mode != 0U)
    {
        ULOG_WARNING("Display: E-STOP was latched at boot - showing "
                     "EMERGENCY STOP, clear with UP+DOWN");
    }

    /* Straight to the status screen. There is no splash and nothing to
     * dismiss - the panel comes up showing the feeder, which is the only
     * thing on it that anyone needs. */
    current_screen = SCREEN_HOME;
    Display_Refresh(DISP_REFRESH_FULL);

    for (;;)
    {
        DisplayMsg_t msg;
        osStatus_t status = osMessageQueueGet(DisplayCmdQueueHandle, &msg, NULL, 100U);

        if (status == osOK)
        {
            Display_HandleCommand(&msg);
        }

        /*
         * A request that is never answered goes away instead of sitting there.
         * Checked from the loop rather than from a key handler because the
         * whole point is that no key arrives.
         */
        if ((estop_confirm_pending != 0U) &&
            ((osKernelGetTickCount() - estop_confirm_tick) >=
             ESTOP_CONFIRM_TIMEOUT_MS))
        {
            estop_confirm_pending = 0U;
            ULOG_WARNING("Display: emergency stop request timed out - cancelled");
            Display_Refresh(DISP_REFRESH_FULL);
        }

        /* Clock and sensor readings refresh on their own. */
        Display_Refresh(DISP_REFRESH_TICK);
    }
}


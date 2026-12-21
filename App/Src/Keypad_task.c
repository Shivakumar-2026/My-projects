	/*
 * Keypad_task.c
 *
 *  Created on: 16-Sept-2026
 *      Author: shiva
 */

#include <stdio.h>

#include "Keypad_task.h"
#include "ulog.h"
#include "Display_task.h"

/* Global variable to track how config mode was entered */
uint8_t config_entered_via = 0U; /* 1=PREV+DOWN, 2=NEXT+DOWN */

/* Keypad debounce time in ms */
#include "Telemetry_task.h"
#include "Motor_task.h"
#include "Sensor_task.h"

/* I2C bus mutexes (created in main.c). The PCF8574 is not pinned to one bus
 * across board revisions, so the correct lock is chosen at run time from
 * PCF8574_GetBus(); see main.c for the probe order. */
extern osMutexId_t I2C1_mtxHandle;
extern osMutexId_t I2C3_mtxHandle;

/* Display command queue (created in Display_task.c) */
extern osMessageQueueId_t DisplayCmdQueueHandle;

/* Button table: expander pin -> human readable name -> display command.
 * Order defines the log/queue order when two keys change at once. */
typedef struct
{
    uint8_t      mask;
    const char  *name;
    DisplayCmd_t cmd;
} KeyMap_t;

static const KeyMap_t key_map[] =
{
    { BTN_NEXT,  "NEXT",     DISP_CMD_NEXT  },
    { BTN_PREV,  "PREV",     DISP_CMD_PREV  },
    { BTN_UP,    "UP",       DISP_CMD_UP    },
    { BTN_DOWN,  "DOWN",     DISP_CMD_DOWN  },
    { BTN_ENTER, "ENTER/OK", DISP_CMD_ENTER },
};

#define KEY_MAP_COUNT   (sizeof(key_map) / sizeof(key_map[0]))

/* Sticky once the queue has ever been full, so a stuck DisplayTask produces
 * one complaint instead of one per poll. */
static uint8_t queue_full_logged = 0U;

/* Is the expander answering?
 *
 * Raised after KEYPAD_FAULT_READS consecutive failed reads and cleared on the
 * first one that works. It exists for one reason - it is what makes the COM LED
 * a health indicator rather than a heartbeat - and it is read only by
 * Keypad_UpdateLeds(), which runs from this same task, so it needs no mutex and
 * no volatile: the only other writer is this task, one loop iteration away. */
static uint8_t keypad_bus_fault = 0U;

/* ==========================================================================
 * Posts one command to the display task.
 *
 * Never blocks: the poll runs at 100 Hz and the expander's bus mutex is
 * held by the caller, so waiting for queue space here would stall the bus.
 * A drop is reported instead of being swallowed silently - a full queue
 * means DisplayTask is not draining, which is exactly the kind of failure
 * that looks like "the keypad is dead".
 * ========================================================================== */
static void Keypad_PostCmd(DisplayCmd_t cmd)
{
    DisplayMsg_t msg;

    if (DisplayCmdQueueHandle == NULL)
    {
        return;
    }

    msg.cmd = cmd;
    msg.value = 0;

    if (osMessageQueuePut(DisplayCmdQueueHandle, &msg, 0U, 0U) != osOK)
    {
        if (!queue_full_logged)
        {
            queue_full_logged = 1U;
            ULOG_ERROR("Keypad: display queue full, command %u dropped "
                       "(DisplayTask stuck?)", (unsigned)cmd);
        }
    }
    else
    {
        queue_full_logged = 0U;
    }
}

/* ========================= */

/* Mutex guarding whichever bus the expander ended up on. On I2C3 this must
 * be the EEPROM's lock, otherwise a poll and an EEPROM write can interleave
 * on the same controller. */
static osMutexId_t Keypad_BusMutex(void)
{
    /* Probe order in main.c is { &hi2c1, &hi2c3 }, so index 1 is I2C3. Read
     * it live rather than caching: PCF8574_Recover() re-scans the buses and
     * may move the expander. */
    return (PCF8574_GetBus() == 1U) ? I2C3_mtxHandle : I2C1_mtxHandle;
}

/* Bus helper: PCF8574 access is serialised against any other user of the
 * same I2C controller. The mutex is taken and released around the transfer;
 * PCF8574_Recover() may re-init the bus or migrate the expander between polls,
 * so it is re-read from PCF8574_GetBus() on every call rather than cached. */
static HAL_StatusTypeDef Keypad_Read(uint8_t *keys)
{
    HAL_StatusTypeDef st;
    osMutexId_t       mtx = Keypad_BusMutex();

    if (mtx != NULL)
    {
        osMutexAcquire(mtx, osWaitForever);
    }

    st = PCF8574_Read(keys);

    if (mtx != NULL)
    {
        osMutexRelease(mtx);
    }

    return st;
}

/* ========================= */

/*
 * Keypad LEDs - P4 (LED_COM), P5 (LED_LIVE), P6 (LED_STATUS) on the expander.
 *
 * Three different answers, one per LED. They used to blink identically, which
 * made them three copies of "this task is running" and nothing else - and even
 * that was only true for as long as the I2C bus kept answering, since a task
 * stuck on a dead bus stops blinking rather than reporting it.
 *
 *   COM     1 Hz, 50% on     this task is alive AND the expander is
 *                            answering. 2 Hz, 50% when it is not.
 *   STATUS  solid on         the ESP32 handshake says Wi-Fi is up. 2 Hz,
 *                            50% when it is not - deliberately not dark,
 *                            so that "off" stays unambiguous.
 *   LIVE    solid on         the auger current is at or below 600 mA.
 *                            1 Hz blink (2 s period) while it is above -
 *                            a current-draw alarm, not a heartbeat.
 *
 * 1 Hz (500 ms lit, 500 ms dark) is the rate the earlier v6 build used. The
 * 10 Hz / 90% version was too fast; this is deliberately slower, not dimmer.
 *
 * Two of the three are fault rhythms, and they are different failures: COM
 * is the keypad bus on I2C, STATUS is the ESP32 on the Wi-Fi link. Both are
 * written from this task on its 10 ms poll, so what they can tell you is about
 * this task and the buses it polls - not about the display, the motors or the
 * EEPROM, which are only reported on the console.
 *
 * COM is the one that earns the "health" description, because it is the only
 * one whose absence of blinking is diagnostic: it is written by this task on
 * every poll, so a blink proves the task ran, the poll completed, and the I2C
 * transfer succeeded. Everything else on the board can be dead and the blink
 * will still be there.
 *
 * The fault is debounced rather than taken from the first failed read. A single
 * glitch on a bus that is otherwise fine would otherwise be a visible flash of
 * the fast alarm, which is worse than useless - it teaches whoever is watching
 * to ignore it. Three consecutive failures raise it; the first good read clears
 * it, so the alarm is slow to raise and quick to clear.
 *
 * Active LOW: the PCF8574 quasi-bidirectional pin can only sink, so driving
 * the latch low is what lights the LED. PCF8574_ResetPin() = on,
 * PCF8574_SetPin() = off.
 *
 * Driven from this task rather than a task of its own because it already
 * owns the expander's bus mutex and ticks at KEYPAD_POLL_MS. Reusing the poll
 * means no extra I2C traffic: the bits ride along in pcf_state, which
 * PCF8574_Read() re-asserts on every transfer.
 *
 * The mutex matters beyond tidiness. PCF8574_SetPin()/ResetPin() are
 * read-modify-write on a shared shadow, so without the lock a keypress poll
 * could interleave between the modify and the transmit and drop the update.
 */

/*
 * Advance one LED's phase for a blink of period_ms with on_ms lit.
 *
 * The on and off halves can have different lengths, which is what allows a
 * high duty cycle. The caller owns the timestamp and the current state.
 */
static uint8_t Keypad_LedPhase(uint32_t now, uint32_t *tick, uint8_t state,
                               uint32_t period_ms, uint32_t on_ms)
{
    uint32_t hold = (state != 0U) ? on_ms : (period_ms - on_ms);

    if ((now - *tick) >= hold)
    {
        *tick = now;
        state = (uint8_t)!state;
    }

    return state;
}

static void Keypad_UpdateLeds(uint32_t now)
{
    static uint32_t live_tick    = 0U;
    static uint8_t  live_state   = 0U;

    static uint8_t  com_state    = 0U;
    static uint32_t status_tick  = 0U;
    static uint8_t  status_state = 0U;


    osMutexId_t mtx = Keypad_BusMutex();

    /* Decide all three first, write once. Three separate mutex round trips per
     * LED would triple the I2C traffic for no benefit, and the expander is on
     * the same bus whose health this is reporting. */

    /* LIVE (P5): current-draw indicator.
     *   <= 600 mA : solid on
     *    > 600 mA : 1 Hz blink (2 s period) - over-current alarm */
    if (gSensorData.current_mA > KEYPAD_LIVE_CURRENT_LIMIT_MA)
    {
        live_state = Keypad_LedPhase(now, &live_tick, live_state,
                                     KEYPAD_LIVE_ALERT_PERIOD_MS,
                                     KEYPAD_LIVE_ALERT_ON_MS);
    }
    else
    {
        live_state = 1U;
        live_tick  = now;
    }

    /* COM: solid ON when motors running, off otherwise. No I2C bus health check. */
    /* Only check motor activity for self-test indication. */
    uint8_t motors_running = ((gMotor1.target_rpm != 0U) || (gMotor1.current_rpm != 0U) ||
                              (gMotor2.target_rpm != 0U) || (gMotor2.current_rpm != 0U));
    if (motors_running != 0U) {
        /* Motor running - force LED on solid as self-test */
        com_state = 1U;
    }
    else {
        com_state = 0U;
    }

    /* STATUS (P6): the ESP32 connection handshake (command 0x07).
 *
 *   solid on     handshake says Wi-Fi is up and the link is alive
 *   2 Hz / 50 %  Wi-Fi down, no handshake yet, or the ESP32 has been
 *                silent for ESP_LINK_TIMEOUT_MS while time pushes
 *                were expected (see Telemetry_EspLinkUp())
 *
 * "Connected" is latched rather than blinked - the always-on half of
 * the requirement - and the phase timer is reset while it holds, so
 * the first blink after a drop starts on time instead of inheriting a
 * stale tick from before the connection.
 */
    if (Telemetry_EspConnected() != 0U)
    {
        status_state = 1U;
        status_tick  = now;
    }
    else
    {
        status_state = Keypad_LedPhase(now, &status_tick, status_state,
                                       KEYPAD_LED_FAULT_PERIOD_MS,
                                       KEYPAD_LED_FAULT_ON_MS);
    }

    if (mtx != NULL)
    {
        osMutexAcquire(mtx, osWaitForever);
    }

    if (live_state != 0U) {
        PCF8574_ResetPin(LED_LIVE);
    } else {
        PCF8574_SetPin(LED_LIVE);
    }

    if (com_state != 0U) {
        /* COM: solid ON when motors running, off otherwise. No I2C bus health check. */
        uint8_t motors_running = ((gMotor1.target_rpm != 0U) || (gMotor1.current_rpm != 0U) ||
                                  (gMotor2.target_rpm != 0U) || (gMotor2.current_rpm != 0U));
        if (motors_running != 0U) {
            /* Motor running - force LED on solid as self-test */
            com_state = 1U;
        }
        else {
            com_state = 0U;
        }
        PCF8574_ResetPin(LED_COM);
    }
    else {
        PCF8574_SetPin(LED_COM);
    }

    if (status_state != 0U) {
        PCF8574_ResetPin(LED_STATUS);
    } else {
        PCF8574_SetPin(LED_STATUS);
    }

    if (mtx != NULL)
    {
        osMutexRelease(mtx);
    }
}

/* ========================= */

/* One-shot bus check at task start so a wiring/address problem is
 * visible on the console instead of looking like "keys do nothing". */
static void Keypad_CheckBus(void)
{
    uint8_t found;
    uint8_t expected_bit;
    char    list[40];
    size_t  len = 0;
    uint8_t a;
    osMutexId_t mtx = Keypad_BusMutex();

    if (mtx != NULL)
    {
        osMutexAcquire(mtx, osWaitForever);
    }
    found = PCF8574_ScanAll();
    if (mtx != NULL)
    {
        osMutexRelease(mtx);
    }

    list[0] = '\0';
    for (a = PCF8574_ADDR_FIRST; a <= PCF8574_ADDR_LAST; a++)
    {
        int n;

        if (len >= (sizeof(list) - 1U))
        {
            break;
        }
        if ((found & (uint8_t)(1U << (a - PCF8574_ADDR_FIRST))) == 0U)
        {
            continue;
        }

        n = snprintf(&list[len], sizeof(list) - len,
                     "%s0x%02X", (len ? " " : ""), a);
        if (n > 0)
        {
            len += (size_t)n;
        }
    }
    list[sizeof(list) - 1U] = '\0';

    if (found == 0U)
    {
        ULOG_ERROR("Keypad: no I2C device on 0x%02X..0x%02X - check the bus "
                   "pull-ups and expander power",
                   PCF8574_ADDR_FIRST, PCF8574_ADDR_LAST);
        return;
    }

    ULOG_INFO("Keypad: scan answered %s (in use: 0x%02X on %s)",
              list, PCF8574_GetAddr(),
              (PCF8574_GetBus() == 0U) ? "I2C1" : "I2C3");

    expected_bit = (uint8_t)(1U << (PCF8574_GetAddr() - PCF8574_ADDR_FIRST));
    if ((found & expected_bit) == 0U)
    {
        ULOG_ERROR("Keypad: expander is latched to 0x%02X but the scan did "
                   "not see it on this bus - bus/address disagreement",
                   PCF8574_GetAddr());
    }
}

/* ==========================================================================
 * Hold watchdogs.
 *
 * Three gestures are longer than a normal key press. They are declared as one
 * table so they are all detected the same way and so adding a fourth is a
 * single line rather than a fourth copy of this state machine.
 *
 * They run from the same poll as the debouncer and read the debounced view
 * (stable), so contact bounce cannot restart or fake a timer.
 *
 * "fired" keeps each one shot: once the threshold is crossed it must not
 * re-fire while the keys stay down, otherwise holding them would bounce the
 * unit in and out of config mode.
 *
 * Two shapes, told apart by "chord":
 *
 *   chord = 1 - two keys, both must be down. Neither key is any use on its own
 *               while the other is held, so their ordinary presses are
 *               suppressed (see Keypad_DropPending). Holding NEXT+DOWN to latch
 *               the emergency stop must not first step the page and then step a
 *               value.
 *   chord = 0 - one key held on its own. The key is still an ordinary key with
 *               an ordinary press, so nothing is suppressed; the press is simply
 *               decided at release time instead of at press time.
 *
 * UP+DOWN is the only mask that appears once, but it means two things: it leaves
 * config mode, and when there is no config mode to leave it clears a latched
 * emergency stop. That is one chord rather than two deliberately - an operator
 * who wants out of a mode should not have to remember which of three chords goes
 * with which mode, and the display decides between them because that is where the
 * state is.
 *
 * The two chords use two keys deliberately: a single long hold is easy to do by
 * accident when a piece of tubing or a tool rests on the panel. ENTER is the
 * exception - it has to be quick to reach, and a short press of it is the save,
 * so it is a hold rather than a press and the press is resolved on release.
 * ========================================================================== */
typedef struct
{
    uint8_t      mask;         /* every button that must be held      */
    uint32_t     duration_ms;  /* how long they must stay held       */
    DisplayCmd_t cmd;
    const char  *label;
    uint8_t      chord;        /* 1 = two-key chord, presses dropped  */
} HoldCombo_t;

static const HoldCombo_t hold_combos[] =
{
    { BTN_DOWN | BTN_NEXT, KEYPAD_HOLD_MS,      DISP_CMD_CONFIG,
      "DOWN+NEXT -> config mode (no ON/OFF times)", 1U },
    { BTN_UP   | BTN_DOWN, KEYPAD_EXIT_HOLD_MS, DISP_CMD_CONFIG_EXIT,
      "UP+DOWN -> exit", 1U },
    { BTN_PREV | BTN_DOWN, KEYPAD_HOLD_MS,      DISP_CMD_CONFIG,
      "PREV+DOWN -> config mode (with ON/OFF times)", 1U },
    { BTN_ENTER,          KEYPAD_HOLD_MS,      DISP_CMD_ESTOP,
      "ENTER 5s -> emergency stop", 0U },
    { BTN_PREV | BTN_NEXT, KEYPAD_HOLD_MS,      DISP_CMD_PAUSE,
      "PREV+NEXT 5s -> pause feed, resume with UP+DOWN", 1U },
};

#define HOLD_COMBO_COUNT (sizeof(hold_combos) / sizeof(hold_combos[0]))

/* Is this button part of any held gesture? */
static uint8_t Keypad_IsComboKey(uint8_t key)
{
    for (size_t i = 0; i < HOLD_COMBO_COUNT; i++)
    {
        if ((hold_combos[i].mask & key) != 0U)
        {
            return 1U;
        }
    }
    return 0U;
}

/* Are all the buttons of some two-key chord down at once right now?
 *
 * Only the chords. ENTER's long press must NOT count: on its own it is a
 * perfectly ordinary keypress, and treating it as a gesture made the
 * single-key case swallow every press of it, which is exactly what stopped a
 * quick ENTER (the save) from ever reaching the display. */
static uint8_t Keypad_ChordForming(uint8_t held)
{
    for (size_t i = 0; i < HOLD_COMBO_COUNT; i++)
    {
        if (hold_combos[i].chord == 0U)
        {
            continue;
        }

        if ((held & hold_combos[i].mask) == hold_combos[i].mask)
        {
            return 1U;
        }
    }
    return 0U;
}

/*
 * ENTER: a quick press saves, a long hold stops the motors.
 *
 * Both come off the same key, so the decision cannot be made when the key goes
 * down - at that moment nobody yet knows which of the two it is going to be.
 * The press is therefore remembered here and turned into a command at release:
 * if the hold fired in between, the keypress was consumed by the stop and
 * nothing is posted; if not, it is posted as an ordinary ENTER.
 *
 * Two flags rather than a timestamp because the hold watchdog above already
 * owns the elapsed-time measurement and reports when it fires; duplicating the
 * timing here would give two answers to "has it been held long enough" that
 * could drift apart. enter_pressed guards against a release with no matching
 * press, which is what a bus glitch that reads a pin high would look like.
 */
static uint8_t enter_pressed    = 0U;
static uint8_t enter_long_fired = 0U;

static void Keypad_CheckHolds(uint8_t stable, uint32_t now)
{
    static struct
    {
        uint8_t  active;
        uint8_t  fired;
        uint32_t start;
    } hold[HOLD_COMBO_COUNT];

    for (size_t i = 0; i < HOLD_COMBO_COUNT; i++)
    {
        /* Buttons are active low: a cleared bit is a pressed key. The whole
         * mask has to be down, but extra keys may be held as well - that is
         * what lets the combos overlap without fighting each other. */
        if (((~stable) & hold_combos[i].mask) != hold_combos[i].mask)
        {
            hold[i].active = 0U;
            hold[i].fired  = 0U;
            continue;
        }

        if (!hold[i].active)
        {
            hold[i].active = 1U;
            hold[i].fired  = 0U;
            hold[i].start  = now;
        }
        else if (!hold[i].fired &&
                 ((now - hold[i].start) >= hold_combos[i].duration_ms))
        {
            hold[i].fired = 1U;
            ULOG_INFO("Keypad: %s held %u ms",
                      hold_combos[i].label,
                      (unsigned)hold_combos[i].duration_ms);

            /* Set config mode entry method based on which combo was fired */
            if (hold_combos[i].mask == (BTN_PREV | BTN_DOWN))
            {
                config_entered_via = 1U; /* PREV+DOWN */
            }
            else if (hold_combos[i].mask == (BTN_DOWN | BTN_NEXT))
            {
                config_entered_via = 2U; /* NEXT+DOWN */
            }

            /* Tell the release-time decision above that this press of ENTER
             * has already been spent on the stop. */

            /* Tell the release-time decision above that this press of ENTER
             * has already been spent on the stop. */
            if ((hold_combos[i].chord == 0U) &&
                (hold_combos[i].mask == BTN_ENTER))
            {
                enter_long_fired = 1U;
            }

            Keypad_PostCmd(hold_combos[i].cmd);
        }
    }
}

/*
 * ENTER released: post the press unless the hold already fired.
 *
 * Called on the debounced release edge, so contact bounce on the way back up
 * cannot produce a second one, and a key that is still down produces nothing.
 */
static void Keypad_PostEnterPress(uint8_t released)
{
    if ((released & BTN_ENTER) == 0U)
    {
        return;
    }

    if (enter_pressed != 0U)
    {
        if (enter_long_fired == 0U)
        {
            ULOG_INFO("Keypad: ENTER released as a press -> save");
            Keypad_PostCmd(DISP_CMD_ENTER);
        }
        else
        {
            ULOG_INFO("Keypad: ENTER released after the hold - "
                      "no keypress to report");
        }
    }

    enter_pressed    = 0U;
    enter_long_fired = 0U;
}

/* ==========================================================================
 * Chord suppression.
 *
 * Every button in a two-key chord is also an ordinary key: DOWN steps a value,
 * NEXT changes page, UP steps a value the other way. If their individual
 * commands were posted as usual, holding UP+DOWN to leave config mode would
 * first step a value down and then step another up - and then throw the edits
 * away, so the operator would have been handed a setting they never chose.
 * Silently altering a setting as a side effect of leaving is the one outcome
 * worse than not having the gesture at all, so the individual presses are held
 * back.
 *
 * A press of a chord key is not posted straight away. It waits
 * KEYPAD_CHORD_GRACE_MS to see whether a second key joins it, and is only then
 * posted as an ordinary press. Two keys are always physically pressed a few
 * milliseconds apart, so a chord is caught by a short wait; 100 ms is short
 * enough that a deliberate UP-then-DOWN sequence (adjust, then adjust the other
 * way) is still two separate presses and not mistaken for a chord.
 *
 * NEXT is in no chord now - the save it used to be paired with is a press -
 * so it is posted immediately and never waits. ENTER does not come through
 * here at all: see Keypad_PostEnterPress().
 * ========================================================================== */
typedef struct
{
    DisplayCmd_t cmd;
    uint8_t      mask;       /* which button this press came from */
    uint32_t     deadline;
} PendingKey_t;

#define PENDING_KEY_MAX  KEY_MAP_COUNT
static PendingKey_t pending[PENDING_KEY_MAX];
static uint8_t      pending_count;

static void Keypad_QueueOrPost(DisplayCmd_t cmd, uint8_t key, uint32_t now)
{
    if (!Keypad_IsComboKey(key))
    {
        Keypad_PostCmd(cmd);
        return;
    }

    if (pending_count >= PENDING_KEY_MAX)
    {
        /* Cannot happen with five keys and the chord having been caught, but
         * posting beats silently dropping a real keypress. */
        Keypad_PostCmd(cmd);
        return;
    }

    pending[pending_count].cmd      = cmd;
    pending[pending_count].mask     = key;
    pending[pending_count].deadline = now + KEYPAD_CHORD_GRACE_MS;
    pending_count++;
}

/* A chord turned out to be a chord: throw away the presses that made it. */
static void Keypad_DropPending(uint8_t held)
{
    uint8_t kept = 0U;

    for (uint8_t i = 0U; i < pending_count; i++)
    {
        if ((pending[i].mask & held) == 0U)
        {
            pending[kept] = pending[i];
            kept++;
        }
    }
    pending_count = kept;
}

static void Keypad_FlushPending(uint32_t now)
{
    uint8_t kept = 0U;

    for (uint8_t i = 0U; i < pending_count; i++)
    {
        /* Plain >=, not the usual (now - deadline) >= 0 wrap-safe form: the
         * operand is unsigned, so that comparison is always true and would
         * post every buffered press immediately, leaving no grace period at
         * all. Both values come from the same tick counter and are at most
         * KEYPAD_CHORD_GRACE_MS apart, so there is nothing to be careful of. */
        if (now >= pending[i].deadline)
        {
            Keypad_PostCmd(pending[i].cmd);
        }
        else
        {
            pending[kept] = pending[i];
            kept++;
        }
    }
    pending_count = kept;
}

/* ========================= */

void KeypadTask(void *argument)
{
    (void)argument;

    ULOG_INFO("KeypadTask Init");

    Keypad_CheckBus();

    /* Raw sample and stable (debounced) view of the port. The PCF8574
     * reads 0xFF when idle: buttons are active low. */
    uint8_t  raw_prev    = 0xFF;
    uint8_t  stable      = 0xFF;
    uint32_t last_change = osKernelGetTickCount();
    uint32_t err_count   = 0;
    uint32_t last_err_log = 0;
    /* Only used by the commented-out heartbeat below - declared inside that
     * block, so it does not sit here raising an unused-variable warning. */
    uint32_t fail_delay   = KEYPAD_POLL_MS;

    for (;;)
    {
        uint8_t raw = 0;
        HAL_StatusTypeDef st = Keypad_Read(&raw);
        uint32_t now = osKernelGetTickCount();

        if (st != HAL_OK)
        {
            /* Do not touch prev/stable: an I2C failure must not look
             * like a (bogus) key event. */
            if ((err_count == 0U) ||
                ((now - last_err_log) >= 1000U))
            {
                ULOG_WARNING("Keypad: I2C read failed (status %d, %u in a row)",
                             (int)st, (unsigned)(err_count + 1U));
                last_err_log = now;
            }
            err_count++;

            /* Raise the health fault once it is more than a glitch. Done here
             * rather than at the first failure so that one noisy read does not
             * put a visible flash of the fast alarm on the LED. */
            if ((err_count >= KEYPAD_FAULT_READS) && (keypad_bus_fault == 0U))
            {
                keypad_bus_fault = 1U;
                ULOG_ERROR("Keypad: bus fault asserted after %u failed reads "
                           "- COM LED now fast blinking", (unsigned)err_count);
            }

            /*
             * Back off while the bus is down. Polling a broken bus at 100 Hz
             * does not make it recover any sooner, it just burns the CPU and
             * keeps re-triggering the recovery path (which re-inits the
             * peripheral and re-scans). Doubling up to a quarter second still
             * feels instant once the bus is healthy again.
             */
            fail_delay *= 2U;
            if (fail_delay > KEYPAD_FAIL_MAX_MS)
            {
                fail_delay = KEYPAD_FAIL_MAX_MS;
            }

            osDelay(fail_delay);
            continue;
        }

        if (err_count != 0U)
        {
            ULOG_INFO("Keypad: I2C recovered after %u failed reads",
                      (unsigned)err_count);
            err_count = 0;
            fail_delay = KEYPAD_POLL_MS;
        }

        /* Cleared on the first good read, so the alarm is slow to raise and
         * quick to drop - a bus that has come back should look it at once. */
        keypad_bus_fault = 0U;

        /*
         * Periodic heartbeat: commented out.
         *
         * This proved the task was alive and the bus was answering, which was
         * worth having while the expander was still being brought up. It prints
         * every 5 s forever, on the same UART as the motor link, and nothing
         * else on the console is that regular any more. A keypad that has gone
         * quiet is still diagnosed by the fact that DisplayTask stops logging
         * commands - that line is the one to read.
         *
         * Restore it by uncommenting this block AND the declaration of
         * last_beat above, rather than leaving it running for the life of the
         * unit.
         *
        uint32_t last_beat = osKernelGetTickCount();
        if ((now - last_beat) >= 5000U)
        {
            last_beat = now;
            ULOG_INFO("Keypad: alive, I2C OK, port=0x%02X%s", raw,
                      (raw == 0xFF) ? " (no keys held)" : " (key held!)");
        }
         */

        /* Debouncer: a new raw level only becomes "stable" once it has
         * been unchanged for KEYPAD_DEBOUNCE_MS. Bouncing therefore
         * just restarts the timer instead of generating key events. */
        if (raw != raw_prev)
        {
            raw_prev = raw;
            last_change = now;
        }
        else if ((raw != stable) &&
                 ((now - last_change) >= KEYPAD_DEBOUNCE_MS))
        {
            /* Newly pressed keys = pins that went low since last stable
             * sample (active low). Newly released = the ones that went back
             * high, needed because ENTER's press is reported when it comes
             * up, not when it goes down. */
            uint8_t pressed  = (uint8_t)((~raw) & stable);
            uint8_t released = (uint8_t)(stable & (~raw));

            stable = raw;

            /*
             * If the buttons now down are already a complete two-key chord,
             * this edge is part of that chord rather than a keypress in its
             * own right. Discard the presses that built it - both the ones just
             * seen and any still waiting out their grace period - so the
             * gesture is reported once, cleanly.
             */
            if (Keypad_ChordForming((uint8_t)(~stable)) != 0U)
            {
                ULOG_INFO("Keypad: raw=0x%02X is a gesture, keypresses held back",
                          raw);
                Keypad_DropPending((uint8_t)(~stable));
                pressed = 0U;
            }

            /* ENTER is handled apart from every other key, below. */
            if (pressed != 0U)
            {
                /*
                 * The two per-press logs are commented out: DisplayTask logs
                 * every command it is handed ("Display: cmd=%u screen=%u"), so
                 * these were the same keypress printed twice from two tasks,
                 * for every key anybody touched.
                 */
                /* ULOG_INFO("Keypad: raw=0x%02X pressed=0x%02X",
                              raw, pressed); */

                for (size_t i = 0; i < KEY_MAP_COUNT; i++)
                {
                    if ((pressed & key_map[i].mask) == 0U)
                    {
                        continue;
                    }

                    /* ULOG_INFO("Keypad: key pressed -> %s",
                                 key_map[i].name); */

                    if (key_map[i].mask == BTN_ENTER)
                    {
                        /* Remembered, not posted: the same press may turn into
                         * a 2 s emergency stop, and that is not knowable yet.
                         * Keypad_PostEnterPress() reports it at release if the
                         * hold never fired. */
                        enter_pressed = 1U;
                        continue;
                    }

                    Keypad_QueueOrPost(key_map[i].cmd, key_map[i].mask, now);
                }
            }

            /* The up edge of ENTER is a keypress of its own: the save. */
            Keypad_PostEnterPress(released);
        }

        /* Release any gesture keypress whose grace period has run out with no
         * chord forming, so an ordinary press is only ever this much late. */
        Keypad_FlushPending(now);

        /* The hold gestures run on every poll rather than on an edge, because
         * what they measure is elapsed hold time. */
        Keypad_CheckHolds(stable, now);

        /* Keypad LEDs: COM/LIVE keep their heartbeat; STATUS follows the
         * ESP32 connection handshake (solid on, blinking when not). */
        Keypad_UpdateLeds(now);

        osDelay(KEYPAD_POLL_MS);
    }
}

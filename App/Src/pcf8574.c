/*
 * pcf8574.c
 *
 *  Created on: 16-Sept-2026
 *      Author: shiva
 */

#include "pcf8574.h"

static I2C_HandleTypeDef *pcf_i2c;

/* Output-port shadow. Only PCF8574_Write() may modify it. */
static uint8_t pcf_state = 0xFF;

/* Address used for transfers (defaults to PCF8574_ADDR) */
static uint8_t pcf_addr = PCF8574_ADDR;

/* Candidate buses handed over by PCF8574_InitAuto(), and which one we latched.
 * Keeping the list means a failed transfer can re-scan instead of being stuck
 * on a bus/address pair that turned out to be the wrong one. The array itself
 * must outlive the init call, hence the single-bus storage slot below. */
static I2C_HandleTypeDef *const *pcf_buses = NULL;
static uint8_t                 pcf_bus_count = 0U;
static uint8_t                 pcf_bus = 0U;

/* Backing store for the one-bus case, so PCF8574_Init() can hand a pointer to
 * PCF8574_InitAuto() without leaving a dangling reference to its argument. */
static I2C_HandleTypeDef *pcf_single_bus[1];

/* Consecutive transfer failures, used to trigger a peripheral re-init */
static uint8_t pcf_err_streak = 0;

/* ========================= */

/* Does "hi2c" answer at this 7-bit address? */
static uint8_t PCF8574_Ack(I2C_HandleTypeDef *hi2c, uint8_t addr)
{
    if (hi2c == NULL)
    {
        return 0U;
    }

    /* Short timeout and a single trial: an address that is not on the bus
     * NACKs within a few bit times, and a slow probe only delays boot. */
    return (HAL_I2C_IsDeviceReady(hi2c,
                                 (uint16_t)(addr << 1),
                                 1,
                                 PCF8574_PROBE_TIMEOUT_MS) == HAL_OK) ? 1U : 0U;
}

/* ========================= */

/* Walk the candidate bus list looking for the expander.
 *
 * Two passes: the configured address on every bus first, then the rest of the
 * PCF8574 window. Without the first pass a stray device sitting on, say, 0x21
 * of an earlier bus would win over the real expander on a later bus. */
static uint8_t PCF8574_SearchBuses(void)
{
    uint8_t pass;
    uint8_t b;
    uint8_t a;

    for (pass = 0U; pass < 2U; pass++)
    {
        for (b = 0U; b < pcf_bus_count; b++)
        {
            I2C_HandleTypeDef *hi2c = pcf_buses[b];

            if (hi2c == NULL)
            {
                continue;
            }

            for (a = PCF8574_ADDR_FIRST; a <= PCF8574_ADDR_LAST; a++)
            {
                if ((pass == 0U) && (a != PCF8574_ADDR))
                {
                    continue;
                }

                if (PCF8574_Ack(hi2c, a) == 0U)
                {
                    continue;
                }

                pcf_i2c  = hi2c;
                pcf_bus  = b;
                pcf_addr = a;
                return 1U;
            }
        }
    }

    return 0U;
}

/* ========================= */

/* Recover a wedged peripheral: a stuck BUSY flag or a leftover AF
 * configuration makes every later transfer fail. Re-applying the
 * peripheral clears both. The bus is then re-scanned, because a peripheral
 * that was never on the right bus or address looks exactly like a wedged
 * one from here. */
static void PCF8574_Recover(void)
{
    I2C_HandleTypeDef *hi2c = pcf_i2c;

    pcf_err_streak = 0U;

    if ((hi2c == NULL) || (pcf_bus != PCF8574_BUS_EXCLUSIVE))
    {
        /*
         * Only re-initialise a bus that belongs to the expander alone.
         * HAL_I2C_DeInit() drops the peripheral clock and returns the pins to
         * analog, so doing that on I2C3 while EEPROM.c is using it would pull
         * the bus out from under the config store. On a shared bus the retry
         * loop is left to limp on; re-searching below is still safe.
         */
        if (pcf_bus_count > 0U)
        {
            /*
             * SearchBuses() only touches pcf_i2c/pcf_bus/pcf_addr when it
             * finds a responder, so a failed search leaves the previous
             * selection intact and polling simply carries on.
             */
            (void)PCF8574_SearchBuses();
        }

        return;
    }

    if (HAL_I2C_DeInit(hi2c) == HAL_OK)
    {
        (void)HAL_I2C_Init(hi2c);
    }

    if (pcf_bus_count > 0U)
    {
        (void)PCF8574_SearchBuses();
    }
}

/* ========================= */

uint8_t PCF8574_InitAuto(I2C_HandleTypeDef *const *buses, uint8_t bus_count)
{
    if ((buses == NULL) || (bus_count == 0U))
    {
        return 0U;
    }

    if (bus_count > PCF8574_BUS_MAX)
    {
        bus_count = PCF8574_BUS_MAX;
    }

    pcf_buses     = buses;
    pcf_bus_count = bus_count;
    pcf_err_streak = 0U;
    pcf_state      = 0xFFU;

    if (PCF8574_SearchBuses() == 0U)
    {
        /*
         * Nothing answered. Keep bus 0 / PCF8574_ADDR as the working guess so
         * the poll loop keeps trying: the keypad then recovers by itself once
         * the expander is powered or the bus is no longer held down, instead
         * of needing a reboot.
         */
        pcf_i2c  = buses[0];
        pcf_bus  = 0U;
        pcf_addr = PCF8574_ADDR;

        return 0U;
    }

    /*
     * All ports high: a PCF8574 pin is an input only while its output
     * latch bit is high (quasi-bidirectional, weak internal pull-up).
     */
    PCF8574_Write(pcf_state);

    return 1U;
}

/* ========================= */

uint8_t PCF8574_Init(I2C_HandleTypeDef *hi2c)
{
    pcf_single_bus[0] = hi2c;

    return PCF8574_InitAuto(pcf_single_bus, 1U);
}

/* ========================= */

uint8_t PCF8574_GetBus(void)
{
    return pcf_bus;
}

/* ========================= */

void PCF8574_Write(uint8_t data)
{
    HAL_StatusTypeDef st;

    if (pcf_i2c == NULL)
    {
        return;
    }

    pcf_state = data;

    st = HAL_I2C_Master_Transmit(pcf_i2c,
                                 (uint16_t)(pcf_addr << 1),
                                 &pcf_state,
                                 1,
                                 PCF8574_TIMEOUT_MS);

    if (st == HAL_OK)
    {
        pcf_err_streak = 0U;
    }
    else if (++pcf_err_streak >= PCF8574_RECOVER_AFTER)
    {
        PCF8574_Recover();
    }
}

/* ========================= */

HAL_StatusTypeDef PCF8574_Read(uint8_t *keys)
{
    uint8_t data;
    HAL_StatusTypeDef st;

    if ((pcf_i2c == NULL) || (keys == NULL))
    {
        return HAL_ERROR;
    }

    /*
     * Start from 0xFF so a failed transfer can never be mistaken for a
     * valid reading: every bit high means "nothing pressed".
     */
    data = 0xFFU;

    /*
     * Re-assert "all pins are inputs" before sampling.
     *
     * A PCF8574 pin is only an input while its output latch bit is high
     * (quasi-bidirectional port with a weak internal pull-up). If anything
     * ever latches a button pin low - a SetPin/ResetPin on an LED bit, a
     * brown-out mid-write - the pin stays a hard output low and the keypad
     * reads as permanently released forever. Re-asserting the shadow is the
     * same self-healing step the bare-metal controller does in its main loop,
     * and it costs one extra 2-byte I2C frame per poll.
     *
     * pcf_state is the OUTPUT shadow, so this is always 0xFF unless a caller
     * deliberately drives an LED (see PCF8574_ResetPin()).
     */
    st = HAL_I2C_Master_Transmit(pcf_i2c,
                                 (uint16_t)(pcf_addr << 1),
                                 &pcf_state,
                                 1,
                                 PCF8574_TIMEOUT_MS);

    if (st != HAL_OK)
    {
        *keys = 0xFFU;

        if (++pcf_err_streak >= PCF8574_RECOVER_AFTER)
        {
            PCF8574_Recover();
        }

        return st;
    }

    st = HAL_I2C_Master_Receive(pcf_i2c,
                                (uint16_t)(pcf_addr << 1),
                                &data,
                                1,
                                PCF8574_TIMEOUT_MS);

    if (st != HAL_OK)
    {
        *keys = 0xFFU;

        if (++pcf_err_streak >= PCF8574_RECOVER_AFTER)
        {
            PCF8574_Recover();
        }

        return st;
    }

    pcf_err_streak = 0U;

    /*
     * Do NOT copy the read byte into pcf_state.
     *
     * The read register returns the actual pin level, so a pressed button
     * (active low) reads back as 0. Storing that in the output shadow would
     * make a later PCF8574_ResetPin() drive that button pin as a hard output
     * low, fighting the external pull-up and latching the button down.
     *
     * pcf_state is the output shadow only; only PCF8574_Write() may change it.
     */
    *keys = data;

    return HAL_OK;
}

/* ========================= */

/* Probes the bus the driver is currently latched to. */
uint8_t PCF8574_Scan(void)
{
    uint8_t found = 0U;
    uint16_t a;

    if (pcf_i2c == NULL)
    {
        return 0U;
    }

    for (a = PCF8574_ADDR_FIRST; a <= PCF8574_ADDR_LAST; a++)
    {
        if (HAL_I2C_IsDeviceReady(pcf_i2c,
                                  (uint16_t)(a << 1),
                                  1,
                                  PCF8574_PROBE_TIMEOUT_MS) == HAL_OK)
        {
            found |= (uint8_t)(1U << (a - PCF8574_ADDR_FIRST));
        }
    }

    return found;
}

/* ========================= */

/* Probes every candidate bus, so a board whose expander moved buses is still
 * diagnosed rather than reported as an empty bus. Returns the same bitmask
 * layout as PCF8574_Scan(), across all buses. */
uint8_t PCF8574_ScanAll(void)
{
    uint8_t found = 0U;
    uint8_t b;
    uint16_t a;

    if (pcf_bus_count == 0U)
    {
        return PCF8574_Scan();
    }

    for (b = 0U; b < pcf_bus_count; b++)
    {
        for (a = PCF8574_ADDR_FIRST; a <= PCF8574_ADDR_LAST; a++)
        {
            if (PCF8574_Ack(pcf_buses[b], (uint8_t)a) != 0U)
            {
                found |= (uint8_t)(1U << (a - PCF8574_ADDR_FIRST));
            }
        }
    }

    return found;
}

/* ========================= */

uint8_t PCF8574_GetAddr(void)
{
    return pcf_addr;
}

/* ========================= */

void PCF8574_SetPin(uint8_t pin)
{
    pcf_state |= pin;

    PCF8574_Write(pcf_state);
}

/* ========================= */

void PCF8574_ResetPin(uint8_t pin)
{
    pcf_state &= (uint8_t)(~pin);

    PCF8574_Write(pcf_state);
}

/* ========================= */

void PCF8574_ReleaseAll(void)
{
    pcf_state = 0xFFU;

    PCF8574_Write(pcf_state);
}

/*
 * Sensor_task.c
 *
 *  Created on: 05-September-2026
 *      Author: Shivakumar
 */

/* Includes ------------------------------------------------------------------*/
#include "Sensor_task.h"
#include "ulog.h"

/* Typedef -------------------------------------------------------------------*/
SensorData_t gSensorData = {0};

/* Define ---------------------------------------------	-----------------------*/

#define SENSOR_SAMPLE_MS   1000U

#define SENSOR_LOG_MS     1000U


#define DIST_DIV_R_TOP_OHM      5100.0f
#define DIST_DIV_R_BOTTOM_OHM   10000.0f
#define DIST_DIVIDER_RATIO      (DIST_DIV_R_BOTTOM_OHM / \
                                 (DIST_DIV_R_TOP_OHM + DIST_DIV_R_BOTTOM_OHM))

/* Sensor limits */
#define DIST_MAX_RANGE_MM       1500.0f
#define DIST_MIN_VALID_SENSOR_V 0.25f

/* Macro ---------------------------------------------------------------------*/

/* Variables -----------------------------------------------------------------*/
static uint8_t buzzer_triggered = 0;
/* Function prototypes -------------------------------------------------------*/

static uint16_t Read_Current_ADC(void)
{
    ADC_ChannelConfTypeDef sConfig = {0};
    uint32_t sum = 0U;

    sConfig.Channel = ADC_CHANNEL_14;
    sConfig.Rank = 1;
    sConfig.SamplingTime = ADC_SAMPLETIME_144CYCLES;

    if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
        return 0;

    for (uint8_t i = 0; i < 10U; i++)
    {
        HAL_ADC_Start(&hadc1);
        HAL_ADC_PollForConversion(&hadc1, 20);
        sum += HAL_ADC_GetValue(&hadc1);
        HAL_ADC_Stop(&hadc1);
        osDelay(2);
    }
    return (uint16_t)(sum / 10U);
}

static uint16_t Read_Temperature_ADC(void)
{
    ADC_ChannelConfTypeDef sConfig = {0};
    uint32_t sum = 0;
    sConfig.Channel = ADC_CHANNEL_8;
    sConfig.Rank = 1;
    sConfig.SamplingTime = ADC_SAMPLETIME_144CYCLES;

    if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
        return 0;

    for (uint8_t i = 0; i < 20; i++)
    {
        HAL_ADC_Start(&hadc1);
        HAL_ADC_PollForConversion(&hadc1, 20);
        sum += HAL_ADC_GetValue(&hadc1);
        HAL_ADC_Stop(&hadc1);
        osDelay(2);
    }
    return (uint16_t)(sum / 20);
}

static uint16_t Read_Distance_ADC(void)
{
    ADC_ChannelConfTypeDef sConfig = {0};
    uint32_t sum = 0;
    sConfig.Channel = ADC_CHANNEL_15;
    sConfig.Rank = 1;
    sConfig.SamplingTime = ADC_SAMPLETIME_144CYCLES;

    if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
        return 0;

    for (uint8_t i = 0; i < 10; i++)
    {
        HAL_ADC_Start(&hadc1);
        HAL_ADC_PollForConversion(&hadc1, 20);
        sum += HAL_ADC_GetValue(&hadc1);
        HAL_ADC_Stop(&hadc1);
        osDelay(2);
    }
    return (uint16_t)(sum / 10);
}

void SensorTask(void *argument)
{
    (void)argument;
    ULOG_INFO("SensorTask Init");

    uint32_t last_log = osKernelGetTickCount();
    uint32_t now;

    HAL_GPIO_WritePin(DISTANCE_SENS_EN_GPIO_Port,
                      DISTANCE_SENS_EN_Pin,
                      GPIO_PIN_SET);

    while (1)
    {
        now = osKernelGetTickCount();

        uint16_t current_adc = Read_Current_ADC();

       // float current_voltage =
           // ((float)current_adc * ADC_VREF) / ADC_MAX_VALUE;

       // float current_A =
            //(current_voltage - CURRENT_OFFSET_V) / CURRENT_GAIN_V_A;

       // if (current_A < 0.0f)
        //{
         //   current_A = 0.0f;
        //}

       // gSensorData.current_mA =
        //    (uint16_t)(current_A * 1000.0f + 0.5f);
		float current_voltage = ((float)current_adc * 3.3f) / 4095.0f;
        float current_A = (current_voltage - CURRENT_OFFSET_V) / 1.58f;
        gSensorData.current_mA = (uint16_t)(current_A * 1000.0f);

        /* Temperature - NTC beta equation (correct form) */
        uint16_t temperature_adc = Read_Temperature_ADC();
        float temperature_c;

        if ((temperature_adc == 0U) || (temperature_adc >= 4095U))
        {
            /* Open / short circuit sentinel */
            temperature_c = -100.0f;
        }
        else
        {
            float temperature_voltage =
                ((float)temperature_adc * ADC_VREF) / ADC_MAX_VALUE;

            if (temperature_voltage <= 0.01f)
            {
                temperature_c = -100.0f;
            }
            else
            {
                float resistance = THERMISTOR_SERIES_R * temperature_voltage /
                                   (ADC_VREF - temperature_voltage);

                /*
                 * 1/T = 1/T0 + ln(R/R0)/B
                 */
                float temperature_K = 1.0f / ((1.0f / THERMISTOR_T0) +
                                              (1.0f / THERMISTOR_BETA) *
                                              logf(resistance / THERMISTOR_R0));

                temperature_c = temperature_K - 273.15f;
            }
        }
        gSensorData.temperature_centiC = (int16_t)(temperature_c * 100.0f);

        /* Distance - sensor is always powered, no need to toggle enable */
        uint16_t distance_adc = Read_Distance_ADC();

        /* 1) counts -> voltage on the ADC pin (3.3 V reference)
         * 2) undo the divider -> the real Sharp sensor output voltage */
        float distance_pin_v    = ((float)distance_adc * ADC_VREF) / ADC_MAX_VALUE;
        float distance_voltage  = distance_pin_v / DIST_DIVIDER_RATIO;
        float distance_mm;

        if (distance_adc == 0U || distance_voltage < DIST_MIN_VALID_SENSOR_V) {
            /* Sensor out of range or disconnected - report max range */
            distance_mm = DIST_MAX_RANGE_MM;
        } else {
            /* Sharp IR sensor power-law fit: distance in mm */
            distance_mm = 615.73f * powf(distance_voltage, -1.1068f);

            /* The fit runs past the sensor's real range at low voltage
             * (e.g. ~2860 mm at 0.25 V), so clamp it to the max range. */
            if (distance_mm > DIST_MAX_RANGE_MM) {
                distance_mm = DIST_MAX_RANGE_MM;
            } else {
                /* Add the mounting offset back - see DIST_SENSOR_OFFSET_MM.
                 * The out-of-range sentinel deliberately does not get it, so
                 * "sensor disconnected" stays distinguishable. */
                distance_mm += DIST_SENSOR_OFFSET_MM;
            }
        }
        gSensorData.distance_mm = (uint16_t)distance_mm;

        /* Buzzer: drum low - distance below BUZZER_DISTANCE_MM (240 mm) */
        if (distance_mm < BUZZER_DISTANCE_MM)
        {
            if (buzzer_triggered == 0)
            {
                buzzer_triggered = 1;

                osEventFlagsSet(BuzzerEventHandle, BUZZER_FLAG);
            }
        }
        else
        {
            buzzer_triggered = 0;
        }

        /*
         * Printed every SENSOR_LOG_MS (1 s), one block per sample.
         */
        if ((now - last_log) >= SENSOR_LOG_MS)
        {
            last_log = now;
//            ULOG_DEBUG("Current     : %u mA", gSensorData.current_mA);
//            ULOG_DEBUG("Temperature : %d.%02d C",
//                       gSensorData.temperature_centiC / 100,
//                       gSensorData.temperature_centiC % 100);
//            ULOG_DEBUG("Distance    : %u mm", gSensorData.distance_mm);
//            /* Raw channel, for calibration: ADC counts, the voltage on the
//             * ADC pin, and the reconstructed sensor voltage fed to the fit.
//             * Measure the sensor output pin with a multimeter: it should
//             * match sensor=. If not, fix DIST_DIV_R_TOP/BOTTOM_OHM. */
//            ULOG_DEBUG("DIST raw    : adc=%u  pin=%lu mV  sensor=%lu mV",
//                       distance_adc,
//                       (unsigned long)(distance_pin_v * 1000.0f + 0.5f),
//                       (unsigned long)(distance_voltage * 1000.0f + 0.5f));
//            ULOG_DEBUG("--------------------");
        }

        /*
         * Sample every 1 s, in step with the print above: telemetry goes out
         * every 10 s, so every frame carries a reading at most one second old.
         *
         * The ADC conversion time is subtracted from the delay, so the period
         * stays 1 s on the console instead of drifting to ~1.1 s per block.
         */
        {
            uint32_t elapsed = osKernelGetTickCount() - now;
            osDelay((elapsed < SENSOR_SAMPLE_MS) ?
                    (SENSOR_SAMPLE_MS - elapsed) : 1U);
        }
    }
}

void BuzzerTask(void *argument)
{
    (void)argument;
    ULOG_INFO("BuzzerTask Init");

    /* Buzzer off initially */
    HAL_GPIO_WritePin(BUZZER_GPIO_Port, BUZZER_Pin, GPIO_PIN_RESET);

    while (1)
    {
        /* Wait for buzzer trigger event */
        osEventFlagsWait(BuzzerEventHandle, BUZZER_FLAG, osFlagsWaitAny, osWaitForever);

        /* Buzzer ON for 2 seconds */
        ULOG_INFO("BUZZER ON");
        HAL_GPIO_WritePin(BUZZER_GPIO_Port, BUZZER_Pin, GPIO_PIN_SET);
        osDelay(1000);

        /* Buzzer OFF */
        ULOG_INFO("BUZZER OFF");
        HAL_GPIO_WritePin(BUZZER_GPIO_Port, BUZZER_Pin, GPIO_PIN_RESET);
    }
}

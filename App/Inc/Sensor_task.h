/*
 * Sensor_task.h
 *
 *  Created on: 05-September-2026
 *      Author: Shivakumar
 */

/* Define to prevent recursive inclusion -----------------------------*/

#ifndef INC_SENSOR_TASK_H_
#define INC_SENSOR_TASK_H_


#ifdef __cplusplus
extern "C" {
#endif

/* Includes ----------------------------------------------------------*/
#include "main.h"
#include "cmsis_os.h"
#include "string.h"
#include "stdio.h"
#include "math.h"

/* Define ------------------------------------------------------------*/
#define ADC_MAX_VALUE       4095.0f
#define ADC_VREF            3.3f

/* Current sensor */
#define CURRENT_OFFSET_V    0.0f
#define CURRENT_GAIN_V_A    1.58f
//#define CURRENT_OFFSET_V    0.800f
//#define CURRENT_GAIN_V_A    0.200f

/* Temperature sensor */
#define THERMISTOR_R0       10000.0f
#define THERMISTOR_BETA     3950.0f
#define THERMISTOR_T0       296.15f       /* 23°C */
#define THERMISTOR_SERIES_R 10000.0f      /* series resistor in divider */

/* Buzzer: single  trigger bit on BuzzerEventHandle */
#define BUZZER_FLAG        0x00000001U

/* Distance below this (mm) triggers the warning buzz */
#define BUZZER_DISTANCE_MM 220U
/*the buzzer distance should be 220 to say its low*/
#define DIST_SENSOR_OFFSET_MM  0.0f


/* Macro -------------------------------------------------------------*/

/* Typedef -----------------------------------------------------------*/
typedef struct
{
    uint16_t current_mA;
    int16_t temperature_centiC;
    uint16_t distance_mm;

} SensorData_t;

/* Variables ---------------------------------------------------------*/
extern SensorData_t gSensorData;

/* Buzzer event flag (created in main.c) */
extern osEventFlagsId_t BuzzerEventHandle;

/* Function prototypes -----------------------------------------------*/
void SensorTask(void *argument);
void BuzzerTask(void *argument);


#ifdef __cplusplus
}
#endif

#endif /* INC_SENSOR_TASK_H_ */

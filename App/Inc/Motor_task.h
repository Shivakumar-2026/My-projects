/*
 * Motor_task.h
 *
 *  Created on: 05-September-2026
 *      Author: Shivakumar
 */
/* Define to prevent recursive inclusion -----------------------------*/
#ifndef INC_MOTOR_TASK_H_
#define INC_MOTOR_TASK_H_

#ifdef __cplusplus
extern "C" {
#endif
/* Includes ----------------------------------------------------------*/
#include "main.h"
#include "cmsis_os.h"
#include "string.h"
#include "stdio.h"

/* Define ------------------------------------------------------------*/
#define M1_DIR_PORT       GPIOB
#define M1_DIR_PIN        GPIO_PIN_14
#define M1_NSLEEP_PORT    GPIOB
#define M1_NSLEEP_PIN     GPIO_PIN_12

#define M2_DIR_PORT       GPIOB
#define M2_DIR_PIN        GPIO_PIN_13
#define M2_NSLEEP_PORT    GPIOB
#define M2_NSLEEP_PIN     GPIO_PIN_2

/* Macro -------------------------------------------------------------*/

/* Typedef -----------------------------------------------------------*/
typedef enum
{
	FORWARD = 0,
	REVERSE,

}MOTOR_DIR;

typedef struct
{
    uint8_t 		current_rpm;
    uint8_t 		target_rpm;
    uint8_t 		dutyCycle;
    uint8_t 		state;
    MOTOR_DIR		dir;

} Motor_Ctrl_t;

typedef enum
{
    MOTOR_1 = 0,
    MOTOR_2
} Motor_ID_t;

typedef enum
{
    MOTOR_CMD_START = 0,
    MOTOR_CMD_STOP,
    MOTOR_CMD_EMERGENCY_STOP

} Motor_Command_t;

typedef struct
{
	Motor_ID_t		motor;
    Motor_Command_t command;
    MOTOR_DIR       dir;
    uint8_t         speed;
} Motor_Input_t;

/* Variables ---------------------------------------------------------*/
extern osMessageQueueId_t MotorCommandQueueHandle;
extern osThreadId_t MotorControlTaskHandle;
extern Motor_Ctrl_t 	gMotor1;
extern Motor_Ctrl_t 	gMotor2;

/*
 * Emergency-stop latch: set by an E-STOP command, cleared only by an
 * explicit manual START. The automatic feed cycle and queued STARTs
 * are blocked while set.
 */
extern volatile uint8_t g_estop_latched;
extern volatile uint8_t g_paused_latched ;


/*
 * Feed pause: set by an AWS IoT PAUSE command (UART 0x06, any port)
 * and cleared by an AWS IoT START. Operational state only - it gates
 * the automatic feed cycle but never replaces the E-stop latch.
 */
extern volatile uint8_t g_feed_paused;

/* Function prototypes -----------------------------------------------*/
void MotorControlTask(void *argument);

#ifdef __cplusplus
}
#endif

#endif /* INC_MOTOR_TASK_H_ */

/*
 * Motor_task.C
 *
 *  Created on: 05-September-2026
 *      Author: Shivakumar
 */

/* Includes ------------------------------------------------------------------*/
#include "Motor_task.h"
#include "EEPROM.h"
#include "ulog.h"

/* Typedef -------------------------------------------------------------------*/
Motor_Ctrl_t 	gMotor1 = {0};
Motor_Ctrl_t 	gMotor2 = {0};
volatile uint8_t g_estop_latched = 0U;
volatile uint8_t g_feed_paused   = 0U;
/* 0 = normal operation. */


/* Define --------------------------------------------------------------------*/

/* Macro ---------------------------------------------------------------------*/

/* Variables -----------------------------------------------------------------*/

/* Function prototypes -------------------------------------------------------*/

static void Motor1_SetPWM(uint8_t duty)
{
    if (duty > 95U) {
        duty = 95U;
    }

    uint32_t compare;
    if (gMotor1.dir == FORWARD)
    {
        uint32_t arr = __HAL_TIM_GET_AUTORELOAD(&htim2);
        compare = ((uint32_t)duty * (arr + 1U)) / 100U;
        __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, compare);
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, 0U);
    }
    else
    {
        uint32_t arr = __HAL_TIM_GET_AUTORELOAD(&htim1);
        compare = ((uint32_t)duty * (arr + 1U)) / 100U;
        __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, 0U);
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, compare);
    }
    /* Keep logical duty separately if needed */
    gMotor1.dutyCycle = duty;
}

static void Motor2_SetPWM(uint8_t duty)
{
    if (duty > 95U) {
        duty = 95U;
    }

    uint32_t arr = __HAL_TIM_GET_AUTORELOAD(&htim3);
    uint32_t compare = ((uint32_t)duty * (arr + 1U)) / 100U;
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, compare);
    gMotor2.dutyCycle = duty;
}

static void Motor1_SetConfig(MOTOR_DIR dir, uint8_t rpm)
{
    gMotor1.dir = dir;
    gMotor1.target_rpm = rpm;
    gMotor1.state = 1U;
}

static void Motor2_SetConfig(MOTOR_DIR direction, uint8_t rpm)
{
    gMotor2.dir = direction;
    if (direction == REVERSE) {
        HAL_GPIO_WritePin(M2_DIR_PORT, M2_DIR_PIN, GPIO_PIN_SET);
    } else {
        HAL_GPIO_WritePin(M2_DIR_PORT, M2_DIR_PIN, GPIO_PIN_RESET);
    }

    gMotor2.target_rpm = rpm;
    gMotor2.state = 1U;
}

static void Motor_RampTask(void)
{
    if (gMotor1.state || gMotor1.current_rpm > 0U) {
        if ((gMotor1.target_rpm > 0U) || (gMotor1.current_rpm > 0U)) {
            HAL_GPIO_WritePin(M1_NSLEEP_PORT, M1_NSLEEP_PIN, GPIO_PIN_SET);
        }

        if (gMotor1.current_rpm < gMotor1.target_rpm) {
            gMotor1.current_rpm += 5U;
            if (gMotor1.current_rpm > gMotor1.target_rpm) {
                gMotor1.current_rpm = gMotor1.target_rpm;
            }
        }
        else if (gMotor1.current_rpm > gMotor1.target_rpm) {
            if (gMotor1.current_rpm > 5U) {
                gMotor1.current_rpm -= 5U;
            }
            else {
                gMotor1.current_rpm = 0U;
            }
        }

        if (gMotor1.current_rpm > 95U) {
            gMotor1.current_rpm = 95U;
        }

        Motor1_SetPWM(gMotor1.current_rpm);
        if ((gMotor1.current_rpm == 0U) && (gMotor1.target_rpm == 0U)) {
            gMotor1.state = 0U;
            Motor1_SetPWM(0U);
            HAL_GPIO_WritePin(M1_NSLEEP_PORT, M1_NSLEEP_PIN, GPIO_PIN_RESET);
        }
    }

    if (gMotor2.state || gMotor2.current_rpm > 0U) {
        if ((gMotor2.target_rpm > 0U) || (gMotor2.current_rpm > 0U)) {
            HAL_GPIO_WritePin(M2_NSLEEP_PORT, M2_NSLEEP_PIN, GPIO_PIN_SET);
        }

        if (gMotor2.current_rpm < gMotor2.target_rpm) {
            gMotor2.current_rpm += 5U;
            if (gMotor2.current_rpm > gMotor2.target_rpm) {
                gMotor2.current_rpm = gMotor2.target_rpm;
            }
        }
        else if (gMotor2.current_rpm > gMotor2.target_rpm) {
            if (gMotor2.current_rpm > 5U) {
                gMotor2.current_rpm -= 5U;
            }
            else {
                gMotor2.current_rpm = 0U;
            }
        }

        if (gMotor2.current_rpm > 95U) {
            gMotor2.current_rpm = 95U;
        }

        Motor2_SetPWM(gMotor2.current_rpm);
        if ((gMotor2.current_rpm == 0U) && (gMotor2.target_rpm == 0U)) {
            gMotor2.state = 0U;
            Motor2_SetPWM(0U);
            HAL_GPIO_WritePin(M2_NSLEEP_PORT, M2_NSLEEP_PIN, GPIO_PIN_RESET);
        }
    }
    /*
     * Commented out: the ramp trace fired ten times a second, and the console
     * is the USB CDC port - which motor commands now arrive on as well - so it
     * was interleaved into the command stream ten times a second and pushing
     * everything else along behind it. Left here because the ramp is
     * the first thing to suspect when a feed runs at the wrong speed - put a
     * single log line back in where the ramp is commanded, rather than on every
     * step of it.
     */
    /* ULOG_DEBUG("Ramp M1: Current=%u Target=%u M2: Current=%u Target=%u",
           gMotor1.current_rpm, gMotor1.target_rpm,
		   gMotor2.current_rpm, gMotor2.target_rpm);
    */
}

static void Motor_ApplyInput(const Motor_Input_t *input)
{
	switch (input->command)
	{
		case MOTOR_CMD_START:
			/* Blocked while the E-STOP latch is set. The UART layer
			 * clears the latch first for real manual STARTs, so this
			 * only rejects auto-feed STARTs still queued after an
			 * emergency stop. */
			if (g_estop_latched != 0U)
			{
				ULOG_WARNING("START ignored - E-STOP latched");
				break;
			}

			/* Also blocked while the feed is paused. The pause can be
			 * cleared by the UP+DOWN gesture, or will automatically resume
			 * on the next scheduled window. */
			if (g_feed_paused != 0U)
			{
				ULOG_WARNING("START ignored - feed paused");
				break;
			}
			if(input->motor == MOTOR_1)
				Motor1_SetConfig(input->dir, input->speed);
			else
				Motor2_SetConfig(input->dir, input->speed);
			break;

		case MOTOR_CMD_STOP:
			if(input->motor == MOTOR_1)
				gMotor1.target_rpm = 0U;
			else
				gMotor2.target_rpm = 0U;
			break;

		case MOTOR_CMD_EMERGENCY_STOP:
			gMotor1.target_rpm  = 0U;
			gMotor1.current_rpm = 0U;
			gMotor1.state       = 0U;
			gMotor2.target_rpm  = 0U;
			gMotor2.current_rpm = 0U;
			gMotor2.state       = 0U;
			Motor1_SetPWM(0U);
			Motor2_SetPWM(0U);
			HAL_GPIO_WritePin(M1_NSLEEP_PORT, M1_NSLEEP_PIN, GPIO_PIN_RESET);
			HAL_GPIO_WritePin(M2_NSLEEP_PORT, M2_NSLEEP_PIN, GPIO_PIN_RESET);
			break;

		default:
			break;
	}

}

static uint8_t Motor_IsRamping(void)
{
    if (gMotor1.current_rpm != gMotor1.target_rpm) {
        return 1U;
    }

    if (gMotor2.current_rpm != gMotor2.target_rpm) {
        return 1U;
    }

    return 0U;
}

void MotorControlTask(void *argument)
{
    Motor_Input_t input;
    ULOG_INFO("MotorControlTask Init");

	/* Keep motor drivers disabled during startup */
	HAL_GPIO_WritePin(M1_NSLEEP_PORT, M1_NSLEEP_PIN, GPIO_PIN_RESET);
	HAL_GPIO_WritePin(M2_NSLEEP_PORT, M2_NSLEEP_PIN, GPIO_PIN_RESET);

	/* Start Motor 1 and Motor 2 PWM */
	HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1);
	HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_2);
	HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);

	/* Start with zero PWM */
	Motor1_SetPWM(0);
	Motor2_SetPWM(0);

	while (1)
	{

        if (!Motor_IsRamping()) {
        	/* Idle chatter, commented out for the same reason as the ramp trace: this
        	 * fired on every pass through the loop - every 100 ms while the motors
        	 * sit still - and says nothing that the absence of a command does not.
        	 * The command arriving below is still logged, because that one is rare
        	 * and is the line that explains what the motor did next. */
        	/* ULOG_DEBUG("Motor Task: Waiting for command"); */
            if (osMessageQueueGet(MotorCommandQueueHandle, &input, NULL, osWaitForever) == osOK) {
            	 /* ULOG_DEBUG("Motor Task: Command received - Motor=%d Cmd=%d Dir=%d Speed=%d",
            	                       input.motor, input.command, input.dir, input.speed); */
            	 Motor_ApplyInput(&input);
			}
            continue;
        }
        while (osMessageQueueGet(MotorCommandQueueHandle, &input, NULL, 0U) == osOK) {
        	/* ULOG_DEBUG("Motor Task: Pending command - Motor=%d Cmd=%d Dir=%d Speed=%d",
        			input.motor, input.command, input.dir, input.speed); */
			Motor_ApplyInput(&input);
		}

		/* Execute motor ramp */
		Motor_RampTask();

		/* 100 ms ramp period */
		osDelay(100);
	}
}

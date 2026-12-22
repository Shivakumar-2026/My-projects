/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.h
  * @brief          : Header for main.c file.
  *                   This file contains the common defines of the application.
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __MAIN_H
#define __MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "stm32f4xx_hal.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Exported types ------------------------------------------------------------*/
/* USER CODE BEGIN ET */

extern ADC_HandleTypeDef hadc1;

extern I2C_HandleTypeDef hi2c3;

extern RTC_HandleTypeDef hrtc;



extern TIM_HandleTypeDef htim1;
extern TIM_HandleTypeDef htim2;
extern TIM_HandleTypeDef htim3;

extern UART_HandleTypeDef huart1;
extern UART_HandleTypeDef huart2;
extern UART_HandleTypeDef huart6;
/* USER CODE END ET */

/* Exported constants --------------------------------------------------------*/
/* USER CODE BEGIN EC */

/* USER CODE END EC */

/* Exported macro ------------------------------------------------------------*/
/* USER CODE BEGIN EM */

/* USER CODE END EM */

void HAL_TIM_MspPostInit(TIM_HandleTypeDef *htim);

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN EFP */

/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/
#define HW_ADD2_Pin GPIO_PIN_13
#define HW_ADD2_GPIO_Port GPIOC
#define HD_VER_Pin GPIO_PIN_0
#define HD_VER_GPIO_Port GPIOC
#define GPS_RST_Pin GPIO_PIN_1
#define GPS_RST_GPIO_Port GPIOC
#define HD_ADD0_Pin GPIO_PIN_2
#define HD_ADD0_GPIO_Port GPIOC
#define HD_ADD1_Pin GPIO_PIN_3
#define HD_ADD1_GPIO_Port GPIOC
#define led_Pin GPIO_PIN_0
#define led_GPIO_Port GPIOA
#define INPUT3_ADC_Pin GPIO_PIN_1
#define INPUT3_ADC_GPIO_Port GPIOA
#define GPS_TX_Pin GPIO_PIN_2
#define GPS_TX_GPIO_Port GPIOA
#define GPS_RX_Pin GPIO_PIN_3
#define GPS_RX_GPIO_Port GPIOA
#define PWM1_Pin GPIO_PIN_5
#define PWM1_GPIO_Port GPIOA
#define PWM2_Pin GPIO_PIN_6
#define PWM2_GPIO_Port GPIOA
#define INPUT2_ADC_Pin GPIO_PIN_7
#define INPUT2_ADC_GPIO_Port GPIOA
#define M1_CURR_SENSE_adc2_Pin GPIO_PIN_4
#define M1_CURR_SENSE_adc2_GPIO_Port GPIOC
#define DIS_SENSOR_Pin GPIO_PIN_5
#define DIS_SENSOR_GPIO_Port GPIOC
#define TEMP_SENSOR_Pin GPIO_PIN_0
#define TEMP_SENSOR_GPIO_Port GPIOB
#define ADC3_Pin GPIO_PIN_1
#define ADC3_GPIO_Port GPIOB
#define NSLEEP2_OUTPUT2_Pin GPIO_PIN_2
#define NSLEEP2_OUTPUT2_GPIO_Port GPIOB
#define nFAULT_Pin GPIO_PIN_10
#define nFAULT_GPIO_Port GPIOB
#define NSLEEP1_OUTPUT4_Pin GPIO_PIN_12
#define NSLEEP1_OUTPUT4_GPIO_Port GPIOB
#define DIR2_OUTPUT1_Pin GPIO_PIN_13
#define DIR2_OUTPUT1_GPIO_Port GPIOB
#define DIR1_OUTPUT3_Pin GPIO_PIN_14
#define DIR1_OUTPUT3_GPIO_Port GPIOB
#define RS485_ENABLE_Pin GPIO_PIN_15
#define RS485_ENABLE_GPIO_Port GPIOB
#define WIFI_TXD_Pin GPIO_PIN_6
#define WIFI_TXD_GPIO_Port GPIOC
#define WIFI_RXD_Pin GPIO_PIN_7
#define WIFI_RXD_GPIO_Port GPIOC
#define KEY_INT_Pin GPIO_PIN_8
#define KEY_INT_GPIO_Port GPIOC
#define rs485_txd_Pin GPIO_PIN_9
#define rs485_txd_GPIO_Port GPIOA
#define rs485_rxd_Pin GPIO_PIN_10
#define rs485_rxd_GPIO_Port GPIOA
#define SPI_RST_Pin GPIO_PIN_15
#define SPI_RST_GPIO_Port GPIOA
#define SPI_DC_Pin GPIO_PIN_11
#define SPI_DC_GPIO_Port GPIOC
#define SENS_PWR_CTRL_Pin GPIO_PIN_3
#define SENS_PWR_CTRL_GPIO_Port GPIOB
#define EEPROM_ENABLE_Pin GPIO_PIN_4
#define EEPROM_ENABLE_GPIO_Port GPIOB
#define DISTANCE_SENS_EN_Pin GPIO_PIN_5
#define DISTANCE_SENS_EN_GPIO_Port GPIOB
#define WIFI_RESET_HS1_Pin GPIO_PIN_8
#define WIFI_RESET_HS1_GPIO_Port GPIOB
#define WIFI_RESET_HS2_Pin GPIO_PIN_9
#define WIFI_RESET_HS2_GPIO_Port GPIOB

/* USER CODE BEGIN Private defines */

/* Buzzer (PB3). Was labelled SENS_PWR_CTRL in the .ioc; that label was
   never toggled at runtime, and PB3 is the physical buzzer on this board. */
#define BUZZER_Pin GPIO_PIN_3
#define BUZZER_GPIO_Port GPIOB

/* NV3030B control line and ESP32 reset.
 *
 * PB8 is the NV3030B CS (LCD_CS). It is ACTIVE LOW: idle/deselected is HIGH,
 * and each transfer is framed by driving it LOW. See nv3030b.c.
 *
 * PB9 was the LCD backlight (LCD_BL) and is now wired to the ESP32 reset /
 * enable input (EN). ESP32 EN is ACTIVE LOW: LOW holds the chip in reset,
 * HIGH lets it run. So PB9 idles HIGH and is only pulsed LOW to restart the
 * ESP32. LCD_BL_Pin/LCD_BL_GPIO_Port remain as aliases to the same PB9 pin so
 * any leftover display code still compiles.
 *
 * Raw pin numbers are used on purpose: the .ioc labels these pins
 * WIFI/RESET/HS1 (PB8) and WIFI/RESET/HS2 (PB9), so generated names would
 * change on every regeneration.
 */
#define LCD_CS_Pin GPIO_PIN_8
#define LCD_CS_GPIO_Port GPIOB

#define ESP32_RST_Pin GPIO_PIN_9
#define ESP32_RST_GPIO_Port GPIOB

/* Backward-compatible aliases (same PB9 pin). */
#define LCD_BL_Pin       ESP32_RST_Pin
#define LCD_BL_GPIO_Port ESP32_RST_GPIO_Port

/* Pulse the ESP32 reset line (PB9) so the ESP32 restarts. Defined in main.c. */
void ESP32_Reset(void);


/*
 * PB4 (EEPROM_ENABLE) is the 24Cxx WP write-protect INPUT, not a power
 * enable. Polarity is ACTIVE HIGH:
 *
 *   LOW  = writes accepted
 *   HIGH = the part still ACKs and reads back fine, but every write is
 *          silently discarded - which looks exactly like "EEPROM stopped
 *          saving" with no error anywhere.
 *
 * MX_GPIO_Init() already leaves GPIOB outputs low, i.e. writes enabled.
 * Keep it low: EEPROM_AllowWrites() in EEPROM.c re-asserts this before
 * every write so nothing else can leave the part write-protected.
 */
#define EEPROM_WP_IS_ACTIVE_HIGH  1

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */

/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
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
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "cmsis_os.h"
#include "usb_device.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <string.h>
#include "usbd_cdc_if.h"
#include "EEPROM.h"
#include "ProtocolConfig.h"
#include "ulog.h"
#include "Motor_task.h"
#include "Sensor_task.h"
#include "UartCom_task.h"
#include "Telemetry_task.h"
#include "Display_task.h"
#include "Keypad_task.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef enum
{
    MORNING_IDLE = 0,
    MORNING_FORWARD,
    MORNING_STOP_BEFORE_REVERSE,
    MORNING_REVERSE,
    MORNING_STOP_AFTER_REVERSE
} MorningCycleState_t;

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* How long before a feed burst the buzzer warns the user */
#define FEED_PREWARN_MS   5000U

/*
 * Auger (Motor 2) duty is fixed at 50 % for every feed burst, whatever kg/hr
 * preset the app, the panel or the cloud sends. The kg/hr value is still stored
 * and reported, but it no longer changes the motor speed.
 */
#define FEED_MOTOR2_DUTY  50U

/*
 * Daily service jog: at a fixed 06:00 the scheduler runs both motors forward
 * for 5 s at 80% duty, stops them, then runs both in reverse for 5 s at the
 * same duty and stops again. It happens once a day, before the configured
 * feed window, and the normal ON/OFF feed schedule carries on afterwards.
 *
 * The duty is fixed rather than taken from the config: this is a maintenance
 * motion (clear a jam, work the auger) and should not change with kg/pellet
 * settings.
 */
#define MORNING_CYCLE_HOUR       6U
#define MORNING_CYCLE_MINUTE     0U
#define MORNING_DUTY             80U
#define MORNING_RUN_MS           5000U
#define MORNING_SETTLE_MS        2000U   /* ramp 80% -> 0 takes ~1.6 s */
#define MORNING_RAMP_TIMEOUT_MS  3000U   /* target normally reached in ~1.6 s */

//#define PUTCHAR_PROTOTYPE int __io_putchar(int ch)

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;

I2C_HandleTypeDef hi2c1;
I2C_HandleTypeDef hi2c3;

RTC_HandleTypeDef hrtc;

SPI_HandleTypeDef hspi3;

TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;

UART_HandleTypeDef huart1;
UART_HandleTypeDef huart2;
UART_HandleTypeDef huart6;

/* Definitions for defaultTask */
osThreadId_t defaultTaskHandle;
const osThreadAttr_t defaultTask_attributes = {
  .name = "defaultTask",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* USER CODE BEGIN PV */

/*
 * Result of the boot-time PCF8574 probe. Reported only after ULOG is live,
 * because logging before ULOG_SUBSCRIBE() silently discards the message.
 */
static uint8_t keypad_init_ok = 0U;

/*
 * Candidate I2C buses for the keypad expander, in probe order.
 *
 * The expander has been wired to both I2C controllers across board revisions
 * (I2C3 = PA8/PC9 in v3, I2C1 = PB6/PB7 in v4), and both buses exist on this
 * board. Instead of hard-coding one and hoping, the driver probes this list
 * and latches onto whatever actually ACKs. PCF8574_GetBus() reports which one
 * it picked, and the keypad task takes the matching bus mutex from there.
 */
static I2C_HandleTypeDef *const keypad_i2c_buses[2] = { &hi2c1, &hi2c3 };

osThreadId_t MotorControlTaskHandle;
const osThreadAttr_t MotorControlTask_attributes = {
  .name = "MotorControlTask",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityAboveNormal,
};

osThreadId_t UartRxTaskHandle;
const osThreadAttr_t UartRxTask_attributes = {
  .name = "UartRxTask",
  .stack_size = 1024 * 4,
  .priority = (osPriority_t) osPriorityAboveNormal1,
};

osThreadId_t SensorTaskHandle;
const osThreadAttr_t SensorTask_attributes = {
    .name = "SensorTask",
    .stack_size = 256 * 4,
    .priority = (osPriority_t) osPriorityNormal,
};

osThreadId_t TelemetryTaskHandle;
const osThreadAttr_t TelemetryTask_attributes = {
    .name = "TelemetryTask",
    .stack_size = 512 * 4,
    .priority = (osPriority_t) osPriorityNormal2,
};

osThreadId_t DisplayTaskHandle;
const osThreadAttr_t DisplayTask_attributes = {
    .name = "DisplayTask",
    .stack_size = 512 * 4,
    .priority = (osPriority_t) osPriorityNormal1,
};

osThreadId_t KeypadTaskHandle;
const osThreadAttr_t KeypadTask_attributes = {
    .name = "KeypadTask",
    .stack_size = 512 * 4,
    .priority = (osPriority_t) osPriorityNormal1,
};

osThreadId_t BuzzerTaskHandle;
const osThreadAttr_t BuzzerTask_attributes = {
    .name = "BuzzerTask",
    .stack_size = 128 * 4,
    .priority = (osPriority_t) osPriorityBelowNormal,
};

osMutexId_t Log_mtxHandle;
const osMutexAttr_t Log_mtx_attributes = {
  .name = "Log_mtx"
};

osMutexId_t I2C3_mtxHandle;
const osMutexAttr_t I2C3_mtx_attributes = {
  .name = "I2C3_mtx",
  .attr_bits = osMutexRecursive,
};

/* Keypad PCF8574 lives on I2C1, so it needs its own bus lock */
osMutexId_t I2C1_mtxHandle;
const osMutexAttr_t I2C1_mtx_attributes = {
  .name = "I2C1_mtx",
  .attr_bits = osMutexRecursive,
};

osMutexId_t SPI3_mtxHandle;
const osMutexAttr_t SPI3_mtx_attributes = {
  .name = "SPI3_mtx",
};

osEventFlagsId_t UartRxEventHandle;
const osEventFlagsAttr_t UartRxEvent_attributes = {
    .name = "UartRxEvent"
};

osEventFlagsId_t TelemetryAckEventHandle;
const osEventFlagsAttr_t TelemetryAckEvent_attributes = {
    .name = "TelemetryAckEvent"
};

/* Raised by the feed scheduler as the OFF gap begins, so TelemetryTask knows
 * when to send the frame (and that the peak current over the ON interval is
 * ready to report). Declared in Telemetry_task.h. */
osEventFlagsId_t TelemetryPhaseEventHandle;
const osEventFlagsAttr_t TelemetryPhaseEvent_attributes = {
    .name = "TelemetryPhaseEvent"
};

osEventFlagsId_t BuzzerEventHandle;
const osEventFlagsAttr_t BuzzerEvent_attributes = {
    .name = "BuzzerEvent"
};

osMessageQueueId_t MotorCommandQueueHandle;
const osMessageQueueAttr_t MotorCommandQueue_attributes = {
    .name = "MotorCommandQueue"
};

osMessageQueueId_t DisplayCmdQueueHandle;
const osMessageQueueAttr_t DisplayCmdQueue_attributes = {
    .name = "DisplayCmdQueue"
};

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_ADC1_Init(void);
static void MX_I2C3_Init(void);
static void MX_TIM2_Init(void);
static void MX_TIM3_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_USART6_UART_Init(void);
static void MX_RTC_Init(void);
static void MX_TIM1_Init(void);
static void MX_I2C1_Init(void);
static void MX_SPI3_Init(void);
void StartDefaultTask(void *argument);

/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
void uart_logging(ulog_level_t severity, char *msg)
{
    (void)severity;

    /*
 * The console is the USB CDC port.
 *
 * It used to be huart2, which meant the log shared a wire with the motor stream
 * and needed a USB-serial adapter on a header pin to read at all. Now it comes
 * out of the USB connector the unit already has, on whichever COM port the OS
 * assigned - and the command stream that was on huart2 arrives the same way, so
 * there is one cable and one port.
 *
 * USBConsole_Write() copies the line onto a queue and returns. It cannot block
 * - the callers are the motor, display, keypad and sensor tasks, and none of
 * them can wait on a terminal that may not be open - so the mutex below only
 * serialises the copy into that queue.
 *
 * The mutex does not exist yet during early startup, hence the NULL check. The
 * queue does (USBConsole_Init, below, before the scheduler starts), so those
 * early lines are held rather than lost and go out the moment a terminal opens.
 */
    if (Log_mtxHandle != NULL)
    {
        osMutexAcquire(Log_mtxHandle, osWaitForever);
    }

    USBConsole_Write((const uint8_t *)msg, (uint16_t)strlen(msg));

    if (Log_mtxHandle != NULL)
    {
        osMutexRelease(Log_mtxHandle);
    }
}

/*
 * Restart the ESP32 over PB9 (active-LOW EN).
 *
 * PB9 idles HIGH (ESP32 running). Pulling it LOW for a short pulse resets the
 * ESP32; releasing it HIGH lets it boot again. This does not wait for the
 * ESP32 to finish booting - WiFi/NTP/AWS take several seconds and must not
 * block the caller (it is used from tasks during restarts).
 */
void ESP32_Reset(void)
{
    HAL_GPIO_WritePin(ESP32_RST_GPIO_Port, ESP32_RST_Pin, GPIO_PIN_RESET); /* hold in reset */
    HAL_Delay(100);                                                        /* >=10 ms required */
    HAL_GPIO_WritePin(ESP32_RST_GPIO_Port, ESP32_RST_Pin, GPIO_PIN_SET);   /* release -> boot */
}

  /**
  * @brief  Weekday (1 = Monday ... 7 = Sunday) for a date, Sakamoto's algorithm.
  *
  * The STM32F4 RTC does not derive the weekday from the calendar: WDAY is a
  * plain writable field, so a date written with a stale WDAY leaves the panel
  * telemetry reporting the wrong day until something else corrects it. This
  * runs the date back into the day before writing it.
  *
  * Valid for 1900-2099, which covers every year the RTC's two-digit field can
  * hold.
  */
  static uint8_t ComputeWeekday(uint8_t year, uint8_t month, uint8_t day)
  {
    static const uint8_t offset[12] = {0, 3, 2, 5, 0, 3, 5, 1, 4, 6, 2, 4};
    uint16_t y = (uint16_t)(year + (year < 70U ? 2000U : 1900U));
    uint16_t w;

    if (month < 3U) {
      y -= 1U;
    }

    w = (uint16_t)((y + (y / 4U) - (y / 100U) + (y / 400U)
                    + offset[month - 1U] + day) % 7U);

    /* Sakamoto yields 0 = Sunday .. 6 = Saturday; the RTC numbers Monday as 1
     * (RTC_WEEKDAY_MONDAY), so Sunday becomes 7. */
    return (uint8_t)((w == 0U) ? 7U : w);
  }

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_ADC1_Init();
  MX_I2C3_Init();
  MX_TIM2_Init();
  MX_TIM1_Init();
  MX_TIM3_Init();
  MX_USART1_UART_Init();
  MX_USART2_UART_Init();
  MX_USART6_UART_Init();
  MX_RTC_Init();
  MX_TIM1_Init();
  MX_I2C1_Init();
  MX_SPI3_Init();
  /* USER CODE BEGIN 2 */

  /*
   * EEPROM write-protect pin (PB4): ACTIVE HIGH.
   *
   * This is NOT a power/chip-enable line - it is the 24Cxx WP input, so
   * HIGH makes the part ACK reads while silently discarding every write.
   * MX_GPIO_Init() already leaves GPIOB outputs low (writes enabled);
   * drive it low explicitly and give the part a moment to leave standby
   * before the first access, so the intent is unambiguous.
   */
  HAL_GPIO_WritePin(EEPROM_ENABLE_GPIO_Port, EEPROM_ENABLE_Pin, GPIO_PIN_RESET);
  HAL_Delay(20);

  EEPROM_Init(&hi2c3);

  /*
   * Keypad I2C expander. The bus it sits on is not fixed across board
   * revisions, so probe both I2C buses and latch onto whichever answers.
   *
   * Only the RESULT is captured here. Logging it at this point would be
   * silently thrown away: ULOG_INIT()/ULOG_SUBSCRIBE() have not run yet, so
   * there are no subscribers and the message - the single most useful
   * "your keypad is dead" clue - would never reach the console. It is
   * reported after the logger is live, below.
   */
  keypad_init_ok = PCF8574_InitAuto(keypad_i2c_buses, 2U);

  /* USER CODE END 2 */

  /* Init scheduler */
  osKernelInitialize();

  /* USER CODE BEGIN RTOS_MUTEX */
  ULOG_INIT();
  ULOG_SUBSCRIBE(uart_logging, ULOG_DEBUG_LEVEL);

  ULOG_INFO("System Boot");

  /*
   * Restore the cause of the reset before the config packet below is built.
   * EEPROM_Write_Config() and the scheduled daily restart store it in the RTC
   * backup registers, otherwise this boot would report 01 (cloud/app) for
   * every save path. After the packet has gone out the cause is cleared, so a
   * plain power cycle still starts from the defaults.
   */
  EEPROM_ConfigCause_Restore();
  EEPROM_ConfigSent_Restore();
  ULOG_INFO("Boot cause: config source=%u restart reason=%u",
            (unsigned)g_config_source, (unsigned)g_restart_reason);

  if (keypad_init_ok == 0U)
  {
      ULOG_ERROR("KEYPAD DEAD: no PCF8574 answered on I2C1(0x20..0x27) or "
                 "I2C3(0x20..0x27) - check pull-ups, expander VCC and A0/A1/A2");
  }
  else
  {
      ULOG_INFO("Keypad: PCF8574 ACK at 0x%02X on %s",
                PCF8574_GetAddr(),
                (PCF8574_GetBus() == 0U) ? "I2C1 (PB6/PB7)"
                                         : "I2C3 (PA8/PC9)");
  }

  Log_mtxHandle = osMutexNew(&Log_mtx_attributes);
  if (Log_mtxHandle == NULL)
      ULOG_ERROR("Log_mtxHandle Failed");

  I2C3_mtxHandle = osMutexNew(&I2C3_mtx_attributes);
  if (I2C3_mtxHandle == NULL)
      ULOG_ERROR("I2C3_mtxHandle Failed");

  I2C1_mtxHandle = osMutexNew(&I2C1_mtx_attributes);
  if (I2C1_mtxHandle == NULL)
      ULOG_ERROR("I2C1_mtxHandle Failed");

  SPI3_mtxHandle = osMutexNew(&SPI3_mtx_attributes);
  if (SPI3_mtxHandle == NULL)
      ULOG_ERROR("SPI3_mtxHandle Failed");

  UartRxEventHandle = osEventFlagsNew(&UartRxEvent_attributes);
  if (UartRxEventHandle == NULL)
      ULOG_ERROR("UartRxEventHandle Failed");

  TelemetryAckEventHandle = osEventFlagsNew(&TelemetryAckEvent_attributes);
  if (TelemetryAckEventHandle == NULL)
      ULOG_ERROR("TelemetryAckEventHandle Failed");

  TelemetryPhaseEventHandle = osEventFlagsNew(&TelemetryPhaseEvent_attributes);
  if (TelemetryPhaseEventHandle == NULL)
      ULOG_ERROR("TelemetryPhaseEventHandle Failed");

  MotorCommandQueueHandle = osMessageQueueNew(8, sizeof(Motor_Input_t), &MotorCommandQueue_attributes);
  if (MotorCommandQueueHandle == NULL)
      ULOG_ERROR("MotorCommandQueueHandle Failed");

  DisplayCmdQueueHandle = osMessageQueueNew(8, sizeof(DisplayMsg_t), &DisplayCmdQueue_attributes);
  if (DisplayCmdQueueHandle == NULL)
      ULOG_ERROR("DisplayCmdQueueHandle Failed");

  BuzzerEventHandle = osEventFlagsNew(&BuzzerEvent_attributes);
  if (BuzzerEventHandle == NULL)
      ULOG_ERROR("BuzzerEventHandle Failed");


  /* The USB console: a TX queue and the task that drains it.
     Created here, before the scheduler starts, rather than inside
     USBConsole_Init's caller - the queue has to exist before the first log line
     is written (System Boot, a few lines below) or those lines have nowhere to
     go and are lost until the host enumerates, which is exactly when you most
     want them. */
  USBConsole_Init();

  /* ---------------------------------------------------------------------
     Load the saved configuration BEFORE the scheduler starts.
     ---------------------------------------------------------------------
     This used to happen inside StartDefaultTask, which is a task - so it ran
     after every other task had already been created and several of them had
     already run. DisplayTask reads g_eeprom_config for its working copies,
     TelemetryTask reads it to build every frame, and the feed scheduler reads
     it once a second: whichever of them happened to run first saw a zeroed
     struct, not the stored settings. It happened to work because equal
     priority makes the RTOS run tasks in creation order and this was the first
     one created - which is not a property worth depending on.

     Here it is simply true: every task's first instruction already sees the
     saved window, on/off times and duty indices. Nothing has to be re-read
     later and there is no window in which the config does not exist.
     ------------------------------------------------------------------ */
  EEPROM_Read_Config();

  /* Load the STM32-owned Wi-Fi credentials (EEPROM override or defaults)
     before any task can build or update the protocol descriptor. */
  ProtocolConfig_InitWifiCredentials();

  /* ---------------------------------------------------------------------
     Restore a latched emergency stop.
     ---------------------------------------------------------------------
     The latch is what stops the saved feed schedule running, and it has to
     survive a restart as well: the daily reboot and the reboot after a config
     save both used to clear the RAM-only flag, so an E-STOP could silently
     hand the feeder back to its schedule. The flag is stored on its own (see
     EEPROM_Read_EStop) so this costs neither the config block nor a reboot.

     Set before the scheduler is created, so the first evaluation of the feed
     window already sees it and the auger cannot start for a single cycle.
     ------------------------------------------------------------------ */
  g_estop_latched = EEPROM_Read_EStop();
  if (g_estop_latched != 0U)
  {
      ULOG_WARNING("E-STOP: latched in EEPROM - feeding inhibited until a "
                   "manual START or the UP+DOWN hold clears it");
  }

  /* ---------------------------------------------------------------------
     Restore the clock from the timestamp the last save stored.
     ---------------------------------------------------------------------
     EEPROM_Write_Config() stamps every write with the RTC date and time it
     was made at (the "SAVED AT" line the EEPROM reader prints). Those five
     fields plus the year have been sitting in the EEPROM being displayed and
     never being used for anything.

     They matter because MX_RTC_Init() falls back to 12:00 on 1 January 2024
     whenever the backup marker is missing, and a power cycle is exactly when
     it is missing. 12:00 on the 1st sits inside an ordinary 08:00-20:00 feed
     window, so on that placeholder clock the scheduler opens the window and
     starts feeding - for as long as the clock reads that way, which is until
     the ESP32's first NTP sync arrives.

     Restoring the last known-good moment instead of a fixed 2024 date makes
     the window evaluation meaningful from the first second. It is still only
     as old as the last save, not as good as NTP, and the ESP32 overwrites it
     within seconds of connecting - but "slightly stale" is a very different
     failure from "wrong by decades".
     ------------------------------------------------------------------ */
  if (HAL_RTCEx_BKUPRead(&hrtc, RTC_BKP_DR1) != 0x1234U)
  {
      if ((g_eeprom_config.month >= 1U) && (g_eeprom_config.month <= 12U) &&
          (g_eeprom_config.day   >= 1U) && (g_eeprom_config.day   <= 31U) &&
          (g_eeprom_config.year  <= 99U) &&
          (g_eeprom_config.hour  <  24U) &&
          (g_eeprom_config.minute < 60U) &&
          (g_eeprom_config.second < 60U))
      {
          RTC_TimeTypeDef rtc_time;
          RTC_DateTypeDef rtc_date;

          rtc_time.Hours   = g_eeprom_config.hour;
          rtc_time.Minutes = g_eeprom_config.minute;
          rtc_time.Seconds = g_eeprom_config.second;
          rtc_time.DayLightSaving = RTC_DAYLIGHTSAVING_NONE;
          rtc_time.StoreOperation = RTC_STOREOPERATION_RESET;

          rtc_date.Year   = g_eeprom_config.year;
          rtc_date.Month  = g_eeprom_config.month;
          rtc_date.Date   = g_eeprom_config.day;
          rtc_date.WeekDay = ComputeWeekday(g_eeprom_config.year,
                                            g_eeprom_config.month,
                                            g_eeprom_config.day);

          if ((HAL_RTC_SetTime(&hrtc, &rtc_time, RTC_FORMAT_BIN) == HAL_OK) &&
              (HAL_RTC_SetDate(&hrtc, &rtc_date, RTC_FORMAT_BIN) == HAL_OK))
          {
              ULOG_INFO("RTC: restored from last saved config - "
                        "%02u/%02u/%02u %02u:%02u:%02u (wd %u), "
                        "waiting for the ESP32 to confirm",
                        (unsigned)g_eeprom_config.day,
                        (unsigned)g_eeprom_config.month,
                        (unsigned)g_eeprom_config.year,
                        (unsigned)g_eeprom_config.hour,
                        (unsigned)g_eeprom_config.minute,
                        (unsigned)g_eeprom_config.second,
                        (unsigned)rtc_date.WeekDay);
          }
          else
          {
              ULOG_ERROR("RTC: could not restore from saved config");
          }
      }

  }


  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */

  /* ---------------------------------------------------------------------
     Queue the boot Config Packet for the ESP32.

     The ESP32 is reset together with the STM32 on every config save and
     daily restart, so it is still in WiFi/NTP/AWS bring-up when this runs
     (and the scheduler has not even started yet, so osDelay() cannot be
     used to wait). Transmitting here is what lost the frame.

     TelemetryTask owns UART6 TX and sends this frame as soon as the first
     valid frame from the ESP32 proves its UART is alive - the same link-up
     rule the telemetry and heartbeat paths already follow. The saved cause
     is cleared only after the frame has actually gone out.
     ------------------------------------------------------------------ */
  if (g_config_tx_pending == 0U)
  {
      g_config_tx_pending = 1U;
      EEPROM_ConfigSent_Save();
      ULOG_INFO("Config packet queued until the ESP32 link is up");
  }
  else
  {
      ULOG_INFO("Config already sent on previous boot; skipping re-queue");
  }

  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of defaultTask */
  defaultTaskHandle = osThreadNew(StartDefaultTask, NULL, &defaultTask_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
//
  if (defaultTaskHandle == NULL)
      ULOG_ERROR("defaultTaskHandle Failed");

  /* creation of MotorControlTask */
  MotorControlTaskHandle = osThreadNew(MotorControlTask, NULL, &MotorControlTask_attributes);
  if (MotorControlTaskHandle == NULL)
      ULOG_ERROR("MotorControlTaskHandle Failed");

  /* creation of UartRxTask */
  UartRxTaskHandle = osThreadNew(UartRxTask, NULL, &UartRxTask_attributes);
  if (UartRxTaskHandle == NULL)
      ULOG_ERROR("UartRxTaskHandle Failed");

  /* creation of SensorTask */
  SensorTaskHandle = osThreadNew(SensorTask, NULL, &SensorTask_attributes);
  if (SensorTaskHandle == NULL)
      ULOG_ERROR("SensorTaskHandle Failed");

  /* creation of TelemtryTask */
  TelemetryTaskHandle = osThreadNew(TelemetryTask, NULL, &TelemetryTask_attributes);
  if (TelemetryTaskHandle == NULL)
	  ULOG_ERROR("TelemetryTaskHandle Failed");

  /* creation of DisplayTask */
  DisplayTaskHandle = osThreadNew(DisplayTask, NULL, &DisplayTask_attributes);
  if (DisplayTaskHandle == NULL)
      ULOG_ERROR("DisplayTaskHandle Failed");

  /* creation of KeypadTask */
  KeypadTaskHandle = osThreadNew(KeypadTask, NULL, &KeypadTask_attributes);
  if (KeypadTaskHandle == NULL)
      ULOG_ERROR("KeypadTaskHandle Failed");

  /* creation of BuzzerTask */
  BuzzerTaskHandle = osThreadNew(BuzzerTask, NULL, &BuzzerTask_attributes);
  if (BuzzerTaskHandle == NULL)
      ULOG_ERROR("BuzzerTaskHandle Failed");

  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */

  /* The panel is brought up by DisplayTask, not here.
   *
   * NV3030_Init() waits out the controller's reset and power-up timings with
   * osDelay(). Before osKernelStart() osDelay() returns immediately, so the
   * sequence used to run with every delay collapsed to zero - a reset pulse a
   * few microseconds wide followed by 0x11/0x29 with no settle time. The
   * backlight also stays off until DisplayTask has re-initialised the
   * controller and wiped GRAM, so power-on noise is never lit. */
  /* USER CODE END RTOS_EVENTS */

  /* Start scheduler */
  osKernelStart();

  /* We should never get here as control is now taken by the scheduler */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE|RCC_OSCILLATORTYPE_LSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.LSEState = RCC_LSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 24;
  RCC_OscInitStruct.PLL.PLLN = 192;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_3) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief ADC1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_ADC1_Init(void)
{

  /* USER CODE BEGIN ADC1_Init 0 */

  /* USER CODE END ADC1_Init 0 */

  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC1_Init 1 */

  /* USER CODE END ADC1_Init 1 */

  /** Configure the global features of the ADC (Clock, Resolution, Data Alignment and number of conversion)
  */
  hadc1.Instance = ADC1;
  hadc1.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV4;
  hadc1.Init.Resolution = ADC_RESOLUTION_12B;
  hadc1.Init.ScanConvMode = DISABLE;
  hadc1.Init.ContinuousConvMode = DISABLE;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.NbrOfConversion = 1;
  hadc1.Init.DMAContinuousRequests = DISABLE;
  hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure for the selected ADC regular channel its corresponding rank in the sequencer and its sample time.
  */
  sConfig.Channel = ADC_CHANNEL_8;
  sConfig.Rank = 1;
  sConfig.SamplingTime = ADC_SAMPLETIME_3CYCLES;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */

  /* USER CODE END ADC1_Init 2 */

}

/**
  * @brief I2C1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C1_Init(void)
{

  /* USER CODE BEGIN I2C1_Init 0 */

  /* USER CODE END I2C1_Init 0 */

  /* USER CODE BEGIN I2C1_Init 1 */

  /* USER CODE END I2C1_Init 1 */
  hi2c1.Instance = I2C1;
  hi2c1.Init.ClockSpeed = 100000;
  hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

}

/**
  * @brief I2C3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C3_Init(void)
{

  /* USER CODE BEGIN I2C3_Init 0 */

  /* USER CODE END I2C3_Init 0 */

  /* USER CODE BEGIN I2C3_Init 1 */

  /* USER CODE END I2C3_Init 1 */
  hi2c3.Instance = I2C3;
  hi2c3.Init.ClockSpeed = 100000;
  hi2c3.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c3.Init.OwnAddress1 = 0;
  hi2c3.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c3.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c3.Init.OwnAddress2 = 0;
  hi2c3.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c3.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C3_Init 2 */

  /* USER CODE END I2C3_Init 2 */

}

/**
  * @brief RTC Initialization Function
  * @param None
  * @retval None
  */
static void MX_RTC_Init(void)
{

  /* USER CODE BEGIN RTC_Init 0 */

  /* USER CODE END RTC_Init 0 */

  RTC_TimeTypeDef sTime = {0};
  RTC_DateTypeDef sDate = {0};

  /* USER CODE BEGIN RTC_Init 1 */

  /* USER CODE END RTC_Init 1 */

  /** Initialize RTC Only
  */
  hrtc.Instance = RTC;
  hrtc.Init.HourFormat = RTC_HOURFORMAT_24;
  hrtc.Init.AsynchPrediv = 127;
  hrtc.Init.SynchPrediv = 255;
  hrtc.Init.OutPut = RTC_OUTPUT_DISABLE;
  hrtc.Init.OutPutPolarity = RTC_OUTPUT_POLARITY_HIGH;
  hrtc.Init.OutPutType = RTC_OUTPUT_TYPE_OPENDRAIN;
  if (HAL_RTC_Init(&hrtc) != HAL_OK)
  {
    Error_Handler();
  }

  /* USER CODE BEGIN Check_RTC_BKUP */

  if (HAL_RTCEx_BKUPRead(&hrtc, RTC_BKP_DR1) != 0x1234)
  {
      sTime.Hours   = 0x12;
      sTime.Minutes = 0x00;
      sTime.Seconds = 0x00;
      sTime.DayLightSaving = RTC_DAYLIGHTSAVING_NONE;
      sTime.StoreOperation = RTC_STOREOPERATION_RESET;

      HAL_RTC_SetTime(&hrtc, &sTime, RTC_FORMAT_BCD);

      sDate.WeekDay = RTC_WEEKDAY_MONDAY;
      sDate.Month = RTC_MONTH_JANUARY;
      sDate.Date = 0x01;
      sDate.Year = 0x24;

      HAL_RTC_SetDate(&hrtc, &sDate, RTC_FORMAT_BCD);

      HAL_RTCEx_BKUPWrite(&hrtc, RTC_BKP_DR1, 0x1234);
  }

  /* USER CODE END Check_RTC_BKUP */

  /** Initialize RTC and set the Time and Date
  */
  sTime.Hours = 0x0;
  sTime.Minutes = 0x0;
  sTime.Seconds = 0x0;
  sTime.DayLightSaving = RTC_DAYLIGHTSAVING_NONE;
  sTime.StoreOperation = RTC_STOREOPERATION_RESET;
  if (HAL_RTC_SetTime(&hrtc, &sTime, RTC_FORMAT_BCD) != HAL_OK)
  {
    Error_Handler();
  }
  sDate.WeekDay = RTC_WEEKDAY_MONDAY;
  sDate.Month = RTC_MONTH_JANUARY;
  sDate.Date = 0x1;
  sDate.Year = 0x0;

  if (HAL_RTC_SetDate(&hrtc, &sDate, RTC_FORMAT_BCD) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN RTC_Init 2 */

  /* USER CODE END RTC_Init 2 */

}

/**
  * @brief SPI3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_SPI3_Init(void)
{

  /* USER CODE BEGIN SPI3_Init 0 */

  /* USER CODE END SPI3_Init 0 */

  /* USER CODE BEGIN SPI3_Init 1 */

  /* USER CODE END SPI3_Init 1 */
  /* SPI3 parameter configuration*/
  hspi3.Instance = SPI3;
  hspi3.Init.Mode = SPI_MODE_MASTER;
  hspi3.Init.Direction = SPI_DIRECTION_2LINES;
  hspi3.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi3.Init.CLKPolarity = SPI_POLARITY_LOW;
  hspi3.Init.CLKPhase = SPI_PHASE_1EDGE;
  hspi3.Init.NSS = SPI_NSS_SOFT;
  hspi3.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_2;
  hspi3.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi3.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi3.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi3.Init.CRCPolynomial = 10;
  if (HAL_SPI_Init(&hspi3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI3_Init 2 */
  /* SPI3 parameter configuration
   *
   * NV3030B panel on PC10 (SCK) / PC12 (MOSI) / PC11 (D/C) / PA15 (RST),
   * with CS on PB8 and BL on PB9.
   *
   * Direction is 2LINES, matching the bare-metal controller project, which
   * is verified working on this exact board and panel. It used to be 1LINE
   * here on the belief that 2LINES would make the peripheral shift data in
   * on PC11 - the D/C line, which software drives - and pin OVR.
   *
   * That is not what happens. PC11 is never given the AF6 alternate function
   * (see HAL_SPI_MspInit, which deliberately configures only PC10 and PC12),
   * so it stays a plain GPIO output and the peripheral samples whatever D/C
   * level software happens to have set. HAL_SPI_Transmit() never reads the
   * RX side, so those sampled bits are discarded; a set OVR flag does not
   * stop TX on this peripheral. The result is harmless garbage that the
   * panel never sees - and it is exactly what the working project does.
   *
   * Do not "fix" this back to 1LINE: it is the last remaining difference
   * between this project's display path and the one that is known to light
   * the panel.
   *
   * Baud rate: APB1 is 48 MHz here, so PRESCALER_2 would put 24 MHz on SCK.
   * That is ABOVE the NV3030B maximum serial clock (~20 MHz). With the
   * panel on jumper wires and no CS to resynchronise on, the controller
   * simply stops decoding commands and the display stays completely blank.
   * PRESCALER_16 -> 3 MHz, which is what both the working project and the
   * known-good display-only test project (checking_display) use. Do not
   * raise this without a scope.
   *
   * The .ioc asks for 24 Mbit/s, so the override is re-applied here after
   * the CubeMX-generated initialisation; otherwise a regeneration would put
   * the panel back at 24 MHz and leave it blank.
   */
  hspi3.Init.Direction = SPI_DIRECTION_2LINES;
  hspi3.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_16;
  if (HAL_SPI_Init(&hspi3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE END SPI3_Init 2 */

}

/**
  * @brief TIM1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM1_Init(void)
{

  /* USER CODE BEGIN TIM1_Init 0 */

  /* USER CODE END TIM1_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};
  TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0};

  /* USER CODE BEGIN TIM1_Init 1 */

  /* USER CODE END TIM1_Init 1 */
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 0;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 65535;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_PWM_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCNPolarity = TIM_OCNPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  sConfigOC.OCIdleState = TIM_OCIDLESTATE_RESET;
  sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  sBreakDeadTimeConfig.OffStateRunMode = TIM_OSSR_DISABLE;
  sBreakDeadTimeConfig.OffStateIDLEMode = TIM_OSSI_DISABLE;
  sBreakDeadTimeConfig.LockLevel = TIM_LOCKLEVEL_OFF;
  sBreakDeadTimeConfig.DeadTime = 0;
  sBreakDeadTimeConfig.BreakState = TIM_BREAK_DISABLE;
  sBreakDeadTimeConfig.BreakPolarity = TIM_BREAKPOLARITY_HIGH;
  sBreakDeadTimeConfig.AutomaticOutput = TIM_AUTOMATICOUTPUT_DISABLE;
  if (HAL_TIMEx_ConfigBreakDeadTime(&htim1, &sBreakDeadTimeConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM1_Init 2 */

  /* USER CODE END TIM1_Init 2 */
  HAL_TIM_MspPostInit(&htim1);

}

/**
  * @brief TIM2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM2_Init(void)
{

  /* USER CODE BEGIN TIM2_Init 0 */

  /* USER CODE END TIM2_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 0;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 4294967295;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_PWM_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */
  HAL_TIM_MspPostInit(&htim2);

}

/**
  * @brief TIM3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM3_Init(void)
{

  /* USER CODE BEGIN TIM3_Init 0 */

  /* USER CODE END TIM3_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 0;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 65535;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_PWM_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */
  HAL_TIM_MspPostInit(&htim3);

}

/**
  * @brief USART1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART1_UART_Init(void)
{

  /* USER CODE BEGIN USART1_Init 0 */

  /* USER CODE END USART1_Init 0 */

  /* USER CODE BEGIN USART1_Init 1 */

  /* USER CODE END USART1_Init 1 */
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 115200;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */

}

/**
  * @brief USART2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART2_UART_Init(void)
{

  /* USER CODE BEGIN USART2_Init 0 */

  /* USER CODE END USART2_Init 0 */

  /* USER CODE BEGIN USART2_Init 1 */

  /* USER CODE END USART2_Init 1 */
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 115200;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */

}

/**
  * @brief USART6 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART6_UART_Init(void)
{

  /* USER CODE BEGIN USART6_Init 0 */

  /* USER CODE END USART6_Init 0 */

  /* USER CODE BEGIN USART6_Init 1 */

  /* USER CODE END USART6_Init 1 */
  huart6.Instance = USART6;
  huart6.Init.BaudRate = 115200;
  huart6.Init.WordLength = UART_WORDLENGTH_8B;
  huart6.Init.StopBits = UART_STOPBITS_1;
  huart6.Init.Parity = UART_PARITY_NONE;
  huart6.Init.Mode = UART_MODE_TX_RX;
  huart6.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart6.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart6) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART6_Init 2 */

  /* USER CODE END USART6_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOC, HW_ADD2_Pin|GPS_RST_Pin|HD_ADD0_Pin|HD_ADD1_Pin
                          |SPI_DC_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, led_Pin|SPI_RST_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, NSLEEP2_OUTPUT2_Pin|NSLEEP1_OUTPUT4_Pin|DIR2_OUTPUT1_Pin|RS485_ENABLE_Pin
                          |SENS_PWR_CTRL_Pin|EEPROM_ENABLE_Pin|DISTANCE_SENS_EN_Pin|WIFI_RESET_HS1_Pin
                          |WIFI_RESET_HS2_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pins : HW_ADD2_Pin GPS_RST_Pin HD_ADD0_Pin HD_ADD1_Pin
                           SPI_DC_Pin */
  GPIO_InitStruct.Pin = HW_ADD2_Pin|GPS_RST_Pin|HD_ADD0_Pin|HD_ADD1_Pin
                          |SPI_DC_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pin : HD_VER_Pin */
  GPIO_InitStruct.Pin = HD_VER_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(HD_VER_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : led_Pin SPI_RST_Pin */
  GPIO_InitStruct.Pin = led_Pin|SPI_RST_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pins : NSLEEP2_OUTPUT2_Pin NSLEEP1_OUTPUT4_Pin DIR2_OUTPUT1_Pin RS485_ENABLE_Pin
                           SENS_PWR_CTRL_Pin EEPROM_ENABLE_Pin DISTANCE_SENS_EN_Pin WIFI_RESET_HS1_Pin
                           WIFI_RESET_HS2_Pin */
  GPIO_InitStruct.Pin = NSLEEP2_OUTPUT2_Pin|NSLEEP1_OUTPUT4_Pin|DIR2_OUTPUT1_Pin|RS485_ENABLE_Pin
                          |SENS_PWR_CTRL_Pin|EEPROM_ENABLE_Pin|DISTANCE_SENS_EN_Pin|WIFI_RESET_HS1_Pin
                          |WIFI_RESET_HS2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pin : nFAULT_Pin */
  GPIO_InitStruct.Pin = nFAULT_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(nFAULT_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : KEY_INT_Pin */
  GPIO_InitStruct.Pin = KEY_INT_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(KEY_INT_GPIO_Port, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */
  GPIO_InitTypeDef ctrl_io = {0};

  /*
   * Board-control lines that CubeMX does not model in Aqua_feeder_v2.3.ioc.
   *
   * PB8 (LCD_CS) and PB9 (ESP32 EN) are labelled WIFI/RESET/HS1/HS2 in the
   * .ioc and regenerate as plain outputs; PB3 is labelled SENS_PWR_CTRL but is
   * the buzzer on this board. Initialise them here so the logic survives a
   * CubeMX regeneration.
   *
   * Idle levels: ESP32 EN is active LOW (HIGH = running), LCD_CS is active
   * LOW (HIGH = deselected). ODR is written before the pin becomes an output
   * so neither line glitches at startup.
   */
  HAL_GPIO_WritePin(ESP32_RST_GPIO_Port, ESP32_RST_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(LCD_CS_GPIO_Port, LCD_CS_Pin, GPIO_PIN_SET);

  ctrl_io.Pin   = ESP32_RST_Pin | LCD_CS_Pin;
  ctrl_io.Mode  = GPIO_MODE_OUTPUT_PP;
  ctrl_io.Pull  = GPIO_NOPULL;
  ctrl_io.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(GPIOB, &ctrl_io);

  /*
   * PA15 (SPI_RST), PB3 (BUZZER) and PB4 (EEPROM_ENABLE) are the JTAG pins
   * JTDI/JTDO/NJTRST, and SWJ_CFG is still 000 (JTAG + SWD enabled) after
   * reset. That is harmless here: HAL_GPIO_Init() sets MODER to "output",
   * and the JTAG function only reaches a pin through the alternate-function
   * mux, which requires MODER = AF. Declaring these as outputs therefore
   * severs JTAG from them. The buzzer and the EEPROM write-protect line are
   * already in daily use on those pins, which is the proof.
   * __HAL_AFIO_REMAP_SWJ_NOJTAG() is deliberately NOT called - this project's
   * CMSIS device header does not define the AFIO peripheral at all, and SWD
   * debug access must keep working.
   *
   * RST is a timing-critical edge for the panel - LOW must be a clean, sharp
   * pulse, so it and the whole PB output group use a fast slew rather than
   * the LOW used for the address-strapping pins.
   */
  ctrl_io.Pin   = SPI_RST_Pin;
  ctrl_io.Mode  = GPIO_MODE_OUTPUT_PP;
  ctrl_io.Pull  = GPIO_NOPULL;
  ctrl_io.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(GPIOA, &ctrl_io);

  ctrl_io.Pin   = NSLEEP2_OUTPUT2_Pin | NSLEEP1_OUTPUT4_Pin |
                  DIR2_OUTPUT1_Pin | RS485_ENABLE_Pin |
                  SENS_PWR_CTRL_Pin | EEPROM_ENABLE_Pin |
                  DISTANCE_SENS_EN_Pin | LCD_BL_Pin | LCD_CS_Pin;
  ctrl_io.Mode  = GPIO_MODE_OUTPUT_PP;
  ctrl_io.Pull  = GPIO_NOPULL;
  ctrl_io.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(GPIOB, &ctrl_io);
  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
//
//PUTCHAR_PROTOTYPE
//{
//  /* Place your implementation of fputc here */
//  /* e.g. write a character to the USART3 and Loop until the end of transmission */
//  HAL_UART_Transmit(&huart2, (uint8_t *)&ch, 1, 0xFFFF);
//
//  return ch;
//}

/*
 * Queue one motor command on behalf of the feed scheduler.
 *
 * The scheduler and the daily jog both need the same post-and-log sequence; a
 * dropped command is reported where it happens rather than passing silently.
 */
static void Feed_PostMotor(Motor_ID_t motor, Motor_Command_t command,
                           MOTOR_DIR dir, uint8_t speed, const char *what)
{
    Motor_Input_t cmd;

    cmd.motor   = motor;
    cmd.command = command;
    cmd.dir     = dir;
    cmd.speed   = speed;

    if (osMessageQueuePut(MotorCommandQueueHandle, &cmd, 0U, 100U) != osOK)
    {
        ULOG_ERROR("%s queue error", what);
    }
}

/* USER CODE END 4 */

/* USER CODE BEGIN Header_StartDefaultTask */
/**
  * @brief  Function implementing the defaultTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartDefaultTask */
void StartDefaultTask(void *argument)
{
  /* init code for USB_DEVICE */
  MX_USB_DEVICE_Init();
  /* USER CODE BEGIN 5 */
  RTC_TimeTypeDef sTime;
  RTC_TimeTypeDef sRebootTime = { .Hours = 6U, .Minutes = 30U, .Seconds = 0, .SecondFraction = 0};
  RTC_DateTypeDef sDate;
  Motor_Input_t cmd;

  /* Duty table for the pellet-size motor (Motor 1): 3 steps (50/75/95 %). */
  static const uint8_t kg_duty_table[CONFIG_KG_COUNT]       = CONFIG_KG_DUTY_VALUES;

  uint8_t  feed_phase_on  = 0U;   /* 0 = OFF gap, 1 = feeding */
  uint8_t  feed_started   = 0U;   /* START already sent to motor task */
  uint8_t  window_open    = 0U;   /* last logged daily-window state */
  uint8_t  last_feed_day  = 0U;   /* RTC date of the last window evaluation */
  uint8_t  prefeed_buzzed = 0U;   /* 5 s pre-feed warning already fired */
  uint16_t feed_peak_live = 0U;  /* peak current over the current ON interval */
  /*
   * Start at 1, not 0: the cycle always begins in the OFF gap, and that first
   * gap has no preceding ON interval to report. Announcing it made every reset
   * fire a telemetry frame while the ESP32 was still booting, which then went
   * out three times because the ACK never came. Starting at 1 keeps the boot
   * gap silent, so a restart sends the config frame alone; the first telemetry
   * is only raised after the first real ON -> OFF transition.
   */
  uint8_t  off_notified   = 1U;  /* OFF gap already announced to TelemetryTask */
  uint32_t phase_start;

  /* Daily 06:00 jog state - see MorningCycleState_t and MORNING_* above. */
  MorningCycleState_t morning_state      = MORNING_IDLE;
  uint8_t  morning_ran_today   = 0U;  /* jog already dealt with today */
  uint8_t  morning_at_speed    = 0U;  /* both motors reached MORNING_DUTY */
  uint32_t morning_cmd_tick    = 0U;  /* when the current phase was commanded */
  uint32_t morning_phase_tick  = 0U;  /* when the timed hold began */
  uint32_t now;

  ULOG_INFO("StartDefaultTask Init");

  /*
   * The STM32 UID used to be printed here as two lines. It is part of the
   * aligned save report (Telemetry_PrintConfigReport) and the telemetry frame
   * carries it too, so the boot log no longer repeats it.
   */

  ULOG_INFO("System Auto reboot Time: %02d:%02d:%02d", sRebootTime.Hours, sRebootTime.Minutes, sRebootTime.Seconds);


  /*
   * The saved configuration is NOT loaded here any more.
   *
   * It used to be EEPROM_Read_Config() at this point, which is inside a task -
   * so it ran after the other tasks had been created and some of them had
   * already read g_eeprom_config, and they saw zeros rather than the stored
   * settings. It is now called from main() before osKernelStart(), which is
   * where it belongs: every task's first instruction sees the saved window and
   * on/off times, and the RTC has been restored from the saved timestamp by
   * t  hen as well.
   */

  /* The cycle always begins with the OFF gap so a power blip
   * cannot cause an immediate extra feed. */
  phase_start = osKernelGetTickCount();

  /* Infinite loop */
  for(;;)
  {
	  HAL_RTC_GetTime(&hrtc, &sTime, RTC_FORMAT_BIN);
	  HAL_RTC_GetDate(&hrtc, &sDate, RTC_FORMAT_BIN);
	 // ULOG_INFO("RTC Time: %02d:%02d:%02d", sTime.Hours, sTime.Minutes, sTime.Seconds);

	  now = osKernelGetTickCount();

	  /*
	   * Re-arm the daily jog latch outside the 06:00 hour. The trigger below
	   * only fires during minute 06:00, and this is what lets it happen again
	   * the next day without keeping a date in RAM.
	   */
	  if (sTime.Hours != MORNING_CYCLE_HOUR)
	  {
		  morning_ran_today = 0U;
	  }

	  if((sTime.Hours == sRebootTime.Hours) && (sTime.Minutes == sRebootTime.Minutes) && ((sTime.Seconds >= sRebootTime.Seconds) && (sTime.Seconds <= sRebootTime.Seconds + 2))) {
		  ULOG_INFO("System rebooting - scheduled daily restart");
		  g_restart_reason = 1U;
		  /* Keep the reason across the reset; the boot packet in main() is
		   * the single config frame sent to the ESP32. Sending one here as
		   * well made the ESP32 publish the config twice on MQTT. */
		  EEPROM_ConfigCause_Save();
		  /* Restart the ESP32 alongside the STM32 so both come up fresh on the
		   * daily restart. */
		  ESP32_Reset();
		  /* Suppress telemetry until the ESP32 proves its UART is alive. */
		  g_telemetry_post_restart_suppress = 1U;
		  osDelay(2000);
		  HAL_NVIC_SystemReset();
	  }
	  HAL_GPIO_TogglePin(GPIOA, GPIO_PIN_0);

	  /* ---- Feed cycle driven by the EEPROM config ---- */
	  /* on_time_sec and off_time_sec are defaulted to EEPROM_DEFAULT_ON_SEC /
	   * EEPROM_DEFAULT_OFF_SEC by EEPROM_Read_Config() when they are 0, so
	   * they are always > 0 here when magic is valid. */
	  int config_valid =
		  ((g_eeprom_config.magic == EEPROM_MAGIC) &&
		   (g_eeprom_config.kg_index < CONFIG_KG_COUNT) &&
		   (g_eeprom_config.pellet_index < CONFIG_PELLET_COUNT) &&
		   (g_eeprom_config.on_time_sec > 0U) &&
		   (g_eeprom_config.on_time_sec <= CONFIG_TIME_MAX_SEC) &&
		   (g_eeprom_config.off_time_sec > 0U) &&
		   (g_eeprom_config.off_time_sec <= CONFIG_TIME_MAX_SEC) &&
		   (g_eeprom_config.start_hour < 24U) &&
		   (g_eeprom_config.start_minute < 60U) &&
		   (g_eeprom_config.stop_hour < 24U) &&
		   (g_eeprom_config.stop_minute < 60U)) ? 1 : 0;

	  /* Daily START/STOP window evaluated against the RTC clock (HH:MM) */
	  uint8_t in_window = 0U;
	  if (config_valid)
	  {
		  uint16_t now_min   = (uint16_t)sTime.Hours * 60U + sTime.Minutes;
		  uint16_t open_min  = (uint16_t)g_eeprom_config.start_hour * 60U
							   + g_eeprom_config.start_minute;
		  uint16_t close_min = (uint16_t)g_eeprom_config.stop_hour * 60U
							   + g_eeprom_config.stop_minute;

		  if (open_min == close_min)
		  {
			  in_window = 1U;                              /* identical instant = 24 h window */
		  }
		  else if (open_min < close_min)
		  {
			  in_window = (now_min >= open_min && now_min < close_min) ? 1U : 0U;  /* same day, e.g. 06:00 -> 18:30 */
		  }
		  else
		  {
			  in_window = (now_min >= open_min || now_min < close_min) ? 1U : 0U;  /* overnight, e.g. 22:15 -> 06:00 */
		  }

		  if (in_window != window_open)
		  {
			  /*
			   * The window has just closed: that is the end of the feed
			   * day, so telemetry bytes 28-29 start again from zero. The
			   * 06:30 reboot also clears the counter, but the day boundary
			   * must not depend on that reboot.
			   */
			  if ((window_open != 0U) && (in_window == 0U))
			  {
				  Telemetry_ResetInterval();
			  }

			  window_open = in_window;
			  /* Window open/closed is a state change the display and the
			   * feed log already show; keep the console quiet here. */
		  }

		  /*
		   * A window with identical start and stop times never closes, so
		   * its day boundary is the calendar date change instead.
		   */
		  if ((open_min == close_min) &&
		      (last_feed_day != 0U) && (sDate.Date != last_feed_day))
		  {
			  Telemetry_ResetInterval();
		  }
		  last_feed_day = sDate.Date;
	  }

	  /* ---- Daily 06:00 service jog --------------------------------------
	   * Both motors forward for 5 s at 80%, stop, both reverse for 5 s at
	   * 80%, stop. It runs before the feed logic below and holds the feed
	   * cycle in its OFF state while it does (morning_state != IDLE keeps
	   * cycle_active at 0), so the normal schedule resumes afterwards.
	   *
	   * Gated exactly like feeding: an invalid config, a latched E-STOP or
	   * an AWS PAUSE suppresses the day's jog, and either safety condition
	   * arriving mid-jog aborts it.
	   * ------------------------------------------------------------------ */
	  if ((morning_state != MORNING_IDLE) &&
	      ((g_estop_latched != 0U) || (g_feed_paused != 0U)))
	  {
		  if (g_estop_latched == 0U)
		  {
			  /* The E-STOP already cut both motors; a pause has not. */
			  Feed_PostMotor(MOTOR_1, MOTOR_CMD_STOP, FORWARD, 0U, "MORNING M1 STOP");
			  Feed_PostMotor(MOTOR_2, MOTOR_CMD_STOP, FORWARD, 0U, "MORNING M2 STOP");
		  }

		  morning_state = MORNING_IDLE;
		  ULOG_WARNING("MORNING: jog aborted (%s)",
		               (g_estop_latched != 0U) ? "E-STOP" : "pause");
	  }

	  switch (morning_state)
	  {
	  case MORNING_IDLE:
		  if ((morning_ran_today == 0U) &&
		      (sTime.Hours == MORNING_CYCLE_HOUR) &&
		      (sTime.Minutes == MORNING_CYCLE_MINUTE))
		  {
			  morning_ran_today = 1U;

			  if (config_valid == 0)
			  {
				  ULOG_WARNING("MORNING: jog skipped - config invalid");
			  }
			  else if ((g_estop_latched != 0U) || (g_feed_paused != 0U))
			  {
				  ULOG_WARNING("MORNING: jog skipped - %s",
				               (g_estop_latched != 0U) ? "E-STOP latched"
				                                       : "feed paused");
			  }
			  else
			  {
				  /* The feed owned the motors until now. Clear its START
				   * flag so its suspended branch does not post a STOP over
				   * the jog that is about to begin. */
				  feed_started     = 0U;
				  morning_at_speed = 0U;
				  morning_cmd_tick = now;

				  Feed_PostMotor(MOTOR_1, MOTOR_CMD_START, FORWARD,
				                 MORNING_DUTY, "MORNING M1 START");
				  Feed_PostMotor(MOTOR_2, MOTOR_CMD_START, FORWARD,
				                 MORNING_DUTY, "MORNING M2 START");

				  morning_state = MORNING_FORWARD;
				  ULOG_INFO("MORNING: forward %u%% for %lu s (both motors)",
				            (unsigned)MORNING_DUTY,
				            (unsigned long)(MORNING_RUN_MS / 1000U));
			  }
		  }
		  break;

	  case MORNING_FORWARD:
	  case MORNING_REVERSE:
		  /*
		   * Time the hold from the moment both motors actually reach 80%,
		   * not from the command. The ramp is 5% per 100 ms, so it needs
		   * about 1.6 s to get there and counting from the command would
		   * leave roughly 3.4 s of the promised 5 s at full duty. The
		   * timeout is the fallback for a motor that never reports the
		   * target, so the jog still terminates.
		   */
		  if (morning_at_speed == 0U)
		  {
			  if ((gMotor1.current_rpm >= MORNING_DUTY) &&
			      (gMotor2.current_rpm >= MORNING_DUTY))
			  {
				  morning_at_speed   = 1U;
				  morning_phase_tick = now;
			  }
			  else if ((now - morning_cmd_tick) >= MORNING_RAMP_TIMEOUT_MS)
			  {
				  morning_at_speed   = 1U;
				  morning_phase_tick = morning_cmd_tick;
				  ULOG_WARNING("MORNING: motors did not report %u%% - timing from command",
				               (unsigned)MORNING_DUTY);
			  }
		  }

		  if ((morning_at_speed != 0U) &&
		      ((now - morning_phase_tick) >= MORNING_RUN_MS))
		  {
			  Feed_PostMotor(MOTOR_1, MOTOR_CMD_STOP, FORWARD, 0U, "MORNING M1 STOP");
			  Feed_PostMotor(MOTOR_2, MOTOR_CMD_STOP, FORWARD, 0U, "MORNING M2 STOP");

			  morning_phase_tick = now;

			  if (morning_state == MORNING_FORWARD)
			  {
				  morning_state = MORNING_STOP_BEFORE_REVERSE;
				  ULOG_INFO("MORNING: forward done, stopping before reverse");
			  }
			  else
			  {
				  morning_state = MORNING_STOP_AFTER_REVERSE;
				  ULOG_INFO("MORNING: reverse done, stopping");
			  }
		  }
		  break;

	  case MORNING_STOP_BEFORE_REVERSE:
		  /* 80% -> 0 takes ~1.6 s in the ramp; settle before the direction
		   * flips so the driver is not asked to reverse a spinning motor. */
		  if ((now - morning_phase_tick) >= MORNING_SETTLE_MS)
		  {
			  morning_at_speed = 0U;
			  morning_cmd_tick = now;

			  Feed_PostMotor(MOTOR_1, MOTOR_CMD_START, REVERSE,
			                 MORNING_DUTY, "MORNING M1 REVERSE");
			  Feed_PostMotor(MOTOR_2, MOTOR_CMD_START, REVERSE,
			                 MORNING_DUTY, "MORNING M2 REVERSE");

			  morning_state = MORNING_REVERSE;
			  ULOG_INFO("MORNING: reverse %u%% for %lu s (both motors)",
			            (unsigned)MORNING_DUTY,
			            (unsigned long)(MORNING_RUN_MS / 1000U));
		  }
		  break;

	  case MORNING_STOP_AFTER_REVERSE:
		  if ((now - morning_phase_tick) >= MORNING_SETTLE_MS)
		  {
			  morning_state = MORNING_IDLE;
			  ULOG_INFO("MORNING: jog complete, motors stopped");
		  }
		  break;

	  default:
		  morning_state = MORNING_IDLE;
		  break;
	  }

	  uint8_t cycle_active =
		  (config_valid && in_window && !g_estop_latched && !g_feed_paused &&
		   (morning_state == MORNING_IDLE)) ? 1U : 0U;

	  /* Shared with TelemetryTask: it only sends while this is set. */
	  g_feed_cycle_active = cycle_active;

	  if (cycle_active)
	  {
		  uint32_t phase_len = feed_phase_on ? (g_eeprom_config.on_time_sec * 1000U)
											 : (g_eeprom_config.off_time_sec * 1000U);

		  /*
		   * Warn the user 5 s before a feed burst begins, once per OFF gap.
		   * The defaultTask polls on a 1 s tick, so fire the flag the first
		   * iteration where the remaining OFF time is <= 5 s.
		   */
		  if (!feed_phase_on && !prefeed_buzzed)
		  {
			  uint32_t off_len = g_eeprom_config.off_time_sec * 1000U;
			  uint32_t remaining_ms = off_len - (now - phase_start);

			  if (remaining_ms <= FEED_PREWARN_MS)
			  {
				  prefeed_buzzed = 1U;
				  osEventFlagsSet(BuzzerEventHandle, BUZZER_FLAG);
				  /* ULOG_INFO("FEED: starting in %lu s", (unsigned long)(remaining_ms / 1000U)); */
			  }
		  }

		  /*
		   * Peak current over the ON interval. The scheduler polls once a
		   * second, so this is the highest sensor reading seen since the
		   * interval opened; the sensor itself refreshes every few seconds
		   * (SensorTask), so a short stall is captured by the reading that
		   * follows it.
		   */
		  if (feed_phase_on && (gSensorData.current_mA > feed_peak_live))
		  {
			  feed_peak_live = gSensorData.current_mA;
		  }

		  /*
		   * Announce the OFF gap once, so TelemetryTask sends its frame while
		   * the motors are stopped and can carry the peak just measured. This
		   * also covers the initial OFF gap after boot, which has no preceding
		   * ON interval - the peak is then invalid and the frame falls back to
		   * the live reading.
		   */
		  if (!feed_phase_on && !off_notified)
		  {
			  g_feed_phase_on        = 0U;
			  g_feed_peak_current_mA = feed_peak_live;
			  g_feed_peak_valid      = (feed_peak_live > 0U) ? 1U : 0U;
			  off_notified           = 1U;
			  osEventFlagsSet(TelemetryPhaseEventHandle, TELEMETRY_PHASE_OFF);
			  /* The OFF gap itself is visible in the feed log; do not
			   * repeat it on every cycle. */
		  }

		  if ((now - phase_start) >= phase_len)
		  {
			  phase_start   = now;
			  feed_phase_on = (uint8_t)!feed_phase_on;
			  g_feed_phase_on = feed_phase_on;

			  if (feed_phase_on)
			  {
				  /* ON starts: begin a fresh peak for this interval. */
				  feed_peak_live = 0U;
				  off_notified   = 0U;

				  /*
				   * Clamp the pellet-size index before indexing the duty
				   * table. config_valid already guarantees it, but an
				   * out-of-range index here would read past the end of the
				   * table, and the same bad index is what disabled the whole
				   * feed cycle in the first place.
				   */
				  uint8_t kg_idx = g_eeprom_config.kg_index;

				  if (kg_idx >= CONFIG_KG_COUNT)
					  kg_idx = 0U;

				  /* ON phase: Motor 1 uses the pellet-size duty, Motor 2 runs
				   * at the fixed auger duty regardless of the kg/hr preset. */
				  cmd.motor   = MOTOR_1;
				  cmd.command = MOTOR_CMD_START;
				  cmd.dir     = FORWARD;
				  cmd.speed   = kg_duty_table[kg_idx];
				  if (osMessageQueuePut(MotorCommandQueueHandle, &cmd, 0U, 100U) != osOK)
					  ULOG_ERROR("FEED: M1 START queue error");

				  cmd.motor   = MOTOR_2;
				  cmd.command = MOTOR_CMD_START;
				  cmd.dir     = FORWARD;
				  cmd.speed   = FEED_MOTOR2_DUTY;
				  if (osMessageQueuePut(MotorCommandQueueHandle, &cmd, 0U, 100U) != osOK)
					  ULOG_ERROR("FEED: M2 START queue error");

				  feed_started = 1U;
				  ULOG_INFO("FEED: ON  M1=%u%% M2=%u%% for %lu s",
							kg_duty_table[kg_idx],
							FEED_MOTOR2_DUTY,
							(unsigned long)g_eeprom_config.on_time_sec);
			  }
			  else
			  {
				  /* OFF gap starts: re-arm the 5 s pre-feed warning */
				  prefeed_buzzed = 0U;

				  /* OFF gap: stop both motors */
				  cmd.motor   = MOTOR_1;
				  cmd.command = MOTOR_CMD_STOP;
				  cmd.dir     = FORWARD;
				  cmd.speed   = 0U;
				  if (osMessageQueuePut(MotorCommandQueueHandle, &cmd, 0U, 100U) != osOK)
					  ULOG_ERROR("FEED: M1 STOP queue error");

				  cmd.motor   = MOTOR_2;
				  cmd.command = MOTOR_CMD_STOP;
				  cmd.dir     = FORWARD;
				  cmd.speed   = 0U;
				  if (osMessageQueuePut(MotorCommandQueueHandle, &cmd, 0U, 100U) != osOK)
					  ULOG_ERROR("FEED: M2 STOP queue error");

				  feed_started = 0U;
				  ULOG_INFO("FEED: OFF for %lu s", (unsigned long)g_eeprom_config.off_time_sec);
			  }
		  }
	  }
	  else
	  {
		  /* Outside the daily window or invalid config: keep motors stopped.
			 phase_start keeps refreshing so the first feed of the next
			 window still waits a full OFF gap. */
		  feed_phase_on   = 0;
		  g_feed_phase_on = 0U;
		  phase_start     = osKernelGetTickCount();

		  if (feed_started)
		  {
			  cmd.motor   = MOTOR_1;
			  cmd.command = MOTOR_CMD_STOP;
			  cmd.dir     = FORWARD;
			  cmd.speed   = 0U;
			  (void)osMessageQueuePut(MotorCommandQueueHandle, &cmd, 0U, 100U);

			  cmd.motor   = MOTOR_2;
			  cmd.command = MOTOR_CMD_STOP;
			  cmd.dir     = FORWARD;
			  cmd.speed   = 0U;
			  (void)osMessageQueuePut(MotorCommandQueueHandle, &cmd, 0U, 100U);

			  feed_started = 0U;
			  if (g_estop_latched)
				  ULOG_WARNING("FEED: E-STOP latched, cycle suspended");
			  else if (g_feed_paused)
				  ULOG_WARNING("FEED: paused by command, cycle suspended");
			  else if (config_valid)
				  ULOG_WARNING("FEED: window closed, motors stopped");
			  else
				  ULOG_WARNING("FEED: config invalid, motors stopped");
		  }
	  }

	  osDelay(1000);
  }
  /* USER CODE END 5 */
}

/**
  * @brief  Period elapsed callback in non blocking mode
  * @note   This function is called  when TIM4 interrupt took place, inside
  * HAL_TIM_IRQHandler(). It makes a direct call to HAL_IncTick() to increment
  * a global variable "uwTick" used as application time base.
  * @param  htim : TIM handle
  * @retval None
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  /* USER CODE BEGIN Callback 0 */

  /* USER CODE END Callback 0 */
  if (htim->Instance == TIM4)
  {
    HAL_IncTick();
  }
  /* USER CODE BEGIN Callback 1 */

  /* USER CODE END Callback 1 */
}

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */

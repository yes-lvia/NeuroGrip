/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : NeuroGrip - wearable system supporting the assessment of
  *                   Parkinson's motor signs (rest tremor, pinch, finger tapping)
  ******************************************************************************
  * Peripherals:
  *   TIM6   -> 200 Hz sampling trigger (TRGO)
  *   ADC1   -> FSR402 force sensor (PA0)
  *   I2C1   -> MPU-6500 IMU and SSD1306 display (400 kHz)
  *   I2C3   -> DS1307 real-time clock (100 kHz)
  *   USART2 -> data log to the PC (115200 baud, DMA)
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "adc.h"
#include "dma.h"
#include "i2c.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "stdio.h"
#include "string.h"
#include "neurogrip_types.h"
#include "acq_sync.h"
#include "mpu6500.h"
#include "neurogrip_dsp.h"
#include "oled_ui.h"
#include "test_fsm.h"
#include "visit_log.h"
#include "ds1307.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* Status LED: LD2 on the Nucleo board (PA5) */
#define LED_PORT                GPIOA                           /* LED port */
#define LED_PIN                 GPIO_PIN_5                      /* LED pin */
#define LED_OK_SAMPLES          100U                            /* 1 Hz blinking: idle (toggle every 0.5 s) */
#define LED_FAULT_SAMPLES       20U                             /* 5 Hz blinking: sensor fault (toggle every 0.1 s) */

/* During the tests the signals are sent to the PC in CSV format, one sample out of 2 (100 Hz):
 * a row of about 80 characters at 115200 baud takes 7 ms, less than the 10 ms available. */
#define CSV_DECIMATION          2U                              /* One sample sent out of 2 */
#define CSV_SIZE                128U                            /* CSV row size */

/* DS1307 clock setting: update rtc_time, build with 1 and run once; then set it back to 0,
 * otherwise at every power-on the clock returns to the time written in the code. */
#define RTC_SET_TIME            0                               /* 0 = time not modified */
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
static char             csv_line[CSV_SIZE];                     /* CSV row being transmitted */
static volatile uint8_t transmitting = 0;                       /* 1 = DMA transmission in progress */
static uint8_t          csv_active   = 0;                       /* 1 = CSV header already sent */
#if RTC_SET_TIME
static const DS1307_DateTimeTypeDef rtc_time =
{
    /* Date and time to be set */
    .seconds = 0, .minutes = 0, .hours = 12, .day = 6, .date = 26, .month = 12, .year = 26
};
#endif
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
static void csv_send(int length);
static void csv_task(const SensorPacket_t *pkt);
static void led_task(void);
static void fault_task(void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */
  SensorPacket_t pkt;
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
  MX_DMA_Init();
  MX_ADC1_Init();
  MX_TIM6_Init();
  MX_I2C3_Init();
  MX_I2C1_Init();
  MX_USART2_UART_Init();
  /* USER CODE BEGIN 2 */

  HAL_Delay(100);                                               /* Startup of MPU-6500 and SSD1306 after power-on */

  printf("\r\nNeuroGrip\r\n");

  /* Display (I2C1) and clock (I2C3), before starting the sampling */
  if (OLED_Init() != HAL_OK)
      printf("OLED not detected\r\n");

#if RTC_SET_TIME
  if ((ds1307rtc_init(&hi2c3) != DS1307_OK) || (ds1307rtc_set_date_time(&rtc_time) != DS1307_OK))
      printf("DS1307 setting error\r\n");
#endif
  if (!VisitLog_Init(&hi2c3))
      printf("Date and time not available\r\n");

  /* 200 Hz acquisition: TIM6 -> TRGO -> ADC1 (FSR), then IMU reading on I2C1 */
  if (AcqSync_Init(&hadc1, &htim6, &hi2c1) != HAL_OK)
  {
      printf("ADC1/TIM6 start error\r\n");
      Error_Handler();
  }
  printf("WHO_AM_I = 0x%02X\r\n", MPU6500_GetWhoAmI());

  FSM_Init();

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
      /* A new sample every 5 ms: during a test the following operations must finish within this time.
       * The longer messages (events and results) are sent only before or after the analyzed samples. */
      if (AcqSync_Process(&pkt))
      {
          DSP_ProcessPacket(&pkt);
          csv_task(&pkt);
          FSM_Update();

          /* Display: send one page or draw, never both in the same sample */
          if (!OLED_Task())
              FSM_Draw();

          led_task();
          fault_task();
      }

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
  HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1_BOOST);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = RCC_PLLM_DIV4;
  RCC_OscInitStruct.PLL.PLLN = 85;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV2;
  RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2;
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
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

/* printf over the UART (polling mode). Waits for the end of any DMA transmission in progress. */
int _write(int file, char *ptr, int len)
{
    uint32_t start = HAL_GetTick();

    while (transmitting && ((HAL_GetTick() - start) < 15U))     /* DMA in progress, wait 15 ms at most */
    {
    }
    HAL_UART_Transmit(&huart2, (uint8_t *)ptr, len, HAL_MAX_DELAY);
    return len;
}

/* End of the ADC conversion */
void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc)
{
    AcqSync_AdcConvCpltCallback(hadc);
}

/* End of the UART transmission */
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart == &huart2)
        transmitting = 0;
}

/* Sends a CSV row */
static void csv_send(int length)
{
    if ((length <= 0) || (length >= (int)CSV_SIZE))
        return;

    transmitting = 1;
    if (HAL_UART_Transmit_DMA(&huart2, (uint8_t *)csv_line, (uint16_t)length) != HAL_OK)
        transmitting = 0;                                       /* Start failed: UART free */
}

/* During a test: the header first, then one row every CSV_DECIMATION samples */
static void csv_task(const SensorPacket_t *pkt)
{
    if (DSP_GetState() != DSP_RUNNING)
    {
        csv_active = 0;                                         /* Header to be sent at the next test */
        return;
    }
    if (transmitting)
        return;                                                 /* csv_line is still in use by the DMA */

    if (!csv_active)
    {
        csv_active = 1;
        csv_send(DSP_FormatCsvHeader(csv_line, CSV_SIZE));
    }
    else if ((pkt->sample_index % CSV_DECIMATION) == 0U)
    {
        csv_send(DSP_FormatCsvLine(csv_line, CSV_SIZE, pkt));
    }
}

/* LD2: steady on during a test, slow blinking when idle, fast blinking with a sensor fault */
static void led_task(void)
{
    static uint16_t count = 0;                                  /* Samples since the last toggle */
    uint16_t limit = (AcqSync_GetActiveFaults() == FAULT_NONE) ? LED_OK_SAMPLES : LED_FAULT_SAMPLES;

    if (FSM_GetState() == FSM_RUN)
    {
        HAL_GPIO_WritePin(LED_PORT, LED_PIN, GPIO_PIN_SET);
        return;
    }
    count++;
    if (count >= limit)                                         /* Half period elapsed */
    {
        count = 0;
        HAL_GPIO_TogglePin(LED_PORT, LED_PIN);
    }
}

/* Sends every fault change over the UART (sensors and clock) */
static void fault_task(void)
{
    static uint16_t last_faults = FAULT_NONE;                   /* Last faults sent */
    uint16_t faults = AcqSync_GetActiveFaults();

    if (!VisitLog_RtcOk())
        faults |= FAULT_RTC;

    if (faults != last_faults)
    {
        printf("# FAULT 0x%04X -> 0x%04X\r\n", last_faults, faults);
        last_faults = faults;
    }
}

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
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
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */

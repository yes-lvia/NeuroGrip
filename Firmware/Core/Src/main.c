/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : NeuroGrip
  ******************************************************************************

  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"                                               /* General definitions and HAL */
#include "adc.h"                                                /* ADC1: FSR sensor */
#include "dma.h"                                                /* DMA: UART transmission */
#include "i2c.h"                                                /* I2C1 and I2C3 */
#include "tim.h"                                                /* TIM6: sampling */
#include "usart.h"                                              /* USART2: connection to the PC */
#include "gpio.h"                                               /* LED and button */

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "stdio.h"                                              /* printf */
#include "string.h"                                             /* String functions */
#include "neurogrip_types.h"                                    /* Data packet and faults */
#include "acq_sync.h"                                           /* Synchronous acquisition */
#include "mpu6500.h"                                            /* IMU driver */
#include "neurogrip_dsp.h"                                      /* Signal processing */
#include "oled_ui.h"                                            /* Display screens */
#include "test_fsm.h"                                           /* Visit sequence */
#include "visit_log.h"                                          /* Events with date and time */
#include "ds1307.h"                                             /* Clock driver */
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
#define LED_FAULT_SAMPLES       20U                             /* 5 Hz blinking: fault (toggle every 0.1 s) */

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
#if RTC_SET_TIME                                                /* Only if the time must be set */
static const DS1307_DateTimeTypeDef rtc_time =                  /* Initial time (.day: 1 = Monday ... 7 = Sunday) */
{
    /* Date and time to be set */
    .seconds = 0, .minutes = 0, .hours = 12, .day = 6, .date = 26, .month = 12, .year = 26
};
#endif                                                          /* End of the conditional block */
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);                                  /* Clock configuration */
/* USER CODE BEGIN PFP */
static void csv_send(int length);                               /* Sends a CSV row */
static void csv_task(const SensorPacket_t *pkt);                /* CSV stream management */
static void led_task(void);                                     /* Status LED management */
static void fault_task(void);                                   /* Fault reporting */
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)                                                  /* Program entry point */
{

  /* USER CODE BEGIN 1 */
  SensorPacket_t pkt;                                           /* Data of the current sample */
  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();                                                   /* Initializes HAL and SysTick */

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();                                         /* System clock at 170 MHz */

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();                                               /* Initializes LED and button */
  MX_DMA_Init();                                                /* Initializes the DMA before the UART */
  MX_ADC1_Init();                                               /* Initializes the ADC for the FSR */
  MX_TIM6_Init();                                               /* Initializes the timer at 200 Hz */
  MX_I2C3_Init();                                               /* Initializes the DS1307 bus */
  MX_I2C1_Init();                                               /* Initializes the IMU and OLED bus */
  MX_USART2_UART_Init();                                        /* Initializes the UART at 115200 baud */
  /* USER CODE BEGIN 2 */

  HAL_Delay(100);                                               /* Startup of MPU-6500 and SSD1306 after power-on */

  printf("\r\nNeuroGrip\r\n");                                  /* Startup message */

  /* Display (I2C1) and clock (I2C3), before starting the sampling */
  if (OLED_Init() != HAL_OK)                                    /* Initializes the display */
      printf("OLED non rilevato\r\n");                          /* Reports the missing display */

#if RTC_SET_TIME                                                /* Only if the time must be set */
  /* Writes date and time to the DS1307 */
  if ((ds1307rtc_init(&hi2c3) != DS1307_OK) || (ds1307rtc_set_date_time(&rtc_time) != DS1307_OK))
      printf("Errore impostazione DS1307\r\n");                 /* Reports the error */
#endif                                                          /* End of the conditional block */
  if (!VisitLog_Init(&hi2c3))                                   /* Initializes the clock */
      printf("Data e ora non disponibili\r\n");                 /* Reports the invalid time */

  /* 200 Hz acquisition: TIM6 -> TRGO -> ADC1 (FSR), then IMU reading on I2C1 */
  if (AcqSync_Init(&hadc1, &htim6, &hi2c1) != HAL_OK)           /* Starts sensors and sampling */
  {
      printf("Errore avvio ADC1/TIM6\r\n");                     /* Reports the error */
      Error_Handler();                                          /* Halts the program */
  }
  printf("WHO_AM_I = 0x%02X\r\n", MPU6500_GetWhoAmI());         /* IMU identifier */

  FSM_Init();                                                   /* Initializes the visit */

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)                                                     /* Main loop */
  {
      /* A new sample every 5 ms: all the following operations must finish within this time */
      if (AcqSync_Process(&pkt))                                /* New sample available */
      {
          DSP_ProcessPacket(&pkt);                              /* Filters and, at the end of the test, biomarkers */
          csv_task(&pkt);                                       /* Sends the signals to the PC (DMA) */
          FSM_Update();                                         /* Button and visit sequence */

          /* Display: send one page or draw, never both in the same sample */
          if (!OLED_Task())                                     /* No page to send */
              FSM_Draw();                                       /* Draws the screen, if needed */

          led_task();                                           /* Updates the LED */
          fault_task();                                         /* Reports fault changes */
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
void SystemClock_Config(void)                                   /* Clock configuration */
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};                   /* Oscillator and PLL configuration */
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};                   /* Bus clock configuration */

  /** Configure the main internal regulator output voltage
  */
  HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1_BOOST);  /* Regulator range for frequencies up to 170 MHz */

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;    /* Source: internal oscillator */
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;                      /* HSI on (16 MHz) */
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;  /* Default calibration */
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;                  /* PLL on */
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;          /* PLL input: HSI */
  RCC_OscInitStruct.PLL.PLLM = RCC_PLLM_DIV4;                   /* 16 MHz / 4 = 4 MHz */
  RCC_OscInitStruct.PLL.PLLN = 85;                              /* 4 MHz x 85 = 340 MHz */
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;                   /* P output: 170 MHz */
  RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV2;                   /* Q output: 170 MHz */
  RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2;                   /* R output: 170 MHz (SYSCLK) */
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)          /* Applies the configuration */
  {
    Error_Handler();                                            /* Halts in case of error */
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK  /* Clocks to configure: HCLK and SYSCLK */
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;  /* PCLK1 and PCLK2 */
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;     /* SYSCLK from the PLL */
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;            /* HCLK = 170 MHz */
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;             /* PCLK1 = 170 MHz */
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;             /* PCLK2 = 170 MHz */

  /* Applies, with 4 flash wait states */
  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK)
  {
    Error_Handler();                                            /* Halts in case of error */
  }
}

/* USER CODE BEGIN 4 */

/* printf over the UART (polling mode). Waits for the end of any DMA transmission in progress. */
int _write(int file, char *ptr, int len)                        /* printf redirection */
{
    uint32_t start = HAL_GetTick();                             /* Start time [ms] */

    while (transmitting && ((HAL_GetTick() - start) < 15U))     /* DMA in progress, wait 15 ms at most */
    {
    }
    HAL_UART_Transmit(&huart2, (uint8_t *)ptr, len, HAL_MAX_DELAY);  /* Polling transmission */
    return len;                                                 /* Transmitted characters */
}

void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc)          /* End of the ADC conversion */
{
    AcqSync_AdcConvCpltCallback(hadc);                          /* Saves the sample */
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)         /* End of the UART transmission */
{
    if (huart == &huart2)                                       /* USART2 interrupt */
        transmitting = 0;                                       /* UART available again */
}

static void csv_send(int length)                                /* Sends a CSV row */
{
    if ((length <= 0) || (length >= (int)CSV_SIZE))             /* Invalid length */
        return;                                                 /* Empty or truncated row */

    transmitting = 1;                                           /* UART busy */
    /* Starts the DMA transmission */
    if (HAL_UART_Transmit_DMA(&huart2, (uint8_t *)csv_line, (uint16_t)length) != HAL_OK)
        transmitting = 0;                                       /* Start failed: UART free */
}

/* During a test: the header first, then one row every CSV_DECIMATION samples */
static void csv_task(const SensorPacket_t *pkt)                 /* CSV stream management */
{
    if (DSP_GetState() != DSP_RUNNING)                          /* No test in progress */
    {
        csv_active = 0;                                         /* Header to be sent at the next test */
        return;                                                 /* Nothing to send */
    }
    if (transmitting)                                           /* Previous transmission in progress */
        return;                                                 /* csv_line is still in use by the DMA */

    if (!csv_active)                                            /* Header not sent yet */
    {
        csv_active = 1;                                         /* CSV stream started */
        csv_send(DSP_FormatCsvHeader(csv_line, CSV_SIZE));      /* Sends the column names */
    }
    else if ((pkt->sample_index % CSV_DECIMATION) == 0U)        /* One sample out of 2 */
    {
        csv_send(DSP_FormatCsvLine(csv_line, CSV_SIZE, pkt));   /* Sends the sample data */
    }
}

/* LD2: steady on during a test, slow blinking when idle, fast blinking with a fault */
static void led_task(void)                                      /* Status LED management */
{
    static uint16_t count = 0;                                  /* Samples since the last toggle */
    /* Slow or fast blinking */
    uint16_t limit = (AcqSync_GetActiveFaults() == FAULT_NONE) ? LED_OK_SAMPLES : LED_FAULT_SAMPLES;

    if (FSM_GetState() == FSM_RUN)                              /* Test in progress */
    {
        HAL_GPIO_WritePin(LED_PORT, LED_PIN, GPIO_PIN_SET);     /* LED steady on */
        return;                                                 /* No blinking */
    }
    count++;                                                    /* Increments the counter */
    if (count >= limit)                                         /* Half period elapsed */
    {
        count = 0;                                              /* Clears the counter */
        HAL_GPIO_TogglePin(LED_PORT, LED_PIN);                  /* Toggles the LED */
    }
}

/* Sends every fault change over the UART (sensors and clock) */
static void fault_task(void)                                    /* Fault reporting */
{
    static uint16_t last_faults = FAULT_NONE;                   /* Last faults sent */
    uint16_t faults = AcqSync_GetActiveFaults();                /* Current sensor faults */

    if (!VisitLog_RtcOk())                                      /* Invalid time */
        faults |= FAULT_RTC;                                    /* Adds the clock fault */

    if (faults != last_faults)                                  /* Faults changed */
    {
        printf("# FAULT 0x%04X -> 0x%04X\r\n", last_faults, faults);  /* Sends the change */
        last_faults = faults;                                   /* Stores the new faults */
    }
}

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)                                        /* Critical error handling */
{
  /* USER CODE BEGIN Error_Handler_Debug */
  __disable_irq();                                              /* Disables the interrupts */
  while (1)                                                     /* Program halt */
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT                                          /* Only with HAL checks enabled */
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)                /* Invalid HAL parameter */
{
  /* USER CODE BEGIN 6 */
  /* USER CODE END 6 */
}
#endif                                                          /* USE_FULL_ASSERT */

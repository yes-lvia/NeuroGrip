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
/* LED di stato LD2 della Nucleo (nessun LED esterno) */
#define LED_STATUS_PORT         GPIOA
#define LED_STATUS_PIN          GPIO_PIN_5      /* LD2 */

#define HEARTBEAT_OK_SAMPLES    100U
#define HEARTBEAT_FAULT_SAMPLES 20U

/* Streaming CSV: richiede la configurazione della USART2 a 115200 baud, la trasmissione
mediante DMA e l'abilitazione degli interrupt USART2 nel file .ioc.
La funzionalità è attiva, poiché la registrazione dei dati relativi
alla visita viene gestita direttamente dal PC. */
#define CSV_ENABLE              1U
#define CSV_DECIMATION          2U
#define CSV_BUF_LEN             128U
#define UART_WAIT_MS            10U

#define RTC_SET_TIME            0U //imposta a 1 quando metti la batteria, fai run, e poi imposta a 0 di nuovo sennò si aggiorna ogni volta che lo accendi con la data vecchia
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
static uint16_t last_faults = FAULT_NONE;
static char     csv_buf[CSV_BUF_LEN];
static volatile uint8_t transmitting = 0;
static const DS1307_DateTimeTypeDef rtc_time =
{
    .seconds = 0, .minutes = 0, .hours = 12, .day = 5, .date = 17, .month = 12, .year = 26
};
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
static void Status_Task(void);
static void Csv_Send(int n);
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
  NG_DspState_t  dsp_prev = DSP_IDLE;
  uint8_t        page_sent;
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

  HAL_Delay(100);     /* avvio MPU-6500 e SSD1306 dopo l'accensione */

  printf("\r\nNeuroGrip - Fase 4\r\n");

  /* OLED: inizializzazione e pulizia della RAM del display prima di avviare il campionamento */
  if (OLED_Init() != HAL_OK)
      printf("OLED non rilevato\r\n");

  /* RTC DS1307 su I2C3 (prima dell'avvio del campionamento) */
  if (RTC_SET_TIME)
  {
      if ((ds1307rtc_init(&hi2c3) != DS1307_OK) || (ds1307rtc_set_date_time(&rtc_time) != DS1307_OK))
          printf("Errore impostazione DS1307\r\n");
  }
  if (!VisitLog_Init(&hi2c3))
      printf("# DS1307 assente o ora non impostata\r\n");

  /* Avvio dell'acquisizione a 200 Hz */
  if (AcqSync_Init(&hadc1, &htim6, &hi2c1) != HAL_OK)
  {
      printf("Errore avvio ADC1/TIM6\r\n");
      Error_Handler();
  }
  printf("WHO_AM_I = 0x%02X, fault = 0x%04X\r\n", MPU6500_GetWhoAmI(), AcqSync_GetActiveFaults());

  /* Macchina a stati della visita */
  FSM_Init();

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
      /* Un'iterazione utile ogni 5 ms: AcqSync_Process restituisce 1 quando il pacchetto e' pronto */
      if (AcqSync_Process(&pkt))
      {
          /* 1. DSP */
          NG_DspState_t st = DSP_ProcessPacket(&pkt);

          if (CSV_ENABLE)
          {
              if ((st == DSP_RUNNING) && (dsp_prev != DSP_RUNNING))
                  Csv_Send(DSP_FormatCsvHeader(csv_buf, CSV_BUF_LEN));
              else if (((st == DSP_RUNNING) || (dsp_prev == DSP_RUNNING)) &&
                       ((pkt.sample_index % CSV_DECIMATION) == 0U) && !transmitting)
                  Csv_Send(DSP_FormatCsvLine(csv_buf, CSV_BUF_LEN, &pkt));
          }
          dsp_prev = st;

          /* OLED: riattivazione dopo un guasto e sospensione se assente */
          if ((FSM_GetState() != FSM_RUN) && AcqSync_OledNeedsReinit())
          {
              OLED_Init();
              FSM_RequestRedraw();
          }
          OLED_SetEnabled((AcqSync_GetActiveFaults() & FAULT_OLED_I2C) == 0U);

          /*   Invio di una pagina del display (se un frame e' in corso) */
          page_sent = OLED_Task();

          /*    Macchina a stati: pulsante e disegno di una nuova schermata.
           *    Il disegno e' consentito solo nei campioni in cui non e' stata inviata una pagina,
           *    cosi' le due operazioni piu' lunghe non si sommino nello stesso periodo Ts. */
          FSM_Update(page_sent == 0U);

          /*   Messaggi di guasto */
          Status_Task();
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

int _write(int file, char *ptr, int len)
{
    uint32_t t0 = HAL_GetTick();

    while (transmitting && ((HAL_GetTick() - t0) < UART_WAIT_MS))
    {
    }
    HAL_UART_Transmit(&huart2, (uint8_t *)ptr, len, HAL_MAX_DELAY);
    return len;
}

void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc)
{
    AcqSync_AdcConvCpltCallback(hadc);
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart == &huart2)
        transmitting = 0;
}

static void Csv_Send(int n)
{
    if (transmitting || (n <= 0) || (n >= (int)CSV_BUF_LEN))
        return;

    transmitting = 1;
    if (HAL_UART_Transmit_DMA(&huart2, (uint8_t *)csv_buf, (uint16_t)n) != HAL_OK)
        transmitting = 0;
}

/* LD2: acceso fisso durante una prova, lampeggio 1 Hz a riposo, 5 Hz con guasti attivi.
 * Ogni cambiamento della bitmask dei guasti viene trasmesso sulla UART (e salvato dal logger). */
static void Status_Task(void)
{
    static uint16_t hb_count = 0;
    uint16_t faults = AcqSync_GetActiveFaults() | (VisitLog_RtcOk() ? 0U : FAULT_RTC);
    uint16_t hb_period = (faults != FAULT_NONE) ? HEARTBEAT_FAULT_SAMPLES : HEARTBEAT_OK_SAMPLES;

    if ((FSM_GetState() == FSM_RUN) && ((faults & (uint16_t)~FAULT_RTC) == FAULT_NONE))
    {
        HAL_GPIO_WritePin(LED_STATUS_PORT, LED_STATUS_PIN, GPIO_PIN_SET);
    }
    else if (++hb_count >= hb_period)
    {
        hb_count = 0;
        HAL_GPIO_TogglePin(LED_STATUS_PORT, LED_STATUS_PIN);
    }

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

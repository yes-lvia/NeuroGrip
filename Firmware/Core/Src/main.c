/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : NeuroGrip - integrazione Fasi 2, 3 e 4 + aggiornamento RTC/registrazione
  ******************************************************************************
  *
  * ISTRUZIONI: sostituire il contenuto dei blocchi USER CODE del main.c con quello
  * di questo file. Le parti fuori dai blocchi USER CODE (SystemClock_Config compresa)
  * restano quelle generate da CubeMX.
  *
  * Aggiornamento RTC e registrazione su PC:
  *  - DS1307 su I2C3 (PC8/PC9, 100 kHz): data e ora degli eventi della visita (visit_log);
  *  - streaming CSV attivo (CSV_ENABLE 1): il PC registra la visita con
  *    PC_tools/neurogrip_logger.py, che sincronizza anche l'orologio (comando SETTIME);
  *  - ricezione comandi UART in interrupt (HAL_UART_Receive_IT, un byte alla volta).
  *
  * Ciclo principale: tutte le attivita' sono eseguite una volta per campione (5 ms),
  * subito dopo l'arrivo del pacchetto; nessuna chiamata supera Ts:
  *   AcqSync_Process  lettura IMU (~0.5 ms) + costruzione del pacchetto
  *   DSP              filtri e biomarcatori (decine di us)
  *   OLED_Task        al massimo una pagina del display (~3 ms)
  *   FSM_Update       pulsante, stati, LED di guida, disegno nel framebuffer
  *   Led_Task         LED di stato e di guasto
  *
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
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* LED di stato e di guasto (Fase 2) */
#define LED_STATUS_PORT         GPIOA
#define LED_STATUS_PIN          GPIO_PIN_5      /* LD2 */
#define LED_FSR_PORT            GPIOC
#define LED_FSR_PIN             GPIO_PIN_0
#define LED_I2C_PORT            GPIOC
#define LED_I2C_PIN             GPIO_PIN_3      /* Fase 4: spostato da PC1 a PC3 (CN7-37).
                                                 * PC1 esce su CN7-36, pin condiviso con PB9
                                                 * (SDA) tramite i ponticelli SB34/SB35 (UM2505) */

#define HEARTBEAT_OK_SAMPLES    100U
#define HEARTBEAT_FAULT_SAMPLES 20U

/* Streaming CSV (Fase 3). Richiede USART2 a 921600 baud, TX in DMA e interrupt USART2 nel .ioc.
 * Aggiornamento: attivo, perche' la registrazione della visita avviene sul PC. */
#define CSV_ENABLE              1U
#define CSV_DECIMATION          1U
#define CSV_BUF_LEN             128U
#define UART_WAIT_MS            10U
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

COM_InitTypeDef BspCOMInit;

/* USER CODE BEGIN PV */
static uint16_t last_faults = FAULT_NONE;
static char     csv_buf[CSV_BUF_LEN];
static uint32_t csv_dropped = 0;
static uint8_t  uart_rx_byte;       /* byte ricevuto in interrupt (comandi SETTIME / GETTIME) */
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
static void Led_Task(void);
static void Csv_Send(const SensorPacket_t *pkt);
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
  MX_I2C1_Init();
  MX_TIM6_Init();
  MX_USART2_UART_Init();
  MX_I2C3_Init();
  /* USER CODE BEGIN 2 */

  HAL_Delay(100);     /* avvio MPU-6500 e SSD1306 dopo l'accensione */

  printf("\r\nNeuroGrip - Fase 4\r\n");

  /* OLED: inizializzazione e pulizia della RAM del display PRIMA di avviare il campionamento
   * (l'invio completo bloccante, ~25 ms, e' ammesso solo qui) */
  if (OLED_Init(&hi2c1) == HAL_OK)
  {
      OLED_Clear();
      OLED_FlushBlocking();
  }
  else
  {
      printf("OLED non rilevato: si prosegue con LED e UART\r\n");
  }

  /* RTC DS1307 su I2C3 e ricezione dei comandi dal PC (prima dell'avvio del campionamento) */
  if (!VisitLog_Init(&hi2c3))
      printf("# DS1307 assente o ora non impostata: usare SETTIME o neurogrip_logger.py\r\n");
  HAL_UART_Receive_IT(&huart2, &uart_rx_byte, 1);

  /* Avvio dell'acquisizione a 200 Hz (Fase 2) */
  if (AcqSync_Init(&hadc1, &htim6, &hi2c1) != HAL_OK)
  {
      printf("Errore avvio ADC1/TIM6\r\n");
      Error_Handler();
  }
  printf("WHO_AM_I = 0x%02X, fault = 0x%04X\r\n", MPU6500_GetWhoAmI(), AcqSync_GetActiveFaults());

  /* Macchina a stati della visita (inizializza anche il DSP della Fase 3) */
  FSM_Init();

  /* USER CODE END 2 */

  /* Initialize led */
  BSP_LED_Init(LED_GREEN);

  /* Initialize USER push-button, will be used to trigger an interrupt each time it's pressed.*/
  BSP_PB_Init(BUTTON_USER, BUTTON_MODE_EXTI);

  /* Initialize COM1 port (115200, 8 bits (7-bit data + 1 stop bit), no parity */
  BspCOMInit.BaudRate   = 115200;
  BspCOMInit.WordLength = COM_WORDLENGTH_8B;
  BspCOMInit.StopBits   = COM_STOPBITS_1;
  BspCOMInit.Parity     = COM_PARITY_NONE;
  BspCOMInit.HwFlowCtl  = COM_HWCONTROL_NONE;
  if (BSP_COM_Init(COM1, &BspCOMInit) != BSP_ERROR_NONE)
  {
    Error_Handler();
  }

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
      /* Un'iterazione utile ogni 5 ms: AcqSync_Process restituisce 1 quando il pacchetto e' pronto */
      if (AcqSync_Process())
      {
          /* 1. DSP (Fase 3) */
          while (AcqSync_GetPacket(&pkt))
          {
              NG_DspState_t st = DSP_ProcessPacket(&pkt);

              if (CSV_ENABLE)
              {
                  if ((st == DSP_RUNNING) && (dsp_prev != DSP_RUNNING))
                  {
                      DSP_FormatCsvHeader(csv_buf, CSV_BUF_LEN);
                      printf("%s", csv_buf);
                  }
                  /* anche l'ultimo campione della prova (transizione RUNNING -> DONE) */
                  if (((st == DSP_RUNNING) || ((st == DSP_DONE) && (dsp_prev == DSP_RUNNING))) &&
                      ((pkt.sample_index % CSV_DECIMATION) == 0U))
                      Csv_Send(&pkt);
              }
              dsp_prev = st;
          }

          /* 2. OLED: riattivazione dopo un guasto e sospensione se assente */
          if (AcqSync_OledNeedsReinit())
          {
              OLED_Init(&hi2c1);
              FSM_RequestRedraw();
          }
          OLED_SetEnabled((AcqSync_GetActiveFaults() & FAULT_OLED_I2C) == 0U);

          /* 3. Invio di al massimo una pagina del display (se un frame e' in corso) */
          page_sent = OLED_Task();

          /* 4. Macchina a stati: pulsante, LED di guida e disegno di una nuova schermata.
           *    Il disegno e' consentito solo nei campioni in cui non e' stata inviata una pagina,
           *    cosi' le due operazioni piu' lunghe non si sommano nello stesso periodo Ts. */
          FSM_Update(page_sent == 0U);

          /* 5. Comandi dal PC (SETTIME / GETTIME), rifiutati durante una prova */
          VisitLog_ProcessCommands(FSM_GetState() != FSM_RUN);

          /* 6. LED di stato e di guasto */
          Led_Task();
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

/* printf su USART2: attende (al massimo UART_WAIT_MS) la fine di un eventuale invio CSV in DMA */
int _write(int file, char *ptr, int len)
{
    uint32_t t0 = HAL_GetTick();

    while ((huart2.gState != HAL_UART_STATE_READY) && ((HAL_GetTick() - t0) < UART_WAIT_MS))
    {
    }
    HAL_UART_Transmit(&huart2, (uint8_t *)ptr, len, HAL_MAX_DELAY);
    return len;
}

void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc)
{
    AcqSync_AdcConvCpltCallback(hadc);
}

void HAL_ADC_ErrorCallback(ADC_HandleTypeDef *hadc)
{
    AcqSync_AdcErrorCallback(hadc);
}

/* Un byte ricevuto dalla UART: passato al parser dei comandi e ricezione riattivata */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart == &huart2)
    {
        VisitLog_RxByteISR(uart_rx_byte);
        HAL_UART_Receive_IT(&huart2, &uart_rx_byte, 1);
    }
}

/* Errore UART (es. overrun in ricezione): la HAL interrompe la ricezione, che va riattivata */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart == &huart2)
        HAL_UART_Receive_IT(&huart2, &uart_rx_byte, 1);
}

static void Csv_Send(const SensorPacket_t *pkt)
{
    int n;

    if (huart2.gState != HAL_UART_STATE_READY)
    {
        csv_dropped++;
        return;
    }
    n = DSP_FormatCsvLine(csv_buf, CSV_BUF_LEN, pkt);
    if ((n > 0) && (n < (int)CSV_BUF_LEN))
        HAL_UART_Transmit_DMA(&huart2, (uint8_t *)csv_buf, (uint16_t)n);
}

/* LD2: acceso fisso durante una prova, lampeggio 1 Hz a riposo, 5 Hz con guasti attivi.
 * LED esterni PC0 (FSR) e PC3 (I2C) accesi in presenza dei rispettivi guasti.
 * Aggiornamento RTC: PC3 si accende anche se il DS1307 non e' disponibile (FAULT_RTC). */
static void Led_Task(void)
{
    static uint16_t hb_count = 0;
    uint16_t faults = AcqSync_GetActiveFaults() | (VisitLog_RtcOk() ? 0U : FAULT_RTC);
    uint16_t hb_period = (faults != FAULT_NONE) ? HEARTBEAT_FAULT_SAMPLES : HEARTBEAT_OK_SAMPLES;

    HAL_GPIO_WritePin(LED_FSR_PORT, LED_FSR_PIN, (faults & FAULT_MASK_FSR) ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(LED_I2C_PORT, LED_I2C_PIN, (faults & (FAULT_MASK_I2C | FAULT_RTC)) ? GPIO_PIN_SET : GPIO_PIN_RESET);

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

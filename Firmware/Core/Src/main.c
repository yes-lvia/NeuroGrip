/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : NeuroGrip - Fase 2 + Fase 3: acquisizione a 200 Hz, DSP e biomarcatori
  ******************************************************************************
  *
  * ISTRUZIONI: sostituire il contenuto dei blocchi USER CODE del main.c della Fase 2 con
  * quello di questo file. Le parti fuori dai blocchi USER CODE restano quelle generate
  * da CubeMX (SystemClock_Config compresa).
  *
  * Protocollo guidato da B1 (una pressione = passo successivo):
  *   DX prova 1 -> DX prova 2 -> DX prova 3 -> SX prova 1 -> SX prova 2 -> SX prova 3 -> report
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
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef struct
{
    NG_Hand_t hand;
    NG_Test_t test;
} ProtocolStep_t;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* LED di segnalazione (invariati rispetto alla Fase 2) */
#define LED_STATUS_PORT         GPIOA
#define LED_STATUS_PIN          GPIO_PIN_5
#define LED_FSR_PORT            GPIOC
#define LED_FSR_PIN             GPIO_PIN_0
#define LED_I2C_PORT            GPIOC
#define LED_I2C_PIN             GPIO_PIN_1

/* Stampa dei biomarcatori alla fine di ogni prova*/
#define CSV_ENABLE 0U

/* Pulsante utente B1 */
#define BUTTON_PORT             GPIOC
#define BUTTON_PIN              GPIO_PIN_13
#define BUTTON_STABLE_SAMPLES   4U
#define HEARTBEAT_OK_SAMPLES    100U
#define HEARTBEAT_FAULT_SAMPLES 20U

/* Streaming CSV durante le prove.
 * Una riga ha circa 70 caratteri (700 bit):
 *   921600 baud -> 0.8 ms per riga: tutti i campioni (CSV_DECIMATION = 1)
 *   115200 baud -> 6.1 ms per riga: un campione ogni 2 (CSV_DECIMATION = 2, 100 Hz) */
#define CSV_ENABLE              1U
#define CSV_DECIMATION          1U
#define CSV_BUF_LEN             128U
#define UART_WAIT_MS            10U

#define PROTOCOL_STEPS          6U
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
static uint16_t last_faults = FAULT_NONE;

static const ProtocolStep_t protocol[PROTOCOL_STEPS] =
{
    { HAND_RIGHT, TEST_REST }, { HAND_RIGHT, TEST_PINCH }, { HAND_RIGHT, TEST_TAPPING },
    { HAND_LEFT,  TEST_REST }, { HAND_LEFT,  TEST_PINCH }, { HAND_LEFT,  TEST_TAPPING }
};
static uint8_t  protocol_step = 0;

static char     csv_buf[CSV_BUF_LEN];
static uint32_t csv_dropped = 0;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
static void Button_Task(void);
static void Led_Task(void);
static void Protocol_NextStep(void);
static void Csv_Send(const SensorPacket_t *pkt);
static void Print_TestResult(NG_Hand_t hand, NG_Test_t test);
static void Print_Report(const DiagnosticReport_t *rep);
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
  NG_DspState_t  dsp_state, dsp_prev = DSP_IDLE;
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
  /* USER CODE BEGIN 2 */

  HAL_Delay(100);     /* tempo di avvio MPU-6500 */

  printf("\r\nNeuroGrip - Fase 3: DSP e biomarcatori\r\n");

  if (AcqSync_Init(&hadc1, &htim6, &hi2c1) != HAL_OK)
  {
      printf("Errore avvio ADC1/TIM6\r\n");
      Error_Handler();
  }
  DSP_Init(NULL);     /* soglie di default (DSP_DEFAULT_CONFIG) */

  printf("WHO_AM_I = 0x%02X, fault = 0x%04X\r\n", MPU6500_GetWhoAmI(), AcqSync_GetActiveFaults());
  printf("Premere B1 per avviare: mano DX, prova 1 (tremore a riposo)\r\n");

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
      /* 1. Acquisizione (Fase 2): un pacchetto ogni 5 ms */
      if (AcqSync_Process())
      {
          Button_Task();
          Led_Task();
      }

      /* 2. Elaborazione (Fase 3): ogni pacchetto alimenta il modulo DSP */
      while (AcqSync_GetPacket(&pkt))
      {
          dsp_state = DSP_ProcessPacket(&pkt);

          if ((dsp_state == DSP_RUNNING) && CSV_ENABLE &&
              ((pkt.sample_index % CSV_DECIMATION) == 0U))
          {
              Csv_Send(&pkt);
          }

          /* Fine di una prova (transizione RUNNING -> DONE) */
          if ((dsp_state == DSP_DONE) && (dsp_prev == DSP_RUNNING))
          {
              AcqSync_SetFsrContactExpected(0);
              Print_TestResult(DSP_GetCurrentHand(), DSP_GetCurrentTest());
              protocol_step++;

              if (protocol_step < PROTOCOL_STEPS)
                  printf("Premere B1: mano %s, prova %u\r\n",
                         (protocol[protocol_step].hand == HAND_RIGHT) ? "DX" : "SX",
                         (unsigned)protocol[protocol_step].test);
              else
                  printf("Protocollo completato. Premere B1 per il report\r\n");
          }
          dsp_prev = dsp_state;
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
  /* Lasciare la funzione generata da CubeMX (HCLK = 170 MHz). */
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

/* Invio non bloccante di una riga CSV: se il trasferimento precedente non e' concluso
 * la riga viene scartata (il salto e' visibile nella colonna idx). */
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

/* Avanzamento del protocollo con B1 */
static void Protocol_NextStep(void)
{
    DiagnosticReport_t rep;

    if (DSP_GetState() == DSP_RUNNING)
        return;                                     /* prova in corso: pressione ignorata */

    if (protocol_step >= PROTOCOL_STEPS)
    {
        DSP_BuildReport(&rep);
        Print_Report(&rep);
        printf("CSV scartate: %lu. Premere B1 per un nuovo protocollo\r\n", (unsigned long)csv_dropped);
        DSP_Init(NULL);
        protocol_step = 0;
        csv_dropped = 0;
        return;
    }

    /* Il controllo FSR scollegato (Fase 2) e' attivo solo nelle prove con contatto */
    AcqSync_SetFsrContactExpected((protocol[protocol_step].test != TEST_REST) ? 1U : 0U);

    if (CSV_ENABLE)
    {
        DSP_FormatCsvHeader(csv_buf, CSV_BUF_LEN);
        printf("%s", csv_buf);
    }
    DSP_StartTest(protocol[protocol_step].hand, protocol[protocol_step].test);
}

static void Print_TestResult(NG_Hand_t hand, NG_Test_t test)
{
    const HandMetrics_t *m = DSP_GetHandMetrics(hand);
    const char *h = (hand == HAND_RIGHT) ? "DX" : "SX";

    switch (test)
    {
        case TEST_REST:
            printf("# %s P1 valida=%u rilassata=%.0f%% tremore_rms=%.4f g f=%.2f Hz\r\n",
                   h, m->rest_valid, 100.0f * m->rest_relaxed_frac, m->tremor_rms_g, m->tremor_freq_hz);
            break;
        case TEST_PINCH:
            printf("# %s P2 valida=%u picco=%.2f V instab=%.4f V (%.2f%%) rilascio=%.1f ms\r\n",
                   h, m->pinch_valid, m->pinch_peak_v, m->instab_rms_v, m->instab_pct, m->release_ms);
            break;
        case TEST_TAPPING:
            printf("# %s P3 valida=%u colpi=%u f=%.2f Hz SE_amp=%.1f%% SE_vel=%.1f%%\r\n",
                   h, m->tap_valid, m->tap_count, m->tap_freq_hz, m->se_amp_pct, m->se_vel_pct);
            break;
        default:
            break;
    }
}

static void Print_Report(const DiagnosticReport_t *rep)
{
    printf("\r\n# ===== REPORT NEUROGRIP (orientativo, non diagnostico) =====\r\n");
    printf("# AI tremore=%.1f%% instab=%.1f%% rilascio=%.1f%% f_tap=%.1f%%\r\n",
           rep->ai_tremor_pct, rep->ai_instab_pct, rep->ai_release_pct, rep->ai_tap_freq_pct);
    printf("# diff SE amp=%.1f pp, SE vel=%.1f pp\r\n", rep->diff_se_amp_pp, rep->diff_se_vel_pp);
    printf("# alert DX=0x%04X SX=0x%04X totale=0x%04X\r\n",
           rep->hand[HAND_RIGHT].alert_flags, rep->hand[HAND_LEFT].alert_flags, rep->alert_flags);
    printf("# score DX=%u SX=%u globale=%u lato piu' interessato=%s\r\n",
           rep->hand[HAND_RIGHT].score, rep->hand[HAND_LEFT].score, rep->score_global,
           (rep->more_affected == HAND_RIGHT) ? "DX" : (rep->more_affected == HAND_LEFT) ? "SX" : "-");
}

/* Antirimbalzo (come in Fase 2): la pressione avanza il protocollo */
static void Button_Task(void)
{
    static GPIO_PinState last_read   = GPIO_PIN_RESET;
    static GPIO_PinState last_stable = GPIO_PIN_RESET;
    static uint8_t count = 0;
    GPIO_PinState now = HAL_GPIO_ReadPin(BUTTON_PORT, BUTTON_PIN);

    if (now == last_read)
    {
        if (count < BUTTON_STABLE_SAMPLES)
            count++;
    }
    else
    {
        count = 0;
        last_read = now;
    }

    if ((count == BUTTON_STABLE_SAMPLES) && (now != last_stable))
    {
        last_stable = now;
        if (now == GPIO_PIN_SET)
            Protocol_NextStep();
    }
}

/* LED (come in Fase 2); durante una prova LD2 resta acceso fisso */
static void Led_Task(void)
{
    static uint16_t hb_count = 0;
    uint16_t faults = AcqSync_GetActiveFaults();
    uint16_t hb_period = (faults != FAULT_NONE) ? HEARTBEAT_FAULT_SAMPLES : HEARTBEAT_OK_SAMPLES;

    HAL_GPIO_WritePin(LED_FSR_PORT, LED_FSR_PIN, (faults & FAULT_MASK_FSR) ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(LED_I2C_PORT, LED_I2C_PIN, (faults & FAULT_MASK_I2C) ? GPIO_PIN_SET : GPIO_PIN_RESET);

    if ((DSP_GetState() == DSP_RUNNING) && (faults == FAULT_NONE))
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

#ifdef  USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */

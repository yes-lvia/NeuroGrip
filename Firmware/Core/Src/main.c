/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : NeuroGrip - Fase 2: acquisizione sincrona a 200 Hz e fault handling
  ******************************************************************************
  *
  * ISTRUZIONI: questo file riporta la struttura del main.c generato da CubeMX.
  * Copiare nel proprio main.c SOLO il contenuto dei blocchi USER CODE.
  * Le parti fuori dai blocchi USER CODE (in particolare SystemClock_Config)
  * devono restare quelle generate da CubeMX.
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
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* LED di segnalazione (LD2 sulla scheda + 2 LED esterni) */
#define LED_STATUS_PORT         GPIOA
#define LED_STATUS_PIN          GPIO_PIN_5      /* LD2: lampeggio 1 Hz = OK, 5 Hz = fault attivo */
#define LED_FSR_PORT            GPIOC
#define LED_FSR_PIN             GPIO_PIN_0      /* acceso: FAULT_FSR_OPEN o FAULT_FSR_SHORT     */
#define LED_I2C_PORT            GPIOC
#define LED_I2C_PIN             GPIO_PIN_1      /* acceso: FAULT_IMU_I2C, FAULT_IMU_ID, FAULT_OLED_I2C */

/* Pulsante utente B1 (PC13, livello alto quando premuto) */
#define BUTTON_PORT             GPIOC
#define BUTTON_PIN              GPIO_PIN_13
#define BUTTON_STABLE_SAMPLES   4U              /* 4 campioni x 5 ms = 20 ms di antirimbalzo */

#define HEARTBEAT_OK_SAMPLES    100U            /* toggle ogni 500 ms -> 1 Hz */
#define HEARTBEAT_FAULT_SAMPLES 20U             /* toggle ogni 100 ms -> 5 Hz */
#define PRINT_EVERY_SAMPLES     200U            /* una riga di debug al secondo */
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
static uint16_t last_faults = FAULT_NONE;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
static void Button_Task(void);
static void Led_Task(void);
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
  MX_I2C1_Init();
  MX_TIM6_Init();
  MX_USART2_UART_Init();
  /* USER CODE BEGIN 2 */

  /* MPU-6500: tempo di avvio per l'accesso ai registri fino a 100 ms dall'accensione
   * (product specification, Tab. 4 "Start-up time for register read/write") */
  HAL_Delay(100);

  printf("\r\nNeuroGrip - Fase 2: acquisizione sincrona 200 Hz\r\n");

  if (AcqSync_Init(&hadc1, &htim6, &hi2c1) != HAL_OK)
  {
      /* Senza ADC o TIM6 non esiste base dei tempi: errore non recuperabile */
      printf("Errore avvio ADC1/TIM6\r\n");
      Error_Handler();
  }

  printf("WHO_AM_I = 0x%02X, fault iniziali = 0x%04X\r\n",
         MPU6500_GetWhoAmI(), AcqSync_GetActiveFaults());
  printf("B1: abilita/disabilita il controllo FSR scollegato (prove con contatto)\r\n");
  printf("k, fsr_raw, fsr_V, az_g, gz_dps, flags\r\n");

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
      /* 1. Acquisizione: produce un pacchetto ogni 5 ms (ritorna subito se non c'e' un nuovo campione) */
      if (AcqSync_Process())
      {
          /* Attivita' periodiche a 200 Hz, brevi e non bloccanti */
          Button_Task();
          Led_Task();
      }

      /* 2. Consumo dei pacchetti: nella Fase 3 qui si passano i campioni al modulo DSP */
      while (AcqSync_GetPacket(&pkt))
      {
          /* DSP_PushSample(&pkt);   <- Fase 3 */

          /* Debug: una riga breve al secondo. A 115200 baud ~35 caratteri richiedono ~3 ms:
           * restano sotto Ts = 5 ms. Righe piu' lunghe o piu' frequenti causerebbero FAULT_DEADLINE. */
          if ((pkt.sample_index % PRINT_EVERY_SAMPLES) == 0U)
          {
              printf("%lu,%u,%.2f,%.2f,%.1f,%04X\r\n",
                     (unsigned long)pkt.sample_index, pkt.fsr_raw, pkt.fsr_voltage,
                     pkt.accel_g[2], pkt.gyro_dps[2], pkt.fault_flags);
          }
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

/* printf su USART2 (come negli esempi del corso) */
int _write(int file, char *ptr, int len)
{
    HAL_UART_Transmit(&huart2, (uint8_t *)ptr, len, HAL_MAX_DELAY);
    return len;
}

/* Fine conversione ADC1 trasferita dal DMA: una chiamata ogni 5 ms (istante t_k) */
void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc)
{
    AcqSync_AdcConvCpltCallback(hadc);
}

/* Overrun o errore DMA */
void HAL_ADC_ErrorCallback(ADC_HandleTypeDef *hadc)
{
    AcqSync_AdcErrorCallback(hadc);
}

/* Antirimbalzo non bloccante: il pin e' letto una volta per campione (ogni 5 ms) e lo stato
 * e' accettato quando resta uguale per BUTTON_STABLE_SAMPLES letture consecutive. */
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
        if (now == GPIO_PIN_SET)            /* fronte di pressione */
        {
            uint8_t en = (uint8_t)!AcqSync_GetFsrContactExpected();
            AcqSync_SetFsrContactExpected(en);
            printf("Controllo FSR scollegato: %s\r\n", en ? "ON" : "OFF");
        }
    }
}

/* LED: LD2 lampeggia (1 Hz se tutto regolare, 5 Hz con fault attivi),
 * LED esterni accesi in presenza dei rispettivi gruppi di fault. */
static void Led_Task(void)
{
    static uint16_t hb_count = 0;
    uint16_t faults = AcqSync_GetActiveFaults();
    uint16_t hb_period = (faults != FAULT_NONE) ? HEARTBEAT_FAULT_SAMPLES : HEARTBEAT_OK_SAMPLES;

    HAL_GPIO_WritePin(LED_FSR_PORT, LED_FSR_PIN, (faults & FAULT_MASK_FSR) ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(LED_I2C_PORT, LED_I2C_PIN, (faults & FAULT_MASK_I2C) ? GPIO_PIN_SET : GPIO_PIN_RESET);

    if (++hb_count >= hb_period)
    {
        hb_count = 0;
        HAL_GPIO_TogglePin(LED_STATUS_PORT, LED_STATUS_PIN);
    }

    /* Messaggio solo quando la bitmask cambia (evento raro: non pesa sul ciclo) */
    if (faults != last_faults)
    {
        printf("FAULT 0x%04X -> 0x%04X\r\n", last_faults, faults);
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
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}

#ifdef  USE_FULL_ASSERT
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

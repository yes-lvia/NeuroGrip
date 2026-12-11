/*
 * acq_sync.h
 *
 *  NeuroGrip - Fase 2
 *  Acquisizione sincrona a 200 Hz (TIM6 -> TRGO -> ADC1 -> DMA circolare), lettura IMU,
 *  controllo OLED, costruzione del pacchetto SensorPacket_t e gestione dei guasti.
 *  Stessa catena dell'esempio UART_BiosignalMonitoring del corso.
 *
 *  Schema temporale (un ciclo ogni Ts = 5 ms):
 *   t_k   : update event di TIM6 -> TRGO avvia in hardware la conversione ADC1 (nessuna ISR del timer)
 *   +6 us : fine conversione (247.5 + 12.5 cicli a 42.5 MHz), il DMA (circolare) copia il risultato
 *           in memoria -> HAL_ADC_ConvCpltCallback
 *           (ISR breve: salva raw, tempo e indice, alza il flag sample_ready)
 *   main  : AcqSync_Process() vede il flag, legge l'IMU via I2C (fuori dall'ISR),
 *           valuta i guasti e prepara il pacchetto, letto subito dopo con AcqSync_GetPacket().
 */

#ifndef INC_ACQ_SYNC_H_
#define INC_ACQ_SYNC_H_

#include <stdint.h>
#include "neurogrip_types.h"
#include "adc.h"
#include "tim.h"
#include "i2c.h"

/* ---------------------------------------------------------------------------
 * Parametri FSR402 (partitore con pull-down da 10 kOhm alimentato a 3.3 V)
 * Il partitore ha un'impedenza di uscita fino a ~10 kOhm: per questo il tempo di campionamento
 * del canale ADC e' 247.5 cicli (~5.8 us a 42.5 MHz) invece dei 2.5 cicli di default, che
 * non bastano a caricare il condensatore di campionamento attraverso R_IN (t_C = (R_ADC + R_IN) C_ADC).
 * ------------------------------------------------------------------------- */
#define FSR_VREF                    3.3f        /* [V]                                    */
#define FSR_ADC_LEVELS              4096.0f     /* 2^12                                   */
#define FSR_R_PULLDOWN              10000.0f    /* [Ohm]                                  */
#define FSR_ADC_MIN_VALID           15U         /* sotto: possibile circuito aperto       */
#define FSR_ADC_MAX_VALID           4080U       /* sopra: possibile cortocircuito         */

/* Contatori di persistenza: stessa logica del debounce del pulsante (teoria, p. 57).
 * Un valore fuori soglia diventa guasto solo se resta tale per N campioni consecutivi. */
#define FSR_OPEN_PERSIST_SAMPLES    400U        /* 2 s: tollera i rilasci del finger tapping */
#define FSR_SHORT_PERSIST_SAMPLES   40U         /* 200 ms                                 */
#define FSR_CLEAR_SAMPLES           20U         /* 100 ms di valori validi per azzerare   */

/* ---------------------------------------------------------------------------
 * Parametri I2C / OLED
 * ------------------------------------------------------------------------- */
#define OLED_I2C_ADDR               (0x3CU << 1)
#define OLED_I2C_TIMEOUT_MS         2U
#define OLED_CHECK_PERIOD_SAMPLES   200U        /* controllo presenza OLED ogni 1 s       */
#define OLED_MAX_CONSEC_ERR         3U
#define IMU_RETRY_INTERVAL_MS       1000U       /* nuovo tentativo di MPU6500_Init al secondo */

/* Statistiche della qualita' dell'acquisizione (mostrate nel report) */
typedef struct
{
    uint32_t missed_samples;    /* campioni non serviti entro Ts (FAULT_DEADLINE) */
    uint32_t imu_reinit;        /* tentativi di reinizializzazione dell'IMU      */
    uint32_t adc_restarts;      /* riavvii della catena ADC + DMA dopo un errore  */
} AcqSync_Stats_t;

/* Inizializzazione: IMU, controllo OLED, calibrazione ADC, avvio ADC1 DMA e TIM6.
 * Restituisce HAL_ERROR solo se ADC o TIM6 non partono; i guasti dei sensori sono
 * riportati nei flag e non bloccano l'avvio. */
HAL_StatusTypeDef AcqSync_Init(ADC_HandleTypeDef *hadc, TIM_HandleTypeDef *htim, I2C_HandleTypeDef *hi2c);

/* Da chiamare a ogni iterazione del while(1). Restituisce 1 se ha prodotto un nuovo
 * pacchetto (quindi una volta ogni 5 ms), 0 altrimenti. */
uint8_t  AcqSync_Process(void);

/* Copia l'ultimo pacchetto prodotto. Restituisce 1 se il pacchetto e' nuovo. */
uint8_t  AcqSync_GetPacket(SensorPacket_t *pkt);

/* Bitmask dei fault attivi (persistenti), indipendente dal singolo pacchetto. */
uint16_t AcqSync_GetActiveFaults(void);

/* Il controllo FAULT_FSR_OPEN ha senso solo quando il protocollo prevede contatto sul sensore
 * (prova 2 pinza/rilascio, prova 3 finger tapping). Durante la prova 1 (tremore a riposo)
 * la lettura a vuoto e' fisiologicamente vicina a 0 e non va interpretata come guasto. */
void     AcqSync_SetFsrContactExpected(uint8_t enable);

/* Restituisce 1 (una sola volta) quando l'OLED torna raggiungibile dopo un guasto:
 * il driver del display deve rinviare la sequenza di inizializzazione. */
uint8_t  AcqSync_OledNeedsReinit(void);

void     AcqSync_GetStats(AcqSync_Stats_t *stats);

/* Da richiamare dentro le callback HAL in main.c */
void     AcqSync_AdcConvCpltCallback(ADC_HandleTypeDef *hadc);
void     AcqSync_AdcErrorCallback(ADC_HandleTypeDef *hadc);

/* Conversione FSR: valore ADC -> tensione sul partitore [V] */
float    FSR_RawToVoltage(uint16_t raw);

#endif /* INC_ACQ_SYNC_H_ */

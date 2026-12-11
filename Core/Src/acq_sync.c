/*
 * acq_sync.c
 *
 *  NeuroGrip - Fase 2
 *  Acquisizione sincrona a 200 Hz e gestione dei guasti dei sensori.
 */

#include <string.h>
#include "acq_sync.h"
#include "mpu6500.h"

#define ADC_DMA_LEN     1U      /* un solo canale (FSR): una conversione per ogni trigger di TIM6 */

/* ---------------------------------------------------------------------------
 * Handle delle periferiche
 * ------------------------------------------------------------------------- */
static ADC_HandleTypeDef *adc_handle   = NULL;
static TIM_HandleTypeDef *timer_handle = NULL;
static I2C_HandleTypeDef *i2c_handle   = NULL;

/* Buffer scritto dal DMA in modalita' circolare (DMAContinuousRequests = ENABLE, come negli
 * esempi del corso): un elemento, aggiornato a ogni trigger di TIM6 */
static uint16_t adc_dma_buf[ADC_DMA_LEN];

/* ---------------------------------------------------------------------------
 * Variabili condivise tra ISR (callback ADC/DMA) e main loop: volatile
 * ------------------------------------------------------------------------- */
static volatile uint8_t  sample_ready   = 0;   /* 1 = nuovo campione da servire           */
static volatile uint16_t isr_fsr_raw    = 0;
static volatile uint32_t isr_time_ms    = 0;
static volatile uint32_t isr_index      = 0;
static volatile uint32_t sample_counter = 0;
static volatile uint32_t isr_missed     = 0;   /* campioni arrivati con il precedente ancora da servire */
static volatile uint8_t  adc_error      = 0;

/* ---------------------------------------------------------------------------
 * Stato usato solo nel main loop
 * ------------------------------------------------------------------------- */
static uint16_t active_faults   = FAULT_NONE;
static uint32_t missed_seen     = 0;
static uint32_t last_imu_retry_ms = 0;
static uint8_t  imu_ready       = 0;
static uint16_t fsr_low_cnt     = 0;
static uint16_t fsr_high_cnt    = 0;
static uint16_t fsr_ok_cnt      = 0;
static uint8_t  fsr_contact_expected = 0;
static uint16_t oled_div        = 0;
static uint8_t  oled_err        = 0;
static uint8_t  oled_reinit_req = 0;
static AcqSync_Stats_t stats = {0};

/* Ultimo pacchetto prodotto: il main loop lo legge subito dopo AcqSync_Process() */
static SensorPacket_t last_pkt;
static uint8_t        pkt_new = 0;


/* ===========================================================================
 * Conversione FSR
 * ========================================================================= */

float FSR_RawToVoltage(uint16_t raw)
{
    return (float)raw * FSR_VREF / FSR_ADC_LEVELS;
}


/* ===========================================================================
 * Funzioni interne
 * ========================================================================= */

static void adc_restart(void)
{
    /* Come indicato a lezione per l'overrun: arresto e riavvio di ADC + DMA.
     * TIM6 continua a generare il TRGO, quindi la base dei tempi non cambia. */
    HAL_ADC_Stop_DMA(adc_handle);
    HAL_ADC_Start_DMA(adc_handle, (uint32_t *)adc_dma_buf, ADC_DMA_LEN);
    stats.adc_restarts++;
}

static void fsr_check_faults(uint16_t raw)
{
    /* Contatori di persistenza: un singolo valore fuori soglia non e' un guasto */
    if (raw < FSR_ADC_MIN_VALID)
    {
        if (fsr_low_cnt < 0xFFFFU) fsr_low_cnt++;
        fsr_high_cnt = 0;
        fsr_ok_cnt = 0;
    }
    else if (raw > FSR_ADC_MAX_VALID)
    {
        if (fsr_high_cnt < 0xFFFFU) fsr_high_cnt++;
        fsr_low_cnt = 0;
        fsr_ok_cnt = 0;
    }
    else
    {
        if (fsr_ok_cnt < 0xFFFFU) fsr_ok_cnt++;
        fsr_low_cnt = 0;
        fsr_high_cnt = 0;
    }

    if (fsr_contact_expected && (fsr_low_cnt >= FSR_OPEN_PERSIST_SAMPLES))
        active_faults |= FAULT_FSR_OPEN;
    if (!fsr_contact_expected)
        active_faults &= (uint16_t)~FAULT_FSR_OPEN;

    if (fsr_high_cnt >= FSR_SHORT_PERSIST_SAMPLES)
        active_faults |= FAULT_FSR_SHORT;

    if (fsr_ok_cnt >= FSR_CLEAR_SAMPLES)
        active_faults &= (uint16_t)~(FAULT_FSR_OPEN | FAULT_FSR_SHORT);
}

static void imu_init(void)
{
    int8_t res = MPU6500_Init(i2c_handle);

    imu_ready = (res == MPU6500_OK) ? 1U : 0U;
    active_faults &= (uint16_t)~(FAULT_IMU_ID | FAULT_IMU_I2C);
    if (res == MPU6500_ERR_ID)
        active_faults |= FAULT_IMU_ID;
    else if (res != MPU6500_OK)
        active_faults |= FAULT_IMU_I2C;
}

static void imu_acquire(SensorPacket_t *pkt, uint16_t *sample_flags)
{
    MPU6500_Data_t imu;
    uint32_t now;

    if (imu_ready && (MPU6500_ReadAll(&imu) == MPU6500_OK))
    {
        for (uint8_t i = 0; i < 3U; i++)
        {
            pkt->accel_g[i]  = imu.accel_g[i];
            pkt->gyro_dps[i] = imu.gyro_dps[i];
        }
        active_faults &= (uint16_t)~FAULT_IMU_I2C;
        return;
    }

    /* Dato IMU mancante in questo campione: valori a zero e flag nel pacchetto */
    for (uint8_t i = 0; i < 3U; i++)
    {
        pkt->accel_g[i]  = 0.0f;
        pkt->gyro_dps[i] = 0.0f;
    }
    *sample_flags |= FAULT_IMU_I2C;

    /* Guasto persistente: errori consecutivi oltre soglia */
    if (imu_ready && (MPU6500_GetConsecErrors() >= MPU6500_MAX_CONSEC_ERR))
    {
        imu_ready = 0;
        active_faults |= FAULT_IMU_I2C;
    }

    /* IMU non disponibile: nuova inizializzazione al massimo una volta al secondo
     * (se il sensore e' stato ricollegato torna in sleep e va riconfigurato) */
    now = HAL_GetTick();
    if (!imu_ready && ((now - last_imu_retry_ms) >= IMU_RETRY_INTERVAL_MS))
    {
        last_imu_retry_ms = now;
        stats.imu_reinit++;
        imu_init();
    }
}

static void oled_check(void)
{
    if (++oled_div < OLED_CHECK_PERIOD_SAMPLES)
        return;
    oled_div = 0;

    /* Un solo tentativo con timeout breve */
    if (HAL_I2C_IsDeviceReady(i2c_handle, OLED_I2C_ADDR, 1, OLED_I2C_TIMEOUT_MS) == HAL_OK)
    {
        if (active_faults & FAULT_OLED_I2C)
            oled_reinit_req = 1;        /* il display e' tornato: andra' reinizializzato */
        oled_err = 0;
        active_faults &= (uint16_t)~FAULT_OLED_I2C;
        return;
    }

    if (oled_err < 255U)
        oled_err++;
    if (oled_err >= OLED_MAX_CONSEC_ERR)
        active_faults |= FAULT_OLED_I2C;
}


/* ===========================================================================
 * API
 * ========================================================================= */

HAL_StatusTypeDef AcqSync_Init(ADC_HandleTypeDef *hadc, TIM_HandleTypeDef *htim, I2C_HandleTypeDef *hi2c)
{
    HAL_StatusTypeDef st;

    if ((hadc == NULL) || (htim == NULL) || (hi2c == NULL))
        return HAL_ERROR;

    adc_handle   = hadc;
    timer_handle = htim;
    i2c_handle   = hi2c;

    /* 1. IMU (prima dell'avvio del timer, cosi' l'inizializzazione non interferisce con i campioni) */
    imu_init();
    last_imu_retry_ms = HAL_GetTick();

    /* 2. Presenza dell'OLED */
    if (HAL_I2C_IsDeviceReady(i2c_handle, OLED_I2C_ADDR, 3, OLED_I2C_TIMEOUT_MS) != HAL_OK)
    {
        active_faults |= FAULT_OLED_I2C;
        oled_err = OLED_MAX_CONSEC_ERR;
    }

    /* 3. Calibrazione dell'offset dell'ADC (da eseguire con ADC disabilitato, prima dello start) */
    if (HAL_ADCEx_Calibration_Start(adc_handle, ADC_SINGLE_ENDED) != HAL_OK)
        return HAL_ERROR;

    /* 4. ADC in attesa del trigger esterno (TRGO di TIM6), risultati trasferiti dal DMA */
    st = HAL_ADC_Start_DMA(adc_handle, (uint32_t *)adc_dma_buf, ADC_DMA_LEN);
    if (st != HAL_OK)
        return st;

    /* 5. Avvio del timer senza interrupt: il TRGO e' gestito in hardware */
    st = HAL_TIM_Base_Start(timer_handle);
    if (st != HAL_OK)
        HAL_ADC_Stop_DMA(adc_handle);
    return st;
}

uint8_t AcqSync_Process(void)
{
    uint16_t sample_flags = FAULT_NONE;
    uint32_t missed;

    /* Errore segnalato dalla HAL (overrun o errore DMA): riavvio della catena */
    if (adc_error)
    {
        adc_error = 0;
        active_faults |= FAULT_ADC;
        adc_restart();
    }

    if (!sample_ready)
        return 0;

    /* Copia dei dati salvati dalla ISR, poi rilascio del flag.
     * Il campione successivo arriva dopo 5 ms: la copia (poche istruzioni) e' completata molto prima. */
    last_pkt.fsr_raw      = isr_fsr_raw;
    last_pkt.timestamp_ms = isr_time_ms;
    last_pkt.sample_index = isr_index;
    missed                = isr_missed;
    sample_ready = 0;

    active_faults &= (uint16_t)~FAULT_ADC;

    if (missed != missed_seen)
    {
        stats.missed_samples += (missed - missed_seen);
        missed_seen = missed;
        sample_flags |= FAULT_DEADLINE;
    }

    /* --- FSR --- */
    last_pkt.fsr_voltage = FSR_RawToVoltage(last_pkt.fsr_raw);
    fsr_check_faults(last_pkt.fsr_raw);

    /* --- IMU (lettura I2C bloccante con timeout di 2 ms, eseguita nel main e non nella ISR) --- */
    imu_acquire(&last_pkt, &sample_flags);

    /* --- OLED (controllo periodico di presenza) --- */
    oled_check();

    last_pkt.fault_flags = (uint16_t)(active_faults | sample_flags);
    pkt_new = 1;
    return 1;
}

uint8_t AcqSync_GetPacket(SensorPacket_t *pkt)
{
    if ((pkt == NULL) || !pkt_new)
        return 0;
    *pkt = last_pkt;
    pkt_new = 0;
    return 1;
}

uint16_t AcqSync_GetActiveFaults(void)
{
    return active_faults;
}

void AcqSync_SetFsrContactExpected(uint8_t enable)
{
    fsr_contact_expected = (enable != 0U) ? 1U : 0U;
    fsr_low_cnt = 0;
}

uint8_t AcqSync_OledNeedsReinit(void)
{
    uint8_t req = oled_reinit_req;
    oled_reinit_req = 0;
    return req;
}

void AcqSync_GetStats(AcqSync_Stats_t *s)
{
    if (s != NULL)
        memcpy(s, &stats, sizeof(AcqSync_Stats_t));
}


/* ===========================================================================
 * Callback (contesto di interrupt): solo copie e flag, nessuna chiamata bloccante
 * ========================================================================= */

void AcqSync_AdcConvCpltCallback(ADC_HandleTypeDef *hadc)
{
    if (hadc != adc_handle)
        return;

    if (sample_ready)
        isr_missed++;               /* il campione precedente non e' stato servito in tempo */

    isr_fsr_raw = adc_dma_buf[0];
    isr_time_ms = HAL_GetTick();
    isr_index   = sample_counter;
    sample_counter++;
    sample_ready = 1;
}

/* Chiamata da HAL_ADC_ErrorCallback (overrun o errore DMA): richiede l'interrupt ADC1_2
 * abilitato nell'NVIC. La catena viene riavviata nel main loop (AcqSync_Process). */
void AcqSync_AdcErrorCallback(ADC_HandleTypeDef *hadc)
{
    if (hadc == adc_handle)
        adc_error = 1;
}

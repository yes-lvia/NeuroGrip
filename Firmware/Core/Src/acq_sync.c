/*
 * acq_sync.c
 *
 *  NeuroGrip - synchronous acquisition of FSR and IMU at 200 Hz and fault checks.
 */

#include "acq_sync.h"                                           /* Module interface */
#include "mpu6500.h"                                            /* IMU driver */

/* FSR402 in a voltage divider: 3.3 V - FSR - output (PA0) - 10 kOhm - GND */
#define V_REF                   3.3f                            /* [V] */
#define LEVELS                  4096.0f                         /* 2^12 */
#define R_PULLDOWN              10000.0f                        /* [Ohm] */

/* Fault checks */
#define FSR_RAW_MIN             15U                             /* Below: open circuit or no pressure */
#define FSR_RAW_MAX             4080U                           /* Above: short circuit */
#define FSR_OPEN_SAMPLES        400U                            /* 2 s in a row */
#define FSR_SHORT_SAMPLES       40U                             /* 200 ms in a row */
#define IMU_MAX_ERRORS          3U                              /* Consecutive failed readings */
#define IMU_RETRY_MS            1000U                           /* One recovery attempt per second */

static ADC_HandleTypeDef *adc_handle   = NULL;                  /* ADC handle */
static TIM_HandleTypeDef *timer_handle = NULL;                  /* Timer handle */

/* Variables shared between the ADC callback and main */
static volatile uint8_t  data_ready = 0;                        /* 1 = new sample available */
static volatile uint16_t isr_raw    = 0;                        /* ADC value */
static volatile uint32_t isr_time   = 0;                        /* Conversion time [ms] */
static volatile uint32_t isr_index  = 0;                        /* Sample number */

/* State of the checks (used only in main) */
static uint16_t active_faults    = FAULT_NONE;                  /* Active faults (one bit each) */
static uint8_t  contact_expected = 0;                           /* 1 = the patient must squeeze */
static uint16_t fsr_low_count    = 0;                           /* Consecutive low readings */
static uint16_t fsr_high_count   = 0;                           /* Consecutive high readings */
static uint8_t  imu_errors       = 0;                           /* Consecutive IMU errors */
static uint32_t imu_last_retry   = 0;                           /* Time of the last recovery attempt [ms] */


/* FSR conductance [uS]. From the divider V = VREF * R / (Rfsr + R) we obtain
 *   Rfsr = R * (VREF - V) / V   ->   G = 1 / Rfsr = V / (R * (VREF - V))
 * G grows roughly in proportion to the force, the voltage does not: for this reason the
 * percentage calculations (instability, decrement, 90%-10%) are done on G. */
static float fsr_conductance(float voltage)                     /* Conversion from voltage to conductance */
{
    return 1.0e6f * voltage / (R_PULLDOWN * (V_REF - voltage));  /* G = V / (R * (VREF - V)), in uS */
}

/* An FSR fault is declared only if the abnormal reading persists over time */
static void fsr_check(uint16_t raw)                             /* FSR fault check */
{
    if (!contact_expected || (raw >= FSR_RAW_MIN))              /* Contact not required or normal reading */
        fsr_low_count = 0;                                      /* Clears the low reading counter */
    else if (fsr_low_count < FSR_OPEN_SAMPLES)                  /* Low reading during the pinch */
        fsr_low_count++;                                        /* Increments up to the limit */

    if (raw <= FSR_RAW_MAX)                                     /* Reading below full scale */
        fsr_high_count = 0;                                     /* Clears the high reading counter */
    else if (fsr_high_count < FSR_SHORT_SAMPLES)                /* Full-scale reading */
        fsr_high_count++;                                       /* Increments up to the limit */

    active_faults &= (uint16_t)~FAULT_MASK_FSR;                 /* Clears the FSR fault bits */
    if (fsr_low_count >= FSR_OPEN_SAMPLES)                      /* Low reading for 2 s */
        active_faults |= FAULT_FSR_OPEN;                        /* Reports a disconnected FSR */
    if (fsr_high_count >= FSR_SHORT_SAMPLES)                    /* High reading for 200 ms */
        active_faults |= FAULT_FSR_SHORT;                       /* Reports an FSR short circuit */
}

/* Updates the IMU faults according to the initialization result */
static void imu_set_status(int8_t result)                       /* IMU fault update */
{
    active_faults &= (uint16_t)~FAULT_MASK_IMU;                 /* Clears the IMU fault bits */
    if (result == MPU6500_ERR_ID)                               /* Wrong identifier */
        active_faults |= FAULT_IMU_ID;                          /* Reports an unrecognized IMU */
    else if (result != MPU6500_OK)                              /* Any other error */
        active_faults |= FAULT_IMU_I2C;                         /* Reports an I2C error */
}

/* IMU reading. If the data is not available the sample is marked as invalid;
 * after IMU_MAX_ERRORS consecutive errors the sensor is declared faulty and the firmware
 * tries to reinitialize it once per second. */
static void imu_acquire(SensorPacket_t *pkt)                    /* IMU reading with error handling */
{
    if (((active_faults & FAULT_MASK_IMU) == 0U) &&             /* No IMU fault already active */
        (MPU6500_ReadAll(pkt->accel_g, pkt->gyro_dps) == MPU6500_OK))  /* Successful reading */
    {
        imu_errors = 0;                                         /* Clears the consecutive errors */
        return;                                                 /* Valid data: done */
    }

    for (uint8_t i = 0; i < 3U; i++)                            /* For each of the 3 axes */
    {
        pkt->accel_g[i]  = 0.0f;                                /* Acceleration not available */
        pkt->gyro_dps[i] = 0.0f;                                /* Angular velocity not available */
    }
    pkt->fault_flags |= FAULT_IMU_I2C;                          /* Marks the sample as invalid */

    if (imu_errors < IMU_MAX_ERRORS)                            /* Error limit not reached yet */
    {
        imu_errors++;                                           /* Counts the error */
        if (imu_errors == IMU_MAX_ERRORS)                       /* Third consecutive error */
            active_faults |= FAULT_IMU_I2C;                     /* Declares the fault */
    }

    /* Active fault and at least 1 s elapsed */
    if ((active_faults & FAULT_MASK_IMU) && ((HAL_GetTick() - imu_last_retry) >= IMU_RETRY_MS))
    {
        imu_last_retry = HAL_GetTick();                         /* Stores the time of the attempt */
        imu_set_status(MPU6500_Recover());                      /* Reinitializes the IMU and updates the faults */
        if ((active_faults & FAULT_MASK_IMU) == 0U)             /* Recovery successful */
            imu_errors = 0;                                     /* Clears the consecutive errors */
    }
}


/* Acquisition startup */
HAL_StatusTypeDef AcqSync_Init(ADC_HandleTypeDef *hadc, TIM_HandleTypeDef *htim, I2C_HandleTypeDef *hi2c)
{
    HAL_StatusTypeDef adc_status, tim_status;                   /* ADC and timer startup result */

    if ((hadc == NULL) || (htim == NULL) || (hi2c == NULL))     /* Pointer check */
        return HAL_ERROR;                                       /* Invalid handle */

    adc_handle   = hadc;                                        /* Stores the ADC handle */
    timer_handle = htim;                                        /* Stores the timer handle */

    imu_set_status(MPU6500_Init(hi2c));                         /* Initializes the IMU and records its status */

    /* ADC self-calibration: corrects the offset error, must run before the start */
    /* Calibration in single-ended mode */
    if (HAL_ADCEx_Calibration_Start(adc_handle, ADC_SINGLE_ENDED) != HAL_OK)
        return HAL_ERROR;                                       /* Calibration failed */

    /* ADC first (it waits for the trigger), then the timer: the first trigger is not lost */
    adc_status = HAL_ADC_Start_IT(adc_handle);                  /* Enables the ADC with interrupt */
    if (adc_status != HAL_OK)                                   /* ADC not started */
        return adc_status;                                      /* Returns the error */

    tim_status = HAL_TIM_Base_Start(timer_handle);              /* Starts TIM6 without interrupt */
    if (tim_status != HAL_OK)                                   /* Timer not started */
        HAL_ADC_Stop_IT(adc_handle);                            /* Stops the ADC */

    return tim_status;                                          /* Returns the result */
}

uint8_t AcqSync_Process(SensorPacket_t *pkt)                    /* Data packet preparation */
{
    if ((pkt == NULL) || !data_ready)                           /* Null pointer or no new sample */
        return 0;                                               /* No packet produced */

    /* Copy of the values saved by the callback: the next sample arrives after 5 ms */
    pkt->fsr_raw      = isr_raw;                                /* Raw FSR value */
    pkt->timestamp_ms = isr_time;                               /* Sampling time */
    pkt->sample_index = isr_index;                              /* Sample number */
    data_ready = 0;                                             /* Sample taken over */

    pkt->fsr_voltage     = (float)pkt->fsr_raw * V_REF / LEVELS;  /* Conversion to volts */
    pkt->fsr_conductance = fsr_conductance(pkt->fsr_voltage);   /* Conversion to conductance */
    pkt->fault_flags     = FAULT_NONE;                          /* No initial fault */
    if (pkt->fsr_raw > FSR_RAW_MAX)                             /* Full-scale reading */
        pkt->fault_flags |= FAULT_FSR_SHORT;                    /* Invalid FSR sample */

    fsr_check(pkt->fsr_raw);                                    /* Checks the FSR faults */
    imu_acquire(pkt);                                           /* Reads accelerometer and gyroscope */

    pkt->fault_flags |= active_faults;                          /* Adds the persistent faults */
    return 1;                                                   /* Packet ready */
}

uint16_t AcqSync_GetActiveFaults(void)                          /* Active fault getter */
{
    return active_faults;                                       /* Returns the fault bits */
}

void AcqSync_SetFsrContactExpected(uint8_t enable)              /* Sets the expected contact */
{
    contact_expected = enable;                                  /* Stores the request */
}

/* Interrupt context: only copies and flags, no blocking function */
void AcqSync_AdcConvCpltCallback(ADC_HandleTypeDef *hadc)       /* End-of-conversion callback */
{
    if (hadc != adc_handle)                                     /* Interrupt from another ADC */
        return;                                                 /* Ignores the call */

    isr_raw  = (uint16_t)HAL_ADC_GetValue(hadc);                /* Reads the conversion result */
    isr_time = HAL_GetTick();                                   /* Records the time [ms] */
    isr_index++;                                                /* Increments the sample number */
    data_ready = 1;                                             /* Signals the new sample to main */
}

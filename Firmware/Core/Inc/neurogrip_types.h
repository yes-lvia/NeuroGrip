/*
 * neurogrip_types.h
 *
 *  NeuroGrip - Fase 2: acquisizione sincrona e fault handling
 *  Aggiornamento RTC: aggiunto FAULT_RTC (DS1307 su I2C3).
 *  Strutture dati e costanti condivise tra i moduli (acq_sync, mpu6500, main, DSP Fase 3).
 */

#ifndef INC_NEUROGRIP_TYPES_H_
#define INC_NEUROGRIP_TYPES_H_

#include <stdint.h>

/* ---------------------------------------------------------------------------
 * Base dei tempi
 * ------------------------------------------------------------------------- */
#define NG_FS_HZ            200U        /* frequenza di campionamento [Hz]        */
#define NG_TS_MS            5U          /* periodo di campionamento Ts = 1/fs [ms] */

/* ---------------------------------------------------------------------------
 * Bitmask dei fault
 * Ogni fault occupa un bit di fault_flags: piu' fault possono essere attivi
 * contemporaneamente (es. FAULT_FSR_OPEN | FAULT_IMU_I2C).
 * ------------------------------------------------------------------------- */
typedef enum
{
    FAULT_NONE       = 0x0000U,
    FAULT_FSR_OPEN   = 0x0001U,  /* FSR scollegato / circuito aperto (raw < soglia minima, persistente) */
    FAULT_FSR_SHORT  = 0x0002U,  /* FSR in cortocircuito / saturazione (raw > soglia massima, persistente) */
    FAULT_IMU_I2C    = 0x0004U,  /* errore I2C verso MPU-6500 (NACK, timeout, bus occupato)             */
    FAULT_IMU_ID     = 0x0008U,  /* WHO_AM_I diverso dal valore atteso                                  */
    FAULT_OLED_I2C   = 0x0010U,  /* OLED SSD1306 non risponde all'indirizzo 0x3C                        */
    FAULT_ADC        = 0x0020U,  /* catena TIM6-ADC1-DMA ferma (nessun campione entro 4*Ts)             */
    FAULT_DEADLINE   = 0x0040U,  /* il main loop non ha servito un campione entro Ts (campione perso)   */
    FAULT_RING_FULL  = 0x0080U,  /* ring buffer pieno: pacchetto scartato (consumatore troppo lento)    */
    FAULT_RTC        = 0x0100U   /* DS1307 assente, non raggiungibile su I2C3 o con ora non impostata.
                                  * Aggiornamento RTC: non e' generato da acq_sync e non interrompe le
                                  * prove; i dati restano validi ma senza data e ora assolute.        */
} NG_Fault_t;

/* Maschere di gruppo, usate per pilotare i LED di segnalazione */
#define FAULT_MASK_FSR      (FAULT_FSR_OPEN | FAULT_FSR_SHORT)
#define FAULT_MASK_I2C      (FAULT_IMU_I2C | FAULT_IMU_ID | FAULT_OLED_I2C)
#define FAULT_MASK_TIMING   (FAULT_ADC | FAULT_DEADLINE | FAULT_RING_FULL)

/* ---------------------------------------------------------------------------
 * Pacchetto sincrono: tutti i dati si riferiscono allo stesso istante t_k
 * (istante dell'evento di update di TIM6 che ha avviato la conversione ADC).
 * ------------------------------------------------------------------------- */
typedef struct
{
    uint32_t sample_index;   /* indice k del campione (salta in caso di campioni persi)   */
    uint32_t timestamp_ms;   /* HAL_GetTick() al termine della conversione ADC di t_k [ms] */
    uint16_t fsr_raw;        /* uscita ADC a 12 bit (0..4095)                              */
    float    fsr_voltage;    /* tensione sul partitore [V] (0..3.3)                       */
    float    accel_g[3];     /* accelerazione X, Y, Z [g]                                  */
    float    gyro_dps[3];    /* velocita' angolare X, Y, Z [deg/s]                         */
    uint16_t fault_flags;    /* bitmask NG_Fault_t valida per questo campione              */
} SensorPacket_t;

#endif /* INC_NEUROGRIP_TYPES_H_ */

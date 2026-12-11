/*
 * mpu6500.h
 *
 *  NeuroGrip - Fase 2
 *  Driver I2C per l'IMU MPU-6500 (accelerometro + giroscopio) con gestione degli errori I2C.
 *
 *  Configurazione applicata da MPU6500_Init():
 *   - uscita dallo sleep mode (PWR_MGMT_1)
 *   - DLPF giroscopio  DLPF_CFG   = 3 -> banda ~41 Hz, campionamento interno 1 kHz
 *   - DLPF accelerom.  A_DLPF_CFG = 3 -> banda ~41-45 Hz, campionamento interno 1 kHz
 *   - SMPLRT_DIV = 0 -> i registri dati vengono aggiornati a 1 kHz: il dato letto dal
 *     microcontrollore a 200 Hz ha un'eta' massima di 1 ms
 *   - fondo scala accelerometro +-4 g  (8192 LSB/g)
 *   - fondo scala giroscopio   +-500 deg/s (65.5 LSB/(deg/s))
 */

#ifndef INC_MPU6500_H_
#define INC_MPU6500_H_

#include <stdint.h>
#include "i2c.h"

/* Codici di ritorno (stessa convenzione del driver ds1307 visto a lezione) */
#define MPU6500_OK          0
#define MPU6500_ERR_I2C     -1      /* NACK, timeout o bus occupato */
#define MPU6500_ERR_ID      -2      /* WHO_AM_I inatteso            */
#define MPU6500_ERR_PARAM   -3      /* puntatore nullo / driver non inizializzato */

/* Indirizzo I2C: 0x68 (AD0 = GND). Le funzioni HAL vogliono l'indirizzo a 7 bit shiftato di 1. */
#define MPU6500_I2C_ADDR        (0x68U << 1)

/* Valori attesi di WHO_AM_I (registro 0x75) */
#define MPU6500_WHO_AM_I_VAL    0x70U
#define MPU9250_WHO_AM_I_VAL    0x71U   /* alcuni moduli venduti come "6500" montano un MPU-9250 */

/* Timeout delle singole transazioni [ms]: deve restare sotto Ts = 5 ms */
#define MPU6500_I2C_TIMEOUT_MS  2U

/* Numero di errori consecutivi oltre il quale si dichiara FAULT_IMU_I2C e si tenta il recupero */
#define MPU6500_MAX_CONSEC_ERR  3U

/* Pin del bus I2C1 (devono coincidere con la configurazione CubeMX), usati dal recupero del bus */
#define I2C1_SCL_PORT           GPIOB
#define I2C1_SCL_PIN            GPIO_PIN_8
#define I2C1_SDA_PORT           GPIOB
#define I2C1_SDA_PIN            GPIO_PIN_9

typedef struct
{
    float accel_g[3];       /* [g]      */
    float gyro_dps[3];      /* [deg/s]  */
    float temp_c;           /* [degC] temperatura del die */
} MPU6500_Data_t;

/* Verifica presenza e WHO_AM_I, poi scrive e rilegge i registri di configurazione. */
int8_t  MPU6500_Init(I2C_HandleTypeDef *hi2c);

/* Lettura burst di 14 byte (ACCEL_XOUT_H..GYRO_ZOUT_L) e conversione in unita' fisiche. */
int8_t  MPU6500_ReadAll(MPU6500_Data_t *data);

/* Numero di letture fallite consecutive (azzerato da una lettura corretta). */
uint8_t MPU6500_GetConsecErrors(void);

/* Ultimo valore letto di WHO_AM_I (utile per il debug). */
uint8_t MPU6500_GetWhoAmI(void);

/* Recupero completo: sblocco del bus + reinizializzazione della periferica I2C + riconfigurazione IMU. */
int8_t  MPU6500_Recover(void);

/* Sblocco del bus I2C (9 impulsi di clock + condizione di STOP) e reinizializzazione della periferica.
 * Il bus e' condiviso con l'OLED, quindi la funzione e' usata anche per FAULT_OLED_I2C. */
HAL_StatusTypeDef I2C_BusRecovery(I2C_HandleTypeDef *hi2c);

#endif /* INC_MPU6500_H_ */

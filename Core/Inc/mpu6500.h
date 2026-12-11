/*
 * mpu6500.h
 *
 *  NeuroGrip - Fase 2
 *  Driver I2C per l'IMU MPU-6500 (accelerometro + giroscopio), con la stessa struttura del
 *  driver ds1307 visto a lezione: funzioni di init, lettura e codici di ritorno.
 *
 *  Configurazione applicata da MPU6500_Init():
 *   - uscita dallo sleep mode (PWR_MGMT_1)
 *   - DLPF giroscopio  DLPF_CFG   = 3 -> banda ~41 Hz, campionamento interno 1 kHz
 *   - DLPF accelerom.  A_DLPF_CFG = 3 -> banda ~41-45 Hz, campionamento interno 1 kHz
 *   - SMPLRT_DIV = 0 -> i registri dati vengono aggiornati a 1 kHz: il dato letto dal
 *     microcontrollore a 200 Hz ha un'eta' massima di 1 ms
 *   - fondo scala accelerometro +-4 g  (8192 LSB/g)
 *   - fondo scala giroscopio   +-500 deg/s (65.5 LSB/(deg/s))
 *
 *  Gestione degli errori: una lettura fallita restituisce MPU6500_ERR_I2C; dopo
 *  MPU6500_MAX_CONSEC_ERR errori consecutivi acq_sync dichiara il guasto e riprova
 *  MPU6500_Init() una volta al secondo (sensore ricollegato -> riconfigurato).
 */

#ifndef INC_MPU6500_H_
#define INC_MPU6500_H_

#include <stdint.h>
#include "i2c.h"

/* Codici di ritorno (stessa convenzione del driver ds1307 visto a lezione) */
#define MPU6500_OK          0
#define MPU6500_ERR_I2C     -1      /* NACK o timeout               */
#define MPU6500_ERR_ID      -2      /* WHO_AM_I inatteso            */
#define MPU6500_ERR_PARAM   -3      /* puntatore nullo / driver non inizializzato */

/* Indirizzo I2C: 0x68 (AD0 = GND). Le funzioni HAL vogliono l'indirizzo a 7 bit shiftato di 1.
 * Il DS1307 ha lo stesso indirizzo 0x68: per questo e' collegato a un bus diverso (I2C3). */
#define MPU6500_I2C_ADDR        (0x68U << 1)

/* Valori attesi di WHO_AM_I (registro 0x75) */
#define MPU6500_WHO_AM_I_VAL    0x70U
#define MPU9250_WHO_AM_I_VAL    0x71U   /* alcuni moduli venduti come "6500" montano un MPU-9250 */

/* Timeout delle singole transazioni [ms]: deve restare sotto Ts = 5 ms */
#define MPU6500_I2C_TIMEOUT_MS  2U

/* Numero di errori consecutivi oltre il quale si dichiara FAULT_IMU_I2C */
#define MPU6500_MAX_CONSEC_ERR  3U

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

#endif /* INC_MPU6500_H_ */

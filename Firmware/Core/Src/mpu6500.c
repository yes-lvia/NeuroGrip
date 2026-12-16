/*
 * mpu6500.c
 *
 *  NeuroGrip - Fase 2
 *  Driver I2C per MPU-6500.
 *
 *  Fonti dei valori numerici:
 *   - sensibilita' 8192 LSB/g (+-4 g), 65.5 LSB/(deg/s) (+-500 deg/s), temperatura
 *     333.87 LSB/degC con offset 0 LSB a 21 degC: product specification MPU-9250 rev. 1.0
 *     fornita dal docente (Tab. 1, Tab. 2, Tab. 4), identiche per MPU-6500;
 *   - indirizzi e campi dei registri: "MPU-6500 Register Map and Descriptions" (RM-MPU-6500A-00).
 */

#include "mpu6500.h"

/* ---------------------------------------------------------------------------
 * Registri interni (RM-MPU-6500A-00)
 * ------------------------------------------------------------------------- */
#define REG_SMPLRT_DIV      0x19U
#define REG_CONFIG          0x1AU   /* DLPF_CFG[2:0]                         */
#define REG_GYRO_CONFIG     0x1BU   /* GYRO_FS_SEL[4:3], FCHOICE_B[1:0]       */
#define REG_ACCEL_CONFIG    0x1CU   /* ACCEL_FS_SEL[4:3]                     */
#define REG_ACCEL_CONFIG2   0x1DU   /* ACCEL_FCHOICE_B[3], A_DLPF_CFG[2:0]    */
#define REG_ACCEL_XOUT_H    0x3BU   /* primo dei 14 registri dati             */
#define REG_PWR_MGMT_1      0x6BU
#define REG_PWR_MGMT_2      0x6CU
#define REG_WHO_AM_I        0x75U

#define BURST_LEN           14U     /* 6 accel + 2 temp + 6 gyro */
#define N_TRIALS_READY      3U      /* tentativi di HAL_I2C_IsDeviceReady */

/* Fattori di conversione */
#define ACCEL_SENS_4G       8192.0f     /* LSB/g          */
#define GYRO_SENS_500       65.5f       /* LSB/(deg/s)    */
#define TEMP_SENS           333.87f     /* LSB/degC       */
#define TEMP_ROOM_C         21.0f       /* degC a 0 LSB   */

static I2C_HandleTypeDef *i2c_imu = NULL;
static uint8_t consec_err = 0;
static uint8_t who_am_i = 0;

/* Tabella di configurazione {registro, valore}: scritta e poi riletta per verifica. */
static const uint8_t imu_config[][2] =
{
    { REG_PWR_MGMT_1,    0x01U },  /* SLEEP = 0, CLKSEL = 1 (PLL del giroscopio se pronto)   */
    { REG_PWR_MGMT_2,    0x00U },  /* tutti gli assi di accelerometro e giroscopio attivi     */
    { REG_CONFIG,        0x03U },  /* DLPF_CFG = 3: giroscopio ~41 Hz, temperatura ~42 Hz     */
    { REG_SMPLRT_DIV,    0x00U },  /* frequenza di aggiornamento = 1 kHz / (1 + 0) = 1 kHz    */
    { REG_GYRO_CONFIG,   0x08U },  /* GYRO_FS_SEL = 01 -> +-500 deg/s, FCHOICE_B = 00 (DLPF)  */
    { REG_ACCEL_CONFIG,  0x08U },  /* ACCEL_FS_SEL = 01 -> +-4 g                             */
    { REG_ACCEL_CONFIG2, 0x03U }   /* ACCEL_FCHOICE_B = 0, A_DLPF_CFG = 3 -> ~41-45 Hz        */
};
#define N_CONFIG_REGS   (sizeof(imu_config) / sizeof(imu_config[0]))


/* ---------------------------------------------------------------------------
 * Funzioni di supporto
 * ------------------------------------------------------------------------- */

/* Se il flag BUSY e' attivo il bus e' bloccato: la HAL attenderebbe fino a 25 ms
 * (I2C_TIMEOUT_BUSY in stm32g4xx_hal_i2c.c) prima di restituire errore.
 * Il controllo preventivo restituisce subito l'errore e mantiene la durata del ciclo limitata. */
static uint8_t bus_is_busy(void)
{
    return (__HAL_I2C_GET_FLAG(i2c_imu, I2C_FLAG_BUSY) == SET) ? 1U : 0U;
}

static HAL_StatusTypeDef write_reg(uint8_t reg, uint8_t value)
{
    if (bus_is_busy())
        return HAL_BUSY;
    return HAL_I2C_Mem_Write(i2c_imu, MPU6500_I2C_ADDR, reg, I2C_MEMADD_SIZE_8BIT,
                             &value, 1, MPU6500_I2C_TIMEOUT_MS);
}

static HAL_StatusTypeDef read_regs(uint8_t reg, uint8_t *buff, uint16_t len)
{
    if (bus_is_busy())
        return HAL_BUSY;
    return HAL_I2C_Mem_Read(i2c_imu, MPU6500_I2C_ADDR, reg, I2C_MEMADD_SIZE_8BIT,
                            buff, len, MPU6500_I2C_TIMEOUT_MS);
}


/* ---------------------------------------------------------------------------
 * API
 * ------------------------------------------------------------------------- */

int8_t MPU6500_Init(I2C_HandleTypeDef *hi2c)
{
    uint8_t readback;

    if (hi2c == NULL)
        return MPU6500_ERR_PARAM;

    i2c_imu = hi2c;

    /* 1. Il dispositivo risponde (ACK) al proprio indirizzo? */
    if (bus_is_busy())
        return MPU6500_ERR_I2C;
    if (HAL_I2C_IsDeviceReady(i2c_imu, MPU6500_I2C_ADDR, N_TRIALS_READY, MPU6500_I2C_TIMEOUT_MS) != HAL_OK)
        return MPU6500_ERR_I2C;

    /* 2. Identificazione: WHO_AM_I */
    if (read_regs(REG_WHO_AM_I, &who_am_i, 1) != HAL_OK)
        return MPU6500_ERR_I2C;
    if ((who_am_i != MPU6500_WHO_AM_I_VAL) && (who_am_i != MPU9250_WHO_AM_I_VAL))
        return MPU6500_ERR_ID;

    /* 3. Scrittura e rilettura dei registri di configurazione (ciclo limitato a N_CONFIG_REGS) */
    for (uint8_t i = 0; i < N_CONFIG_REGS; i++)
    {
        if (write_reg(imu_config[i][0], imu_config[i][1]) != HAL_OK)
            return MPU6500_ERR_I2C;

        if (read_regs(imu_config[i][0], &readback, 1) != HAL_OK)
            return MPU6500_ERR_I2C;

        if (readback != imu_config[i][1])
            return MPU6500_ERR_I2C;     /* scrittura non andata a buon fine */
    }

    consec_err = 0;
    return MPU6500_OK;
}


int8_t MPU6500_ReadAll(MPU6500_Data_t *data)
{
    uint8_t buff[BURST_LEN];
    int16_t raw[7];

    if ((data == NULL) || (i2c_imu == NULL))
        return MPU6500_ERR_PARAM;

    /* Lettura burst: un'unica transazione garantisce che accelerometro e giroscopio
     * appartengano allo stesso aggiornamento interno del sensore. */
    if (read_regs(REG_ACCEL_XOUT_H, buff, BURST_LEN) != HAL_OK)
    {
        if (consec_err < 255U)
            consec_err++;
        return MPU6500_ERR_I2C;
    }
    consec_err = 0;

    /* Ricostruzione dei 7 valori a 16 bit in complemento a 2 (byte alto per primo):
     * raw[0..2] = ACCEL X,Y,Z   raw[3] = TEMP   raw[4..6] = GYRO X,Y,Z */
    for (uint8_t i = 0; i < 7U; i++)
        raw[i] = (int16_t)(((uint16_t)buff[2U * i] << 8) | buff[2U * i + 1U]);

    for (uint8_t i = 0; i < 3U; i++)
    {
        data->accel_g[i]  = (float)raw[i]      / ACCEL_SENS_4G;
        data->gyro_dps[i] = (float)raw[i + 4U] / GYRO_SENS_500;
    }
    data->temp_c = (float)raw[3] / TEMP_SENS + TEMP_ROOM_C;

    return MPU6500_OK;
}


uint8_t MPU6500_GetConsecErrors(void)
{
    return consec_err;
}


uint8_t MPU6500_GetWhoAmI(void)
{
    return who_am_i;
}


int8_t MPU6500_Recover(void)
{
    if (i2c_imu == NULL)
        return MPU6500_ERR_PARAM;

    HAL_I2C_DeInit(i2c_imu);
    if (HAL_I2C_Init(i2c_imu) != HAL_OK)
        return MPU6500_ERR_I2C;

    /* Se l'IMU ha subito un'interruzione di alimentazione (es. filo staccato e ricollegato)
     * e' tornato in sleep con i registri di default: va riconfigurato. */
    return MPU6500_Init(i2c_imu);
}

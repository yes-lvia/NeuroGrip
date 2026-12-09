/*
 * imu_driver.c
 *
 *  Created on: Dec 9, 2026
 *      Author: silvi
 */

#include "imu_driver.h"

/* Fattori di scala per fondo scala default (±2g e ±250 deg/s) */
#define ACCEL_SENSITIVITY_2G    16384.0f
#define GYRO_SENSITIVITY_250    131.0f

bool IMU_Init(I2C_HandleTypeDef *hi2c) {
    uint8_t who_am_i = 0;
    uint8_t data = 0;

    /* 1. Verifica connessione leggendo WHO_AM_I (0x70 per MPU-6500, 0x68 per MPU-6050) */
    if (HAL_I2C_Mem_Read(hi2c, MPU6500_I2C_ADDR, MPU6500_REG_WHO_AM_I, 1, &who_am_i, 1, 100) != HAL_OK) {
        return false;
    }
    if (who_am_i != 0x70U && who_am_i != 0x68U) {
        return false;
    }

    /* 2. Sveglia il sensore (esce dalla modalità Sleep scrivendo 0x00 in PWR_MGMT_1) */
    data = 0x00U;
    if (HAL_I2C_Mem_Write(hi2c, MPU6500_I2C_ADDR, MPU6500_REG_PWR_MGMT_1, 1, &data, 1, 100) != HAL_OK) {
        return false;
    }

    /* 3. Imposta fondo scala accelerometro a ±2g (0x00) */
    if (HAL_I2C_Mem_Write(hi2c, MPU6500_I2C_ADDR, MPU6500_REG_ACCEL_CFG, 1, &data, 1, 100) != HAL_OK) {
        return false;
    }

    /* 4. Imposta fondo scala giroscopio a ±250 deg/s (0x00) */
    if (HAL_I2C_Mem_Write(hi2c, MPU6500_I2C_ADDR, MPU6500_REG_GYRO_CFG, 1, &data, 1, 100) != HAL_OK) {
        return false;
    }

    return true;
}

bool IMU_ReadAll(I2C_HandleTypeDef *hi2c, IMU_Data_t *data) {
    uint8_t raw[14];

    /* Lettura continua di 14 byte a partire da ACCEL_XOUT_H (0x3B) */
    if (HAL_I2C_Mem_Read(hi2c, MPU6500_I2C_ADDR, MPU6500_REG_ACCEL_XOUT, 1, raw, 14, 100) != HAL_OK) {
        return false;
    }

    int16_t raw_ax = (int16_t)((raw[0] << 8) | raw[1]);
    int16_t raw_ay = (int16_t)((raw[2] << 8) | raw[3]);
    int16_t raw_az = (int16_t)((raw[4] << 8) | raw[5]);
    /* raw[6..7] contiene la temperatura interna, saltata */
    int16_t raw_gx = (int16_t)((raw[8] << 8) | raw[9]);
    int16_t raw_gy = (int16_t)((raw[10] << 8) | raw[11]);
    int16_t raw_gz = (int16_t)((raw[12] << 8) | raw[13]);

    data->ax = (float)raw_ax / ACCEL_SENSITIVITY_2G;
    data->ay = (float)raw_ay / ACCEL_SENSITIVITY_2G;
    data->az = (float)raw_az / ACCEL_SENSITIVITY_2G;

    data->gx = (float)raw_gx / GYRO_SENSITIVITY_250;
    data->gy = (float)raw_gy / GYRO_SENSITIVITY_250;
    data->gz = (float)raw_gz / GYRO_SENSITIVITY_250;

    return true;
}

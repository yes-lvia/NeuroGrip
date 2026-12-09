/*
 * imu_driver.h
 *
 *  Created on: Dec 9, 2026
 *      Author: silvi
 */

#ifndef INC_IMU_DRIVER_H_
#define INC_IMU_DRIVER_H_

#include "stm32g4xx_hal.h"
#include <stdbool.h>
#include <stdint.h>

/* Indirizzo I2C MPU-6500 con pin AD0 a GND (0x68 shiftato a sinistra per HAL) */
#define MPU6500_I2C_ADDR        (0x68U << 1)

/* Registri principali MPU-6500 */
#define MPU6500_REG_PWR_MGMT_1  0x6BU
#define MPU6500_REG_GYRO_CFG    0x1BU
#define MPU6500_REG_ACCEL_CFG   0x1CU
#define MPU6500_REG_ACCEL_XOUT  0x3BU
#define MPU6500_REG_WHO_AM_I    0x75U

/* Struttura dati convertiti in unità fisiche */
typedef struct {
    float ax;   // Accelerazione X [g]
    float ay;   // Accelerazione Y [g]
    float az;   // Accelerazione Z [g]
    float gx;   // Velocità angolare X [deg/s]
    float gy;   // Velocità angolare Y [deg/s]
    float gz;   // Velocità angolare Z [deg/s]
} IMU_Data_t;

/* Prototipi */
bool IMU_Init(I2C_HandleTypeDef *hi2c);
bool IMU_ReadAll(I2C_HandleTypeDef *hi2c, IMU_Data_t *data);

#endif /* INC_IMU_DRIVER_H_ */

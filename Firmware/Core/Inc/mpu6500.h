/*
 * mpu6500.h
 *
 *  NeuroGrip - I2C driver of the MPU-6500 IMU (accelerometer + gyroscope).
 *
 *  Configuration written by MPU6500_Init():
 *   - accelerometer full scale +-4 g     (8192 LSB/g)
 *   - gyroscope full scale     +-500 deg/s (65.5 LSB/(deg/s))
 *   - internal low-pass filter at about 41 Hz, below fs/2 = 100 Hz (anti-aliasing)
 */

#ifndef INC_MPU6500_H_
#define INC_MPU6500_H_

#include <stdint.h>
#include "i2c.h"

/* Return codes (same convention as ds1307.h) */
#define MPU6500_OK          0                                   /* Operation completed */
#define MPU6500_ERR_I2C     -1                                  /* No response, timeout or busy bus */
#define MPU6500_ERR_ID      -2                                  /* Unexpected WHO_AM_I */

/* Checks presence and WHO_AM_I, then writes the configuration registers */
int8_t  MPU6500_Init(I2C_HandleTypeDef *hi2c);

/* Reads acceleration [g] and angular velocity [deg/s] of the three axes */
int8_t  MPU6500_ReadAll(float accel_g[3], float gyro_dps[3]);

/* Repeats the sensor initialization (after a fault) */
int8_t  MPU6500_Recover(void);

/* Last WHO_AM_I value read (for debugging) */
uint8_t MPU6500_GetWhoAmI(void);

#endif  /* INC_MPU6500_H_ */

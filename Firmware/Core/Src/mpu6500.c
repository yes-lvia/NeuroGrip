/*
 * mpu6500.c
 *
 *  NeuroGrip - I2C driver of the MPU-6500 IMU.
 *
 *  Sources: MPU-9250 product specification rev. 1.0 provided by the professor (Tables 1 and 2:
 *  sensitivity; par. 7.2: I2C address) and "MPU-6500 Register Map and Descriptions" (registers).
 */

#include "mpu6500.h"                                            /* Module interface */

/* 7-bit address 1101000 (AD0 = GND), shifted by 1 bit for the HAL functions.
 * It is the same as the DS1307 address: for this reason the two devices use different buses (I2C1 and I2C3). */
#define MPU6500_ADDRESS     (0x68 << 1)                         /* 8-bit address for the HAL (0xD0) */

/* Registers */
#define REG_CONFIG          0x1A                                /* Gyroscope low-pass filter */
#define REG_GYRO_CONFIG     0x1B                                /* Gyroscope full scale */
#define REG_ACCEL_CONFIG    0x1C                                /* Accelerometer full scale */
#define REG_ACCEL_CONFIG2   0x1D                                /* Accelerometer low-pass filter */
#define REG_ACCEL_XOUT_H    0x3B                                /* First of the 14 data registers: accelerometer, temperature, gyroscope */
#define REG_PWR_MGMT_1      0x6B                                /* Power and clock */
#define REG_WHO_AM_I        0x75                                /* Device identifier */

#define WHO_AM_I_MPU6500    0x70                                /* Expected value for the MPU-6500 */
#define WHO_AM_I_MPU9250    0x71                                /* The module is sold as MPU-9250 */

#define DATA_SIZE           14                                  /* 6 accelerometer bytes + 2 temperature + 6 gyroscope */
#define ACCEL_LSB_PER_G     8192.0f                             /* Sensitivity at +-4 g */
#define GYRO_LSB_PER_DPS    65.5f                               /* Sensitivity at +-500 deg/s */

#define MAX_RETRY           3                                   /* Detection attempts */
#define TIMEOUT_MS          2                                   /* Below Ts = 5 ms */

static I2C_HandleTypeDef *i2c_imu = NULL;                       /* I2C bus handle */
static uint8_t who_am_i = 0;                                    /* Last identifier read */


/* If the bus is stuck, the HAL waits 25 ms before returning the error (I2C_TIMEOUT_BUSY):
 * checking the BUSY flag avoids this wait. */
static uint8_t bus_busy(void)                                   /* Bus status check */
{
    return (__HAL_I2C_GET_FLAG(i2c_imu, I2C_FLAG_BUSY) == SET) ? 1U : 0U;  /* 1 if the BUSY flag is set */
}

static HAL_StatusTypeDef write_reg(uint8_t reg, uint8_t value)  /* Register write */
{
    /* Sends one byte to the given register */
    return HAL_I2C_Mem_Write(i2c_imu, MPU6500_ADDRESS, reg, I2C_MEMADD_SIZE_8BIT, &value, 1, TIMEOUT_MS);
}


int8_t MPU6500_Init(I2C_HandleTypeDef *hi2c)                    /* IMU initialization */
{
    i2c_imu = hi2c;                                             /* Stores the handle */

    /* 1. Device presence */
    /* Busy bus or missing device */
    if (bus_busy() || (HAL_I2C_IsDeviceReady(i2c_imu, MPU6500_ADDRESS, MAX_RETRY, TIMEOUT_MS) != HAL_OK))
        return MPU6500_ERR_I2C;                                 /* Communication error */

    /* 2. Identification */
    /* Reads the WHO_AM_I register */
    if (HAL_I2C_Mem_Read(i2c_imu, MPU6500_ADDRESS, REG_WHO_AM_I, I2C_MEMADD_SIZE_8BIT,
                         &who_am_i, 1, TIMEOUT_MS) != HAL_OK)   /* 1 byte, 2 ms timeout */
        return MPU6500_ERR_I2C;                                 /* Communication error */
    if ((who_am_i != WHO_AM_I_MPU6500) && (who_am_i != WHO_AM_I_MPU9250))  /* Unexpected identifier */
        return MPU6500_ERR_ID;                                  /* Unrecognized device */

    /* 3. Configuration */
    if ((write_reg(REG_PWR_MGMT_1,    0x01) != HAL_OK) ||       /* Exit from sleep, clock from the PLL */
        (write_reg(REG_CONFIG,        0x03) != HAL_OK) ||       /* Gyroscope low-pass at 41 Hz */
        (write_reg(REG_GYRO_CONFIG,   0x08) != HAL_OK) ||       /* +-500 deg/s */
        (write_reg(REG_ACCEL_CONFIG,  0x08) != HAL_OK) ||       /* +-4 g */
        (write_reg(REG_ACCEL_CONFIG2, 0x03) != HAL_OK))         /* Accelerometer low-pass at about 41 Hz */
        return MPU6500_ERR_I2C;                                 /* Register write failed */

    return MPU6500_OK;                                          /* Initialization completed */
}

int8_t MPU6500_ReadAll(float accel_g[3], float gyro_dps[3])     /* Reads the 6 axes */
{
    uint8_t data[DATA_SIZE];                                    /* Bytes received from the sensor */
    int16_t raw_ax, raw_ay, raw_az, raw_gx, raw_gy, raw_gz;     /* Signed 16-bit raw values */

    /* Burst read: all the axes belong to the same instant */
    /* Reads starting from ACCEL_XOUT_H */
    if (bus_busy() || (HAL_I2C_Mem_Read(i2c_imu, MPU6500_ADDRESS, REG_ACCEL_XOUT_H, I2C_MEMADD_SIZE_8BIT,
                                        data, DATA_SIZE, TIMEOUT_MS) != HAL_OK))  /* 14 bytes, 2 ms timeout */
        return MPU6500_ERR_I2C;                                 /* Communication error */

    /* Each axis uses 2 bytes, most significant first: concatenation with shift and OR */
    raw_ax = (int16_t)((data[0]  << 8) | data[1]);              /* X acceleration */
    raw_ay = (int16_t)((data[2]  << 8) | data[3]);              /* Y acceleration */
    raw_az = (int16_t)((data[4]  << 8) | data[5]);              /* Z acceleration */
    /* data[6] and data[7]: temperature, not used */
    raw_gx = (int16_t)((data[8]  << 8) | data[9]);              /* X angular velocity */
    raw_gy = (int16_t)((data[10] << 8) | data[11]);             /* Y angular velocity */
    raw_gz = (int16_t)((data[12] << 8) | data[13]);             /* Z angular velocity */

    /* Conversion to physical units */
    accel_g[0]  = raw_ax / ACCEL_LSB_PER_G;                     /* X acceleration [g] */
    accel_g[1]  = raw_ay / ACCEL_LSB_PER_G;                     /* Y acceleration [g] */
    accel_g[2]  = raw_az / ACCEL_LSB_PER_G;                     /* Z acceleration [g] */
    gyro_dps[0] = raw_gx / GYRO_LSB_PER_DPS;                    /* X angular velocity [deg/s] */
    gyro_dps[1] = raw_gy / GYRO_LSB_PER_DPS;                    /* Y angular velocity [deg/s] */
    gyro_dps[2] = raw_gz / GYRO_LSB_PER_DPS;                    /* Z angular velocity [deg/s] */

    return MPU6500_OK;                                          /* Reading completed */
}

int8_t MPU6500_Recover(void)                                    /* Recovery after a fault */
{
    HAL_I2C_DeInit(i2c_imu);                                    /* Disables the I2C peripheral */
    if (HAL_I2C_Init(i2c_imu) != HAL_OK)                        /* Enables the I2C peripheral again */
        return MPU6500_ERR_I2C;                                 /* Recovery failed */

    /* After a power loss the IMU is back in sleep mode: it must be reconfigured */
    return MPU6500_Init(i2c_imu);                               /* Reconfigures the sensor */
}

uint8_t MPU6500_GetWhoAmI(void)                                 /* Identifier getter */
{
    return who_am_i;                                            /* Returns the last WHO_AM_I */
}

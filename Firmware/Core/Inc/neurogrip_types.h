/*
 * neurogrip_types.h
 *
 *  NeuroGrip - constants, fault codes and data packet shared among the modules.
 */

#ifndef INC_NEUROGRIP_TYPES_H_                                  /* Multiple inclusion guard */
#define INC_NEUROGRIP_TYPES_H_                                  /* Marks the file as already included */

#include <stdint.h>                                             /* Fixed-width integer types */

/* Time base: fs = 170 MHz / ((1699 + 1) * (499 + 1)) = 200 Hz (TIM6) */
#define NG_FS_HZ            200U                                /* Sampling frequency [Hz] */
#define NG_TS_MS            5U                                  /* Sampling period Ts = 1/fs [ms] */

/* Fault codes. Each fault uses one bit: several faults can be active at the same time. */
#define FAULT_NONE          0x0000U                             /* No active fault */
#define FAULT_FSR_OPEN      0x0001U                             /* FSR disconnected (almost zero reading during the pinch) */
#define FAULT_FSR_SHORT     0x0002U                             /* FSR short circuit (full-scale reading) */
#define FAULT_IMU_I2C       0x0004U                             /* MPU-6500 not responding on the I2C bus */
#define FAULT_IMU_ID        0x0008U                             /* WHO_AM_I different from the expected value */
#define FAULT_RTC           0x0100U                             /* DS1307 missing or time not set */

#define FAULT_MASK_FSR      (FAULT_FSR_OPEN | FAULT_FSR_SHORT)  /* All FSR faults */
#define FAULT_MASK_IMU      (FAULT_IMU_I2C | FAULT_IMU_ID)      /* All IMU faults */

/* Sensor data referring to the same sampling instant (TIM6 update event) */
typedef struct                                                  /* Data packet of one sample */
{
    uint32_t sample_index;                                      /* Progressive sample number (skips if a sample is lost) */
    uint32_t timestamp_ms;                                      /* HAL_GetTick() at the end of the ADC conversion [ms] */
    uint16_t fsr_raw;                                           /* 12-bit ADC output (0..4095) */
    float    fsr_voltage;                                       /* Voltage divider output [V] */
    float    fsr_conductance;                                   /* FSR conductance [uS], force index */
    float    accel_g[3];                                        /* X, Y, Z acceleration [g] */
    float    gyro_dps[3];                                       /* X, Y, Z angular velocity [deg/s] */
    uint16_t fault_flags;                                       /* Faults affecting this sample */
} SensorPacket_t;

#endif                                                          /* INC_NEUROGRIP_TYPES_H_ */

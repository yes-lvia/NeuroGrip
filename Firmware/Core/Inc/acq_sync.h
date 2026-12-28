/*
 * acq_sync.h
 *
 *  NeuroGrip - synchronous acquisition of FSR and IMU at 200 Hz and fault checks.
 *
 *  Scheme (based on the course example ADC_InternalTemp_IT_2), every Ts = 5 ms:
 *   1. TIM6 update event -> TRGO starts the ADC1 conversion in hardware (no timer ISR);
 *   2. after about 12 us (260 cycles at 21.25 MHz) the conversion ends: the ADC callback
 *      saves the value and sets data_ready;
 *   3. in main, AcqSync_Process() sees data_ready, reads the IMU over I2C and builds the packet.
 */

#ifndef INC_ACQ_SYNC_H_
#define INC_ACQ_SYNC_H_

#include <stdint.h>
#include "neurogrip_types.h"
#include "adc.h"
#include "tim.h"
#include "i2c.h"

/* Starts IMU, ADC1 and TIM6. HAL_ERROR only if ADC1 or TIM6 do not start:
 * sensor faults are reported by AcqSync_GetActiveFaults(). */
HAL_StatusTypeDef AcqSync_Init(ADC_HandleTypeDef *hadc, TIM_HandleTypeDef *htim, I2C_HandleTypeDef *hi2c);

/* To be called in while(1). Returns 1 if a new packet was produced (every 5 ms). */
uint8_t  AcqSync_Process(SensorPacket_t *pkt);

/* Currently active faults (FAULT_...) */
uint16_t AcqSync_GetActiveFaults(void);

/* 1 = the patient must squeeze: a zero FSR reading means a disconnected sensor.
 * 0 = a zero reading is normal (finger not in contact). */
void     AcqSync_SetFsrContactExpected(uint8_t enable);

/* To be called in HAL_ADC_ConvCpltCallback() */
void     AcqSync_AdcConvCpltCallback(ADC_HandleTypeDef *hadc);

#endif  /* INC_ACQ_SYNC_H_ */

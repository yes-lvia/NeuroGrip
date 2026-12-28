/*
 * dsp_filters.h
 *
 *  NeuroGrip - IIR filter coefficients (CMSIS-DSP) and peak detection.
 */

#ifndef INC_DSP_FILTERS_H_                                      /* Multiple inclusion guard */
#define INC_DSP_FILTERS_H_                                      /* Marks the file as already included */

#include <stdint.h>                                             /* Fixed-width integer types */
#include "main.h"                                               /* HAL_StatusTypeDef */
#include "arm_math.h"                                           /* CMSIS-DSP library */

#define IIR_NUM_STAGES      1U                                  /* Biquad sections (order 2) */
#define IIR_INPUT_SIZE      1U                                  /* One sample at a time */

/* Butterworth filters designed for fs = 200 Hz: recompute them if fs changes */
extern const float32_t COEFF_FSR_LP[5U * IIR_NUM_STAGES];       /* Force:         low-pass 15 Hz */
extern const float32_t COEFF_FSR_BP[5U * IIR_NUM_STAGES];       /* Force:         band-pass 4-8 Hz */
extern const float32_t COEFF_ACC_BP[5U * IIR_NUM_STAGES];       /* Acceleration:  band-pass 4-6 Hz */
extern const float32_t COEFF_GYRO_BP[5U * IIR_NUM_STAGES];      /* Gyroscope:     band-pass 0.5-10 Hz */

/* Position (index) of the peaks of buffer above the relative threshold th_frac (0..1) */
/* Signal, length and relative threshold */
HAL_StatusTypeDef find_peaks(const float32_t *buffer, uint16_t length, float32_t th_frac,
                             /* Peak indices, maximum allowed, number found */
                             uint16_t *peaks, uint16_t max_peaks, uint16_t *num_peaks);

#endif                                                          /* INC_DSP_FILTERS_H_ */

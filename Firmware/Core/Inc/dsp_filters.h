/*
 * dsp_filters.h
 *
 *  NeuroGrip - Fase 3
 *  Coefficienti dei filtri IIR (CMSIS-DSP) e ricerca dei picchi.
 */

#ifndef INC_DSP_FILTERS_H_
#define INC_DSP_FILTERS_H_

#include <stdint.h>
#include "arm_math.h"

#define IIR_NUM_STAGES      1U
#define IIR_INPUT_SIZE      1U

/* Coefficienti Butterworth pre-calcolati per fs = 200 Hz (trasformazione bilineare con pre-warping) */
extern const float32_t COEFF_FSR_LP_15HZ[5U * IIR_NUM_STAGES];     /* passa-basso  fc = 15 Hz            */
extern const float32_t COEFF_FSR_BP_4_8HZ[5U * IIR_NUM_STAGES];    /* passa-banda  4-8 Hz (-3 dB)        */
extern const float32_t COEFF_ACC_BP_4_6HZ[5U * IIR_NUM_STAGES];    /* passa-banda  4-6 Hz (-3 dB)        */
extern const float32_t COEFF_GYRO_LP_10HZ[5U * IIR_NUM_STAGES];    /* passa-basso  fc = 10 Hz            */

void find_peaks(const float32_t *buffer, uint16_t length, float32_t th_frac, uint16_t min_dist,
                uint16_t *peaks, uint16_t max_peaks, uint16_t *num_peaks);

#endif /* INC_DSP_FILTERS_H_ */

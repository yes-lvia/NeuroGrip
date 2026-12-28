/*
 * dsp_filters.c
 *
 *  NeuroGrip - IIR filter coefficients and peak detection.
 *
 *  Coefficients computed with scipy.signal.butter (tools/filters_neurogrip.py), fs = 200 Hz.
 *  CMSIS-DSP order: {b0, b1, b2, a1, a2}, with a0 omitted and the signs of a1 and a2 inverted.
 */

#include "dsp_filters.h"

/* butter(2, 15, 'low') */
const float32_t COEFF_FSR_LP[5U * IIR_NUM_STAGES] =
{
    4.1253537242e-02f, 8.2507074483e-02f, 4.1253537242e-02f, 1.3489677453e+00f, -5.1398189422e-01f
};

/* butter(1, [4, 8], 'band') */
const float32_t COEFF_FSR_BP[5U * IIR_NUM_STAGES] =
{
    5.9190703818e-02f, 0.0f, -5.9190703818e-02f, 1.8519443431e+00f, -8.8161859236e-01f
};

/* butter(1, [4, 6], 'band'): also removes gravity (0 Hz component) */
const float32_t COEFF_ACC_BP[5U * IIR_NUM_STAGES] =
{
    3.0468747091e-02f, 0.0f, -3.0468747091e-02f, 1.9161349256e+00f, -9.3906250582e-01f
};

/* butter(1, [0.5, 10], 'band'): also removes the gyroscope offset (0 Hz component) */
const float32_t COEFF_GYRO_BP[5U * IIR_NUM_STAGES] =
{
    1.3069426966e-01f, 0.0f, -1.3069426966e-01f, 1.7342912598e+00f, -7.3861146068e-01f
};


/* Peak detection presented in the course (local maximum above a relative threshold) with one addition:
 * until the signal goes back below the threshold it is still the same pulse, so only the
 * highest peak is kept. In this way a long contact is counted only once. */
HAL_StatusTypeDef find_peaks(const float32_t *buffer, uint16_t length, float32_t th_frac,
                             uint16_t *peaks, uint16_t max_peaks, uint16_t *num_peaks)
{
    float32_t max_value, min_value, th;
    uint32_t  max_index, min_index;                             /* Positions of maximum and minimum (not used) */
    uint16_t  count = 0;
    uint8_t   new_pulse = 1;                                    /* 1 = waiting for a new pulse */

    *num_peaks = 0;
    if (length < 3U)                                            /* At least 3 samples are needed */
        return HAL_ERROR;

    arm_max_f32(buffer, length, &max_value, &max_index);
    arm_min_f32(buffer, length, &min_value, &min_index);
    th = th_frac * (max_value - min_value) + min_value;         /* Absolute threshold */

    for (uint16_t i = 1; i < length - 1U; i++)                  /* Excludes the first and the last sample */
    {
        if (buffer[i] <= th)
        {
            new_pulse = 1;                                      /* Previous pulse finished */
        }
        else if ((buffer[i] > buffer[i - 1U]) && (buffer[i] > buffer[i + 1U]))
        {
            if (new_pulse)                                      /* First peak of the pulse */
            {
                if (count >= max_peaks)                         /* Peak array full */
                    break;
                peaks[count++] = i;
                new_pulse = 0;
            }
            else if (buffer[i] > buffer[peaks[count - 1U]])     /* Higher peak in the same pulse */
            {
                peaks[count - 1U] = i;
            }
        }
    }

    *num_peaks = count;
    return HAL_OK;
}

/*
 * dsp_filters.c
 *
 *  NeuroGrip - Fase 3
 *  Coefficienti dei filtri IIR e ricerca dei picchi.
 *
 *  Coefficienti ottenuti con scipy.signal.butter (fs = 200 Hz), normalizzati con a0 = 1:
 *   - passa-basso:  butter(N = 2, fc, 'low')          -> biquad con zeri doppi in z = -1
 *   - passa-banda:  butter(N = 1, [f1, f2], 'band')   -> biquad con zeri in z = +1 e z = -1
 */

#include "dsp_filters.h"

/* ===========================================================================
 * Coefficienti (fs = 200 Hz)
 * ========================================================================= */

/* LP 15 Hz:  H(z) = K (1 + z^-1)^2 / (1 + a1 z^-1 + a2 z^-2),  guadagno in continua = 1 */
const float32_t COEFF_FSR_LP_15HZ[5U * IIR_NUM_STAGES] =
{
    4.1253537242e-02f, 8.2507074483e-02f, 4.1253537242e-02f, 1.3489677453e+00f, -5.1398189422e-01f
};

/* BP 4-8 Hz: H(z) = K (1 - z^-2) / (1 + a1 z^-1 + a2 z^-2),  guadagno 1 a f0 = 5.66 Hz */
const float32_t COEFF_FSR_BP_4_8HZ[5U * IIR_NUM_STAGES] =
{
    5.9190703818e-02f, 0.0f, -5.9190703818e-02f, 1.8519443431e+00f, -8.8161859236e-01f
};

/* BP 4-6 Hz: H(z) = K (1 - z^-2) / (1 + a1 z^-1 + a2 z^-2),  guadagno 1 a f0 = 4.90 Hz */
const float32_t COEFF_ACC_BP_4_6HZ[5U * IIR_NUM_STAGES] =
{
    3.0468747091e-02f, 0.0f, -3.0468747091e-02f, 1.9161349256e+00f, -9.3906250582e-01f
};

/* LP 10 Hz:  H(z) = K (1 + z^-1)^2 / (1 + a1 z^-1 + a2 z^-2),  guadagno in continua = 1 */
const float32_t COEFF_GYRO_LP_10HZ[5U * IIR_NUM_STAGES] =
{
    2.0083365564e-02f, 4.0166731128e-02f, 2.0083365564e-02f, 1.5610180758e+00f, -6.4135153806e-01f
};


void find_peaks(const float32_t *buffer, uint16_t length, float32_t th_frac, uint16_t min_dist,
                uint16_t *peaks, uint16_t max_peaks, uint16_t *num_peaks)
{
    float32_t max_value, min_value, th;
    uint32_t  max_index, min_index;
    uint16_t  count = 0;
    uint8_t   below = 1;

    *num_peaks = 0;
    if (length < 3U)
        return;

    arm_max_f32((float32_t *)buffer, length, &max_value, &max_index);
    arm_min_f32((float32_t *)buffer, length, &min_value, &min_index);
    th = th_frac * (max_value - min_value) + min_value;

    for (uint16_t i = 1; i < length - 1U; i++)
    {
        if (buffer[i] <= th)
        {
            below = 1;
        }
        else if ((buffer[i] > buffer[i - 1U]) && (buffer[i] >= buffer[i + 1U]))
        {
            if (below && ((count == 0U) || ((i - peaks[count - 1U]) >= min_dist)))
            {
                if (count >= max_peaks)
                    break;
                peaks[count++] = i;
                below = 0;
            }
            else if (!below && (buffer[i] > buffer[peaks[count - 1U]]))
            {
                peaks[count - 1U] = i;
            }
        }
    }
    *num_peaks = count;
}

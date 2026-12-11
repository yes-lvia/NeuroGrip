/*
 * dsp_filters.c
 *
 *  NeuroGrip - Fase 3
 *  Implementazione dei blocchi DSP elementari.
 *
 *  Coefficienti ottenuti con scipy.signal.butter (fs = 200 Hz), normalizzati con a0 = 1:
 *   - passa-basso:  butter(N = 2, fc, 'low')          -> biquad con zeri doppi in z = -1
 *   - passa-banda:  butter(N = 1, [f1, f2], 'band')   -> biquad con zeri in z = +1 e z = -1
 *  Lo script di progetto e' in tools/design_filters.py.
 */

#include <math.h>
#include <stddef.h>
#include "dsp_filters.h"

/* ===========================================================================
 * Coefficienti (fs = 200 Hz)
 * ========================================================================= */

/* LP 15 Hz:  H(z) = K (1 + z^-1)^2 / (1 + a1 z^-1 + a2 z^-2),  guadagno in continua = 1 */
const BiquadCoeffs_t BQ_FSR_LP_15HZ =
{
    .b0 =  4.1253537242e-02f, .b1 =  8.2507074483e-02f, .b2 =  4.1253537242e-02f,
    .a1 = -1.3489677453e+00f, .a2 =  5.1398189422e-01f
};

/* BP 4-8 Hz: H(z) = K (1 - z^-2) / (1 + a1 z^-1 + a2 z^-2),  guadagno 1 a f0 = 5.66 Hz */
const BiquadCoeffs_t BQ_FSR_BP_4_8HZ =
{
    .b0 =  5.9190703818e-02f, .b1 =  0.0f,              .b2 = -5.9190703818e-02f,
    .a1 = -1.8519443431e+00f, .a2 =  8.8161859236e-01f
};

/* BP 4-6 Hz: H(z) = K (1 - z^-2) / (1 + a1 z^-1 + a2 z^-2),  guadagno 1 a f0 = 4.90 Hz */
const BiquadCoeffs_t BQ_ACC_BP_4_6HZ =
{
    .b0 =  3.0468747091e-02f, .b1 =  0.0f,              .b2 = -3.0468747091e-02f,
    .a1 = -1.9161349256e+00f, .a2 =  9.3906250582e-01f
};

/* LP 10 Hz:  H(z) = K (1 + z^-1)^2 / (1 + a1 z^-1 + a2 z^-2),  guadagno in continua = 1 */
const BiquadCoeffs_t BQ_GYRO_LP_10HZ =
{
    .b0 =  2.0083365564e-02f, .b1 =  4.0166731128e-02f, .b2 =  2.0083365564e-02f,
    .a1 = -1.5610180758e+00f, .a2 =  6.4135153806e-01f
};


/* ===========================================================================
 * Biquad DF-II T
 * ========================================================================= */

void Biquad_Init(Biquad_t *f, const BiquadCoeffs_t *c)
{
    f->c  = *c;
    f->z1 = 0.0f;
    f->z2 = 0.0f;
    f->y  = 0.0f;
}

float Biquad_Process(Biquad_t *f, float x)
{
    float y = f->c.b0 * x + f->z1;

    f->z1 = f->c.b1 * x - f->c.a1 * y + f->z2;
    f->z2 = f->c.b2 * x - f->c.a2 * y;
    f->y  = y;

    return y;
}

float Biquad_Hold(const Biquad_t *f)
{
    return f->y;
}


/* ===========================================================================
 * RMS
 * ========================================================================= */

void Rms_Reset(RmsAcc_t *r)
{
    r->sum_sq = 0.0f;
    r->n = 0;
}

void Rms_Add(RmsAcc_t *r, float x)
{
    r->sum_sq += x * x;
    r->n++;
}

float Rms_Get(const RmsAcc_t *r)
{
    if (r->n == 0U)
        return 0.0f;
    return sqrtf(r->sum_sq / (float)r->n);
}


/* ===========================================================================
 * Attraversamenti dello zero
 * ========================================================================= */

void ZC_Reset(ZeroCross_t *zc)
{
    zc->sign      = 0;
    zc->crossings = 0;
}

void ZC_Update(ZeroCross_t *zc, float x)
{
    int8_t s = (x >= 0.0f) ? 1 : -1;

    if ((zc->sign != 0) && (s != zc->sign))
        zc->crossings++;
    zc->sign = s;
}


/* ===========================================================================
 * Picchi con soglia relativa
 * ========================================================================= */

float Peaks_RelThreshold(const float *x, uint32_t n, float rel_th, float *range)
{
    float mx = x[0], mn = x[0];

    for (uint32_t i = 1; i < n; i++)
    {
        if (x[i] > mx) mx = x[i];
        if (x[i] < mn) mn = x[i];
    }
    if (range != NULL)
        *range = mx - mn;
    return rel_th * (mx - mn) + mn;
}

uint16_t Peaks_Find(const float *x, uint32_t n, float th, uint32_t min_dist,
                    uint32_t *idx, uint16_t max_peaks)
{
    uint16_t count = 0;

    for (uint32_t i = 1; (i + 1U) < n; i++)
    {
        if ((x[i] > x[i - 1U]) && (x[i] > x[i + 1U]) && (x[i] > th))
        {
            if ((count > 0U) && ((i - idx[count - 1U]) < min_dist))
            {
                /* stesso evento del picco precedente: si tiene il maggiore */
                if (x[i] > x[idx[count - 1U]])
                    idx[count - 1U] = i;
            }
            else if (count < max_peaks)
            {
                idx[count++] = i;
            }
        }
    }
    return count;
}

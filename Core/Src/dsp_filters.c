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

void Biquad_Init(Biquad_t *f, const BiquadCoeffs_t *c, float x0)
{
    float g;

    f->c = *c;

    /* Guadagno in continua H(1) = (b0 + b1 + b2) / (1 + a1 + a2) */
    g = (c->b0 + c->b1 + c->b2) / (1.0f + c->a1 + c->a2);

    /* Stato di regime per ingresso costante x0 (si ottiene imponendo y[n] = g*x0 nelle equazioni DF-II T) */
    f->y  = g * x0;
    f->z2 = c->b2 * x0 - c->a2 * f->y;
    f->z1 = c->b1 * x0 - c->a1 * f->y + f->z2;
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

void ZC_Reset(ZeroCross_t *zc, float deadband)
{
    zc->deadband  = deadband;
    zc->sign      = 0;
    zc->crossings = 0;
}

void ZC_Update(ZeroCross_t *zc, float x)
{
    int8_t s;

    if (x > zc->deadband)
        s = 1;
    else if (x < -zc->deadband)
        s = -1;
    else
        return;                         /* dentro la banda morta: nessuna decisione */

    if ((zc->sign != 0) && (s != zc->sign))
        zc->crossings++;
    zc->sign = s;
}


/* ===========================================================================
 * Rilevatore di picchi con isteresi e tempo refrattario
 * ========================================================================= */

void PeakDet_Init(PeakDet_t *p, float th_high, float th_low, uint32_t refractory_samples)
{
    p->th_high       = th_high;
    p->th_low        = th_low;
    p->refractory    = refractory_samples;
    p->active        = 0;
    p->has_last      = 0;
    p->cur_max       = 0.0f;
    p->cur_max_idx   = 0;
    p->last_peak_idx = 0;
}

uint8_t PeakDet_Update(PeakDet_t *p, float x, uint32_t idx, float *peak_val, uint32_t *peak_idx)
{
    if (!p->active)
    {
        /* Inizio di un nuovo picco: soglia alta superata e tempo refrattario trascorso */
        if (x > p->th_high)
        {
            if (p->has_last && ((idx - p->last_peak_idx) < p->refractory))
                return 0;

            p->active      = 1;
            p->cur_max     = x;
            p->cur_max_idx = idx;
        }
        return 0;
    }

    /* Picco in corso */
    if (x > p->cur_max)
    {
        p->cur_max     = x;
        p->cur_max_idx = idx;
    }

    if (x < p->th_low)
    {
        /* Discesa sotto la soglia bassa: picco confermato */
        p->active        = 0;
        p->has_last      = 1;
        p->last_peak_idx = p->cur_max_idx;
        *peak_val        = p->cur_max;
        *peak_idx        = p->cur_max_idx;
        return 1;
    }

    return 0;
}

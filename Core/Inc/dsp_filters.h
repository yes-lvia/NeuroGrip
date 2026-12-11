/*
 * dsp_filters.h
 *
 *  NeuroGrip - Fase 3
 *  Blocchi DSP elementari in virgola mobile a singola precisione (float, FPU del Cortex-M4):
 *   - filtro IIR biquad del 2 ordine in forma diretta II trasposta (DF-II T)
 *   - accumulatore RMS
 *   - contatore di attraversamenti dello zero
 *   - ricerca dei picchi con soglia relativa (teoria, p. 300-301)
 *
 *  Il modulo non dipende dalla HAL: puo' essere compilato e verificato anche su PC.
 */

#ifndef INC_DSP_FILTERS_H_
#define INC_DSP_FILTERS_H_

#include <stdint.h>

/* ---------------------------------------------------------------------------
 * Biquad
 *            b0 + b1 z^-1 + b2 z^-2
 *   H(z) = --------------------------      (a0 normalizzato a 1)
 *            1  + a1 z^-1 + a2 z^-2
 *
 *   DF-II T:  y[n]  = b0 x[n] + z1
 *             z1    = b1 x[n] - a1 y[n] + z2
 *             z2    = b2 x[n] - a2 y[n]
 * ------------------------------------------------------------------------- */
typedef struct
{
    float b0, b1, b2;
    float a1, a2;
} BiquadCoeffs_t;

typedef struct
{
    BiquadCoeffs_t c;
    float z1, z2;       /* linea di ritardo (stato interno) */
    float y;            /* ultima uscita calcolata          */
} Biquad_t;

/* Coefficienti Butterworth pre-calcolati per fs = 200 Hz (trasformazione bilineare con pre-warping) */
extern const BiquadCoeffs_t BQ_FSR_LP_15HZ;     /* passa-basso  fc = 15 Hz            */
extern const BiquadCoeffs_t BQ_FSR_BP_4_8HZ;    /* passa-banda  4-8 Hz (-3 dB)        */
extern const BiquadCoeffs_t BQ_ACC_BP_4_6HZ;    /* passa-banda  4-6 Hz (-3 dB)        */
extern const BiquadCoeffs_t BQ_GYRO_LP_10HZ;    /* passa-basso  fc = 10 Hz            */

/* Inizializza il filtro con la linea di ritardo a zero (come arm_biquad_cascade_df2T_init_f32). */
void  Biquad_Init(Biquad_t *f, const BiquadCoeffs_t *c);

/* Elabora un campione e aggiorna la linea di ritardo. */
float Biquad_Process(Biquad_t *f, float x);

/* Restituisce l'ultima uscita senza modificare lo stato (usata per i campioni con fault). */
float Biquad_Hold(const Biquad_t *f);


/* ---------------------------------------------------------------------------
 * Accumulatore RMS:  RMS = sqrt( (1/N) * sum(x^2) )
 * ------------------------------------------------------------------------- */
typedef struct
{
    float    sum_sq;
    uint32_t n;
} RmsAcc_t;

void  Rms_Reset(RmsAcc_t *r);
void  Rms_Add(RmsAcc_t *r, float x);
float Rms_Get(const RmsAcc_t *r);


/* ---------------------------------------------------------------------------
 * Attraversamenti dello zero: si conta ogni cambio di segno del segnale (gia' centrato
 * sullo zero dal filtro passa-banda).
 *   frequenza dominante = attraversamenti / (2 * durata)
 * ------------------------------------------------------------------------- */
typedef struct
{
    int8_t   sign;          /* -1, +1, 0 = non ancora definito */
    uint32_t crossings;
} ZeroCross_t;

void ZC_Reset(ZeroCross_t *zc);
void ZC_Update(ZeroCross_t *zc, float x);

/* ---------------------------------------------------------------------------
 * Ricerca dei picchi in un segmento gia' acquisito (teoria, p. 300-301):
 *  - un campione e' un picco se e' maggiore del precedente e del successivo
 *    e supera la soglia th;
 *  - la soglia e' relativa: th = TH * (max - min) + min, calcolata sul segmento
 *    (funzione Peaks_RelThreshold);
 *  - due picchi piu' vicini di min_dist campioni appartengono allo stesso evento:
 *    si conserva il maggiore.
 * Restituisce il numero di picchi trovati; le posizioni sono scritte in idx[].
 * ------------------------------------------------------------------------- */
float    Peaks_RelThreshold(const float *x, uint32_t n, float rel_th, float *range);
uint16_t Peaks_Find(const float *x, uint32_t n, float th, uint32_t min_dist,
                    uint32_t *idx, uint16_t max_peaks);

#endif /* INC_DSP_FILTERS_H_ */

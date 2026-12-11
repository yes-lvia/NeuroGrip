/*
 * dsp_filters.h
 *
 *  NeuroGrip - Fase 3
 *  Blocchi DSP elementari in virgola mobile a singola precisione (float, FPU del Cortex-M4):
 *   - filtro IIR biquad del 2 ordine in forma diretta II trasposta (DF-II T)
 *   - accumulatore RMS
 *   - contatore di attraversamenti dello zero con banda morta
 *   - rilevatore di picchi con isteresi e tempo refrattario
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

/* Inizializza il filtro con lo stato di regime corrispondente a un ingresso costante x0:
 * evita il transitorio iniziale (es. gradino di 1 g sul modulo dell'accelerazione). */
void  Biquad_Init(Biquad_t *f, const BiquadCoeffs_t *c, float x0);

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
 * Attraversamenti dello zero con banda morta: un cambio di segno e' contato solo quando
 * il segnale passa da x < -deadband a x > +deadband (o viceversa). Il rumore di ampiezza
 * inferiore alla banda morta non genera attraversamenti.
 *   frequenza dominante = attraversamenti / (2 * durata)
 * ------------------------------------------------------------------------- */
typedef struct
{
    float    deadband;
    int8_t   sign;          /* -1, +1, 0 = non ancora definito */
    uint32_t crossings;
} ZeroCross_t;

void ZC_Reset(ZeroCross_t *zc, float deadband);
void ZC_Update(ZeroCross_t *zc, float x);


/* ---------------------------------------------------------------------------
 * Rilevatore di picchi con isteresi
 *  - un picco inizia quando x supera th_high
 *  - il massimo viene aggiornato finche' x resta sopra th_low
 *  - il picco e' confermato quando x scende sotto th_low
 *  - un nuovo picco non puo' iniziare prima di refractory campioni dal picco precedente
 * ------------------------------------------------------------------------- */
typedef struct
{
    float    th_high;
    float    th_low;
    uint32_t refractory;        /* [campioni] */
    uint8_t  active;            /* 1 = segnale sopra soglia, picco in corso */
    uint8_t  has_last;          /* 1 = esiste un picco precedente           */
    float    cur_max;
    uint32_t cur_max_idx;
    uint32_t last_peak_idx;
} PeakDet_t;

void    PeakDet_Init(PeakDet_t *p, float th_high, float th_low, uint32_t refractory_samples);

/* Restituisce 1 quando un picco viene confermato; in tal caso scrive valore e indice. */
uint8_t PeakDet_Update(PeakDet_t *p, float x, uint32_t idx, float *peak_val, uint32_t *peak_idx);

#endif /* INC_DSP_FILTERS_H_ */

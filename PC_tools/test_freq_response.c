/*
 * test_freq_response.c
 *
 *  Misura su PC della risposta in frequenza dei biquad implementati in dsp_filters.c.
 *  Per ogni frequenza si applica una sinusoide di ampiezza unitaria campionata a 200 Hz,
 *  si attende l'esaurimento del transitorio e si calcola il guadagno come rapporto tra
 *  il valore RMS dell'uscita e quello dell'ingresso su un numero intero di periodi.
 *
 *  Compilazione:  cc -std=c11 -O2 -I../Inc test_freq_response.c ../Src/dsp_filters.c -lm -o test_freq
 *  Esecuzione:    ./test_freq > risposta_misurata.csv
 */

#include <stdio.h>
#include <math.h>
#include "dsp_filters.h"

#define FS          200.0
#define SETTLE_S    3.0          /* transitorio: costante di tempo massima ~0.16 s (ACC_BP) */
#define N_FREQ      60
#define PI_D        3.14159265358979323846

int main(void)
{
    const BiquadCoeffs_t *coef[4] = { &BQ_FSR_LP_15HZ, &BQ_FSR_BP_4_8HZ, &BQ_ACC_BP_4_6HZ, &BQ_GYRO_LP_10HZ };
    const char *name[4] = { "FSR_LP_15HZ", "FSR_BP_4_8HZ", "ACC_BP_4_6HZ", "GYRO_LP_10HZ" };

    printf("filtro,f_hz,gain_db\n");
    for (int k = 0; k < 4; k++)
    {
        for (int i = 0; i < N_FREQ; i++)
        {
            /* griglia logaritmica tra 0.2 Hz e 95 Hz */
            double f = 0.2 * pow(95.0 / 0.2, (double)i / (N_FREQ - 1));
            double periods = (5.0 * f > 10.0) ? floor(5.0 * f) : 10.0;   /* almeno 5 s o 10 periodi */
            long n_settle = (long)(SETTLE_S * FS);
            long n_meas   = (long)floor(periods / f * FS);
            double sx = 0.0, sy = 0.0;
            Biquad_t bq;

            Biquad_Init(&bq, coef[k], 0.0f);
            for (long n = 0; n < n_settle + n_meas; n++)
            {
                float x = (float)sin(2.0 * PI_D * f * (double)n / FS);
                float y = Biquad_Process(&bq, x);
                if (n >= n_settle)
                {
                    sx += (double)x * x;
                    sy += (double)y * y;
                }
            }
            printf("%s,%.4f,%.3f\n", name[k], f, 10.0 * log10(sy / sx));
        }
    }
    return 0;
}

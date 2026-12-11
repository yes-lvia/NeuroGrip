/*
 * test_dsp_revisione.c
 *
 *  NeuroGrip - verifica su PC del modulo DSP (non fa parte del firmware: la cartella Test_PC
 *  non e' tra le cartelle sorgente del progetto CubeIDE).
 *
 *  Compilazione ed esecuzione (dalla cartella NeuroGrip):
 *    gcc -O2 -ICore/Inc Test_PC/test_dsp_revisione.c Core/Src/neurogrip_dsp.c Core/Src/dsp_filters.c -lm -o test_dsp
 *    ./test_dsp
 *
 *  Segnali sintetici a fs = 200 Hz:
 *   - prova 1: tremore 5 Hz di 0.05 g di picco, parallelo o perpendicolare alla gravita'
 *     (atteso: RMS = 0.05 / sqrt(2) = 0.035 g e 5 Hz in entrambi i casi);
 *   - prova 2: presa a 2 V, rilascio esponenziale (tau = 50 ms) con ritardo variabile dopo
 *     il comando "RILASCIA" (attesa: latenza = ritardo + ~20 ms di ritardo del filtro LP;
 *     tempo 90% -> 10% = tau * ln 9 = 110 ms; risoluzione 5 ms); rilascio anticipato -> non valida;
 *   - prova 3: tapping a 4 Hz con calo di ampiezza del 40%, senza e con calo di frequenza del 30%.
 */

#include <stdio.h>
#include <string.h>
#include <math.h>
#include "neurogrip_dsp.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#define FS 200.0

static uint32_t sample_idx = 0;

/* Parametri dei generatori */
static int    tremor_axis  = 2;         /* 2 = asse Z (parallelo alla gravita'), 0 = asse X */
static double release_delay_s = 0.30;   /* ritardo del rilascio dopo il comando [s] */
static double tap_freq_drop   = 0.0;    /* calo relativo di frequenza nei 15 s */

static void run_test(NG_Test_t t, void (*gen)(double, SensorPacket_t *))
{
    /* 3 s di conto alla rovescia prima della prova: come sul dispositivo, i filtri elaborano
     * gia' i campioni e il transitorio iniziale (gravita' sugli assi) si esaurisce */
    for (uint32_t n = 0; n < 600U; n++)
    {
        SensorPacket_t p;
        memset(&p, 0, sizeof(p));
        p.sample_index = sample_idx++;
        gen(0.0, &p);
        p.fsr_voltage = 0.0f;
        (void)DSP_ProcessPacket(&p);
    }

    DSP_StartTest(HAND_RIGHT, t);
    for (uint32_t n = 0; n < 20000U; n++)
    {
        SensorPacket_t p;
        memset(&p, 0, sizeof(p));
        p.sample_index = sample_idx++;
        p.timestamp_ms = p.sample_index * 5U;
        gen((double)n / FS, &p);
        if (DSP_ProcessPacket(&p) == DSP_DONE)
            break;
    }
}

static void gen_rest(double t, SensorPacket_t *p)
{
    p->fsr_voltage = 0.02f;                 /* mano rilassata */
    p->accel_g[2]  = 1.0f;                  /* gravita' sull'asse Z */
    p->accel_g[tremor_axis] += (float)(0.05 * sin(2.0 * M_PI * 5.0 * t));
}

static void gen_pinch(double t, SensorPacket_t *p)
{
    double v = 0.0;
    double t_rel = DSP_PINCH_RELEASE_MS / 1000.0 + release_delay_s;

    if (t > 2.3)
        v = 2.0 * (1.0 - exp(-(t - 2.3) / 0.08)) + 0.04 * sin(2.0 * M_PI * 6.0 * t);
    if (t > t_rel)
        v = 2.0 * exp(-(t - t_rel) / 0.05);
    p->fsr_voltage = (float)v;
    p->accel_g[2]  = 1.0f;
}

static void gen_tap(double t, SensorPacket_t *p)
{
    double f0    = 4.0;
    double phase = f0 * t - 0.5 * f0 * tap_freq_drop * t * t / 15.0;   /* frequenza in calo lineare */
    double ph    = fmod(phase, 1.0);
    double amp   = 2.0 * (1.0 - 0.4 * t / 15.0);

    p->fsr_voltage = (float)((ph < 0.2) ? amp * sin(M_PI * ph / 0.2) : 0.0);
    p->accel_g[2]  = 1.0f;
    p->gyro_dps[0] = (float)(300.0 * (1.0 - 0.4 * t / 15.0) * sin(2.0 * M_PI * phase));
}

int main(void)
{
    const HandMetrics_t *m = DSP_GetHandMetrics(HAND_RIGHT);

    DSP_Init(NULL);

    for (tremor_axis = 2; tremor_axis >= 0; tremor_axis -= 2)
    {
        run_test(TEST_REST, gen_rest);
        printf("P1 tremore %-28s RMS = %.4f g  f = %.2f Hz  valida = %u\n",
               (tremor_axis == 2) ? "parallelo alla gravita':" : "perpendicolare alla gravita':",
               m->tremor_rms_g, m->tremor_freq_hz, m->rest_valid);
    }

    for (release_delay_s = 0.15; release_delay_s < 0.5; release_delay_s += 0.15)
    {
        run_test(TEST_PINCH, gen_pinch);
        printf("P2 rilascio %3.0f ms dopo il comando: latenza = %5.1f ms  rilascio = %5.1f ms  instab = %.2f %%  valida = %u\n",
               release_delay_s * 1000.0, m->latency_ms, m->release_ms, m->instab_pct, m->pinch_valid);
    }
    release_delay_s = -0.5;
    run_test(TEST_PINCH, gen_pinch);
    printf("P2 rilascio 500 ms prima del comando: valida = %u (attesa 0)\n", m->pinch_valid);

    for (tap_freq_drop = 0.0; tap_freq_drop < 0.31; tap_freq_drop += 0.30)
    {
        run_test(TEST_TAPPING, gen_tap);
        printf("P3 calo freq. %2.0f %%: colpi = %u  f = %.2f Hz  SE amp = %.1f %%  SE vel = %.1f %%  SE freq = %.1f %%  valida = %u\n",
               tap_freq_drop * 100.0, m->tap_count, m->tap_freq_hz, m->se_amp_pct, m->se_vel_pct,
               m->se_freq_pct, m->tap_valid);
    }
    return 0;
}

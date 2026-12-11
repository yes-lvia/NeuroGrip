/*
 * test_dsp_host.c
 *
 *  Verifica su PC della libreria DSP con segnali sintetici di valore noto.
 *  Compilazione:
 *    gcc -std=c11 -O2 -I../Inc test_dsp_host.c ../Src/dsp_filters.c ../Src/neurogrip_dsp.c -lm -o test_dsp
 *  Esecuzione:   ./test_dsp [sim.csv]   (con argomento scrive anche il CSV sintetico)
 */

#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include "neurogrip_dsp.h"
#include "dsp_filters.h"

#define PI 3.14159265358979f

static uint32_t g_index = 0;
static FILE *g_csv = NULL;   /* se non NULL, scrive il CSV come farebbe il firmware */

static float noise(float a)  /* rumore uniforme in [-a, a] */
{
    return a * (2.0f * (float)rand() / (float)RAND_MAX - 1.0f);
}

static void feed(float fsr_v, const float acc[3], const float gyr[3], uint16_t flags)
{
    SensorPacket_t p;
    p.sample_index = g_index;
    p.timestamp_ms = g_index * NG_TS_MS;
    p.fsr_raw      = (uint16_t)(fsr_v / 3.3f * 4096.0f);
    p.fsr_voltage  = fsr_v;
    for (int i = 0; i < 3; i++) { p.accel_g[i] = acc[i]; p.gyro_dps[i] = gyr[i]; }
    p.fault_flags  = flags;
    if (DSP_ProcessPacket(&p) == DSP_RUNNING && g_csv)
    {
        char l[160];
        DSP_FormatCsvLine(l, sizeof l, &p);
        fputs(l, g_csv);
    }
    g_index++;
}

/* ---------- Prova 1: tremore sinusoidale di ampiezza A [g] a f0 [Hz] ---------- */
static void run_rest(NG_Hand_t h, float A, float f0)
{
    DSP_StartTest(h, TEST_REST);
    if (g_csv) { char l[160]; DSP_FormatCsvHeader(l, sizeof l); fputs(l, g_csv); }
    for (uint32_t n = 0; n < DSP_REST_SAMPLES; n++)
    {
        float t = n / 200.0f;
        float acc[3] = { noise(0.001f), noise(0.001f), 1.0f + A * sinf(2 * PI * f0 * t) + noise(0.001f) };
        float gyr[3] = { noise(0.5f), noise(0.5f), noise(0.5f) };
        feed(0.02f + noise(0.005f), acc, gyr, 0);
    }
}

/* ---------- Prova 2: presa a 2 V con oscillazione 6 Hz di ampiezza osc, rilascio lineare in t_rel_ms ---------- */
static void run_pinch(NG_Hand_t h, float osc, float t_rel_ms)
{
    DSP_StartTest(h, TEST_PINCH);
    if (g_csv) { char l[160]; DSP_FormatCsvHeader(l, sizeof l); fputs(l, g_csv); }
    for (uint32_t n = 0; n < DSP_PINCH_SAMPLES; n++)
    {
        float t = n / 200.0f, f;
        if (t < 2.0f)            f = 0.0f;
        else if (t < 2.2f)       f = 2.0f * (t - 2.0f) / 0.2f;
        else if (t < 7.0f)       f = 2.0f + osc * sinf(2 * PI * 6.0f * t);
        else if (t < 7.0f + t_rel_ms / 1000.0f) f = 2.0f * (1.0f - (t - 7.0f) / (t_rel_ms / 1000.0f));
        else                     f = 0.0f;
        float acc[3] = { 0, 0, 1.0f };
        float gyr[3] = { 0, 0, 0 };
        /* 10 campioni con fault FSR durante il mantenimento: non devono alterare i filtri */
        uint16_t flags = (n >= 1000 && n < 1010) ? FAULT_FSR_SHORT : 0;
        feed((flags ? 3.3f : f) + noise(0.002f), acc, gyr, flags);
    }
}

/* ---------- Prova 3: colpi a f_tap Hz, ampiezza da a0 a a0*(1-dec) ---------- */
static void run_tap(NG_Hand_t h, float f_tap, float dec)
{
    const float T = 15.0f, w = 0.10f;   /* durata del contatto 100 ms */
    DSP_StartTest(h, TEST_TAPPING);
    if (g_csv) { char l[160]; DSP_FormatCsvHeader(l, sizeof l); fputs(l, g_csv); }
    for (uint32_t n = 0; n < DSP_TAP_SAMPLES; n++)
    {
        float t = n / 200.0f;
        float scale = 1.0f - dec * t / T;
        float ph = fmodf(t, 1.0f / f_tap);
        float fsr = (ph < w) ? 2.0f * scale * 0.5f * (1.0f - cosf(2 * PI * ph / w)) : 0.0f;
        float acc[3] = { 0, 0, 1.0f };
        float gyr[3] = { 100.0f * scale * sinf(2 * PI * f_tap * t), 0, 0 };
        uint16_t flags = (n >= 1500 && n < 1505) ? FAULT_IMU_I2C : 0;
        if (n == 2000) g_index += 3;    /* 3 campioni persi */
        feed(fsr + noise(0.002f), acc, gyr, flags);
    }
}

/* ---------- Confronto DF-II T float con riferimento in doppia precisione ---------- */
static void check_biquad(const char *name, const BiquadCoeffs_t *c)
{
    Biquad_t f; double x1 = 0, x2 = 0, y1 = 0, y2 = 0, err = 0;
    Biquad_Init(&f, c, 0.0f);
    for (int n = 0; n < 20000; n++)
    {
        double x = sin(0.01 * n) + 0.5 * sin(0.3 * n) + (double)noise(0.3f);
        double y = c->b0 * x + c->b1 * x1 + c->b2 * x2 - c->a1 * y1 - c->a2 * y2;   /* DF-I double */
        float yf = Biquad_Process(&f, (float)x);
        if (fabs(y - yf) > err) err = fabs(y - yf);
        x2 = x1; x1 = x; y2 = y1; y1 = y;
    }
    printf("  %-14s errore massimo float vs double = %.2e\n", name, err);
}

static void print_hand(const char *name, const HandMetrics_t *m)
{
    printf("%s\n", name);
    printf("  P1 valid=%u relaxed=%.2f tremor_rms=%.4f g f=%.2f Hz inv=%u\n",
           m->rest_valid, m->rest_relaxed_frac, m->tremor_rms_g, m->tremor_freq_hz, m->invalid_samples[0]);
    printf("  P2 valid=%u peak=%.3f V instab=%.4f V (%.2f %%) release=%.1f ms inv=%u\n",
           m->pinch_valid, m->pinch_peak_v, m->instab_rms_v, m->instab_pct, m->release_ms, m->invalid_samples[1]);
    printf("  P3 valid=%u taps=%u f=%.3f Hz SEamp=%.1f %% SEvel=%.1f %% inv=%u\n",
           m->tap_valid, m->tap_count, m->tap_freq_hz, m->se_amp_pct, m->se_vel_pct, m->invalid_samples[2]);
    printf("  alert=0x%04X score=%u\n", m->alert_flags, m->score);
}

int main(int argc, char **argv)
{
    DiagnosticReport_t rep;
    char line[160];

    srand(1);
    printf("Verifica filtri:\n");
    check_biquad("FSR_LP_15HZ",  &BQ_FSR_LP_15HZ);
    check_biquad("FSR_BP_4_8HZ", &BQ_FSR_BP_4_8HZ);
    check_biquad("ACC_BP_4_6HZ", &BQ_ACC_BP_4_6HZ);
    check_biquad("GYRO_LP_10HZ", &BQ_GYRO_LP_10HZ);

    if (argc > 1) g_csv = fopen(argv[1], "w");
    DSP_Init(NULL);

    /* Mano destra: tremore 5 Hz 0.05 g, rilascio 250 ms, nessun decremento, 3 Hz */
    run_rest(HAND_RIGHT, 0.05f, 5.0f);
    run_pinch(HAND_RIGHT, 0.05f, 250.0f);
    run_tap(HAND_RIGHT, 3.0f, 0.0f);

    /* Mano sinistra: tremore 0.003 g, rilascio 600 ms, oscillazione maggiore, decremento 50%, 2 Hz */
    run_rest(HAND_LEFT, 0.003f, 5.0f);
    run_pinch(HAND_LEFT, 0.15f, 600.0f);
    run_tap(HAND_LEFT, 2.0f, 0.5f);

    DSP_BuildReport(&rep);
    print_hand("DESTRA",   &rep.hand[HAND_RIGHT]);
    print_hand("SINISTRA", &rep.hand[HAND_LEFT]);
    printf("AI tremor=%.1f instab=%.1f release=%.1f tapf=%.1f dSEamp=%.1f dSEvel=%.1f\n",
           rep.ai_tremor_pct, rep.ai_instab_pct, rep.ai_release_pct, rep.ai_tap_freq_pct,
           rep.diff_se_amp_pp, rep.diff_se_vel_pp);
    printf("alert=0x%04X score=%u more_affected=%d\n", rep.alert_flags, rep.score_global, rep.more_affected);

    DSP_FormatCsvHeader(line, sizeof line); printf("%s", line);
    {
        SensorPacket_t p = {0}; p.sample_index = 123456; p.timestamp_ms = 617280; p.fault_flags = 0x44;
        int n = DSP_FormatCsvLine(line, sizeof line, &p); printf("%s(len=%d)\n", line, n);
    }
    if (g_csv) fclose(g_csv);
    return 0;
}

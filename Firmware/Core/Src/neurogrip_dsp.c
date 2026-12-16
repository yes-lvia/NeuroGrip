/*
 * neurogrip_dsp.c
 *
 *  NeuroGrip - Fase 3
 *  Macchina di elaborazione delle 3 prove, biomarcatori, confronto DX/SX, alert e score.
 */

#include <math.h>
#include <stdio.h>
#include <string.h>
#include "neurogrip_dsp.h"
#include "dsp_filters.h"

/* ===========================================================================
 * Configurazione di default
 * Valori iniziali da tarare sperimentalmente (non derivano da studi clinici di validazione).
 * ========================================================================= */

/* Prova 1 */
#define REST_FSR_MAX_US         4.8f
#define REST_MIN_RELAXED_FRAC   0.90f
#define TREMOR_RMS_ALERT_G      0.010f
#define TREMOR_F_MIN_HZ         3.5f
#define TREMOR_F_MAX_HZ         7.5f
#define TREMOR_PEAK_TH          0.5f
#define TREMOR_MIN_DIST_MS      80U

/* Prova 2 */
#define PINCH_MIN_PEAK_US       17.9f
#define PINCH_HOLD_SKIP_MS      500U
#define PINCH_MIN_HOLD_MS       1000U
#define RELEASE_ALERT_MS        300.0f
#define INSTAB_ALERT_PCT        5.0f

/* Prova 3 */
#define TAP_MIN_PEAK_US         4.8f
#define TAP_PEAK_TH             0.20f
#define TAP_MIN_DIST_MS         120U
#define TAP_GYRO_MIN_DPS        5.0f
#define TAP_DECREMENT_ALERT_PCT 20.0f
#define TAP_FREQ_ALERT_HZ       2.5f

/* Bilaterale e qualita' */
#define ASYM_ALERT_PCT          30.0f
#define MAX_INVALID_FRAC        0.10f

/* Livelli di score */
static const float score_tremor_g[4]    = { 0.010f, 0.030f, 0.100f, 0.300f };
static const float score_instab_pct[4]  = { 3.0f,   6.0f,   10.0f,  20.0f  };
static const float score_release_ms[4]  = { 200.0f, 300.0f, 450.0f, 700.0f };
static const float score_tap_dec_pct[4] = { 10.0f,  20.0f,  35.0f,  50.0f  };
static const float score_tap_freq_hz[4] = { 4.0f,   3.0f,   2.0f,   1.0f   };

/* Fault che invalidano ciascun canale (FAULT_OLED_I2C e FAULT_DEADLINE
 * non alterano il valore misurato e non bloccano i filtri) */
#define FSR_FAULT_MASK      (FAULT_FSR_OPEN | FAULT_FSR_SHORT)
#define IMU_FAULT_MASK      (FAULT_IMU_I2C | FAULT_IMU_ID)

#define TS_S                (1.0f / (float)NG_FS_HZ)

/* ===========================================================================
 * Stato del modulo
 * ========================================================================= */
static NG_DspState_t  state    = DSP_IDLE;
static NG_Hand_t      cur_hand = HAND_RIGHT;
static NG_Test_t      cur_test = TEST_NONE;
static uint32_t       k        = 0;         /* pacchetti elaborati nella prova corrente */
static uint32_t       n_target = 0;         /* pacchetti previsti per la prova          */
static uint32_t       invalid  = 0;         /* campioni con fault o persi               */
static uint32_t       last_sample_index = 0;
static uint8_t        has_last_index    = 0;

static HandMetrics_t  metrics[2];
static DSP_Outputs_t  out;

/* Filtri */
static float32_t state_fsr_lp[2U * IIR_NUM_STAGES];
static float32_t state_fsr_bp[2U * IIR_NUM_STAGES];
static float32_t state_acc_bp[3][2U * IIR_NUM_STAGES];
static float32_t state_gyro_lp[3][2U * IIR_NUM_STAGES];
static arm_biquad_cascade_df2T_instance_f32 iir_fsr_lp, iir_fsr_bp, iir_acc_bp[3], iir_gyro_lp[3];

static float     window[3][DSP_TAP_SAMPLES];
static uint16_t  peaks[DSP_MAX_TAPS];
static uint32_t  n_relaxed;

/* Prova 3 */
static float     tap_amp[DSP_MAX_TAPS];
static float     tap_vel[DSP_MAX_TAPS];
static uint16_t  tap_idx[DSP_MAX_TAPS];
static uint16_t  n_taps;


/* ===========================================================================
 * Funzioni di supporto
 * ========================================================================= */

static float invalid_fraction(void)
{
    return (n_target > 0U) ? ((float)invalid / (float)n_target) : 1.0f;
}

/* Numero di soglie superate (0..4): valore crescente = condizione peggiore */
static uint8_t level_up(float v, const float th[4])
{
    uint8_t s = 0;
    for (uint8_t i = 0; i < 4U; i++)
        if (v >= th[i]) s++;
    return s;
}

/* Numero di soglie non raggiunte (0..4): valore decrescente = condizione peggiore */
static uint8_t level_down(float v, const float th[4])
{
    uint8_t s = 0;
    for (uint8_t i = 0; i < 4U; i++)
        if (v < th[i]) s++;
    return s;
}

/* Decremento percentuale tra i primi e gli ultimi DSP_SE_N valori */
static float sequence_effect(const float *x, uint16_t n)
{
    float first, last;

    arm_mean_f32((float32_t *)x, DSP_SE_N, &first);
    arm_mean_f32((float32_t *)&x[n - DSP_SE_N], DSP_SE_N, &last);
    return (first > 0.0f) ? (100.0f * (first - last) / first) : 0.0f;
}

/* Indice di asimmetria [%] */
static float asym_index(float r, float l)
{
    float s = r + l;
    return (fabsf(s) > 1.0e-9f) ? (100.0f * (r - l) / s) : 0.0f;
}


/* ===========================================================================
 * Filtraggio di un pacchetto (eseguito sempre, anche fuori dalle prove)
 * ========================================================================= */
static void filter_packet(const SensorPacket_t *pkt)
{
    const float *a = pkt->accel_g;
    float fsr = pkt->fsr_conductance;

    out.fsr_valid = ((pkt->fault_flags & FSR_FAULT_MASK) == 0U) ? 1U : 0U;
    out.imu_valid = ((pkt->fault_flags & IMU_FAULT_MASK) == 0U) ? 1U : 0U;
    out.fsr_v     = pkt->fsr_voltage;

    /* Campione con fault: il filtro non viene aggiornato e l'uscita precedente e' mantenuta */

    /* --- FSR --- */
    if (out.fsr_valid)
    {
        arm_biquad_cascade_df2T_f32(&iir_fsr_lp, &fsr, &out.fsr_lp, IIR_INPUT_SIZE);
        arm_biquad_cascade_df2T_f32(&iir_fsr_bp, &fsr, &out.fsr_bp, IIR_INPUT_SIZE);
    }

    /* --- IMU --- */
    if (out.imu_valid)
    {
        out.acc_mag = sqrtf(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);

        for (uint8_t i = 0; i < 3U; i++)
        {
            arm_biquad_cascade_df2T_f32(&iir_acc_bp[i], (float32_t *)&a[i], &out.acc_axis_bp[i], IIR_INPUT_SIZE);
            arm_biquad_cascade_df2T_f32(&iir_gyro_lp[i], (float32_t *)&pkt->gyro_dps[i], &out.gyro_lp[i], IIR_INPUT_SIZE);
        }

        out.acc_bp = sqrtf(out.acc_axis_bp[0] * out.acc_axis_bp[0] +
                           out.acc_axis_bp[1] * out.acc_axis_bp[1] +
                           out.acc_axis_bp[2] * out.acc_axis_bp[2]);
        out.gyro_mag = sqrtf(out.gyro_lp[0] * out.gyro_lp[0] +
                             out.gyro_lp[1] * out.gyro_lp[1] +
                             out.gyro_lp[2] * out.gyro_lp[2]);
    }
}

/* Si memorizza anche il valore mantenuto dei campioni con fault, per conservare la base dei tempi */
static void window_store(void)
{
    switch (cur_test)
    {
        case TEST_REST:
            for (uint8_t i = 0; i < 3U; i++)
                window[i][k] = out.acc_axis_bp[i];
            if ((k >= DSP_WARMUP_SAMPLES) && (out.fsr_lp < REST_FSR_MAX_US))
                n_relaxed++;
            break;

        case TEST_PINCH:
            window[0][k] = out.fsr_lp;
            window[1][k] = out.fsr_bp;
            break;

        case TEST_TAPPING:
            window[0][k] = out.fsr_lp;
            window[1][k] = out.gyro_mag;
            break;

        default:
            break;
    }
}


/* ===========================================================================
 * Prova 1: tremore a riposo
 * ========================================================================= */
static void rest_finalize(HandMetrics_t *m)
{
    const uint16_t n = DSP_REST_SAMPLES - DSP_WARMUP_SAMPLES;
    float    rms[3], rms_max;
    uint32_t axis;
    uint16_t n_peaks = 0;

    for (uint8_t i = 0; i < 3U; i++)
        arm_rms_f32(&window[i][DSP_WARMUP_SAMPLES], n, &rms[i]);
    arm_max_f32(rms, 3, &rms_max, &axis);

    m->rest_relaxed_frac = (float)n_relaxed / (float)n;
    m->tremor_rms_g      = sqrtf(rms[0] * rms[0] + rms[1] * rms[1] + rms[2] * rms[2]);
    m->tremor_freq_hz    = 0.0f;

    if (m->tremor_rms_g >= TREMOR_RMS_ALERT_G)
        find_peaks(&window[axis][DSP_WARMUP_SAMPLES], n, TREMOR_PEAK_TH, TREMOR_MIN_DIST_MS / NG_TS_MS,
                   peaks, DSP_MAX_TAPS, &n_peaks);
    if (n_peaks >= 3U)
        m->tremor_freq_hz = (float)(n_peaks - 1U) / ((float)(peaks[n_peaks - 1U] - peaks[0]) * TS_S);

    m->rest_valid = ((m->rest_relaxed_frac >= REST_MIN_RELAXED_FRAC) &&
                     (invalid_fraction() <= MAX_INVALID_FRAC)) ? 1U : 0U;
}


/* ===========================================================================
 * Prova 2: pinza isometrica e rilascio
 * ========================================================================= */
static void pinch_finalize(HandMetrics_t *m)
{
    const float   *lp = window[0];
    const float   *bp = window[1];
    const uint32_t N = DSP_PINCH_SAMPLES;
    const uint32_t i_rel = DSP_PINCH_RELEASE_MS / NG_TS_MS;
    const uint32_t i_ref = (DSP_PINCH_RELEASE_MS - DSP_PINCH_REF_MS) / NG_TS_MS;
    uint32_t ip, t_on, t90, t10, h0;
    float p, ref, rms;

    m->pinch_valid  = 0;
    m->instab_pct   = 0.0f;
    m->release_ms   = 0.0f;

    /* 1. Picco massimo della forza filtrata */
    arm_max_f32((float32_t *)&lp[DSP_WARMUP_SAMPLES], N - DSP_WARMUP_SAMPLES, &p, &ip);
    ip += DSP_WARMUP_SAMPLES;
    m->pinch_peak_us = p;

    arm_mean_f32((float32_t *)&lp[i_ref], i_rel - i_ref, &ref);
    if ((ref < PINCH_MIN_PEAK_US) || (lp[i_rel] < 0.5f * ref))
        return;                                 /* presa assente o troppo debole */

    /* 2. Inizio della presa: ultimo attraversamento in salita del 50% prima del picco */
    t_on = ip;
    while ((t_on > DSP_WARMUP_SAMPLES) && (lp[t_on - 1U] >= 0.5f * p))
        t_on--;

    /* 3. Fine del rilascio: primo campione sotto il 10% */
    t10 = i_rel;
    while ((t10 < N) && (lp[t10] >= 0.1f * ref))
        t10++;
    if (t10 >= N)
        return;                                 /* rilascio non avvenuto entro la prova */

    /* 4. Inizio del rilascio: ultimo campione >= 90% prima di t10 */
    t90 = t10;
    while ((t90 > i_ref) && (lp[t90] < 0.9f * ref))
        t90--;
    m->release_ms = (float)((t10 - t90) * NG_TS_MS);

    /* 5. Instabilita' isometrica: RMS 4-8 Hz nel mantenimento [t_on + skip, t90) */
    h0 = t_on + PINCH_HOLD_SKIP_MS / NG_TS_MS;
    if (t90 < h0 + PINCH_MIN_HOLD_MS / NG_TS_MS)
        return;                                 /* mantenimento troppo breve */

    arm_rms_f32((float32_t *)&bp[h0], t90 - h0, &rms);
    m->instab_pct  = 100.0f * rms / p;
    m->pinch_valid = (invalid_fraction() <= MAX_INVALID_FRAC) ? 1U : 0U;
}


/* ===========================================================================
 * Prova 3: finger tapping
 * ========================================================================= */
static void tap_detect(void)
{
    const float *lp   = window[0];
    const float *gyro = window[1];
    const uint16_t n  = DSP_TAP_SAMPLES - DSP_WARMUP_SAMPLES;
    uint32_t start = DSP_WARMUP_SAMPLES, index;
    uint16_t n_peaks;
    float    v_max, g_max;

    n_taps = 0;
    arm_max_f32((float32_t *)&lp[DSP_WARMUP_SAMPLES], n, &v_max, &index);
    if (v_max < TAP_MIN_PEAK_US)
        return;

    find_peaks(&lp[DSP_WARMUP_SAMPLES], n, TAP_PEAK_TH, TAP_MIN_DIST_MS / NG_TS_MS,
               peaks, DSP_MAX_TAPS, &n_peaks);

    for (uint16_t i = 0; i < n_peaks; i++)
    {
        uint32_t ip = DSP_WARMUP_SAMPLES + peaks[i];

        /* Massimo della velocita' angolare nel ciclo corrente (tra due contatti) */
        arm_max_f32((float32_t *)&gyro[start], ip - start + 1U, &g_max, &index);
        start = ip;

        /* Fusione: il contatto sull'FSR e' accettato se il ciclo contiene un movimento
         * rilevato dal giroscopio (esclude variazioni di pressione senza movimento) */
        if (g_max >= TAP_GYRO_MIN_DPS)
        {
            tap_amp[n_taps] = lp[ip];
            tap_vel[n_taps] = g_max;
            tap_idx[n_taps] = (uint16_t)ip;
            n_taps++;
        }
    }
}

static void tap_finalize(HandMetrics_t *m)
{
    uint16_t t_end = DSP_TAP_SAMPLES - DSP_TAP_STOP_MS / NG_TS_MS;

    tap_detect();

    m->tap_count   = n_taps;
    m->tap_valid   = 0;
    m->tap_freq_hz = 0.0f;
    m->se_amp_pct  = 0.0f;
    m->se_vel_pct  = 0.0f;

    if (n_taps < 2U * DSP_SE_N)
        return;                                 /* colpi insufficienti per il Sequence Effect */

    if (tap_idx[n_taps - 1U] > t_end)
        t_end = tap_idx[n_taps - 1U];
    m->tap_freq_hz = (float)(n_taps - 1U) / ((float)(t_end - tap_idx[0]) * TS_S);
    m->se_amp_pct  = sequence_effect(tap_amp, n_taps);
    m->se_vel_pct  = sequence_effect(tap_vel, n_taps);

    m->tap_valid = (invalid_fraction() <= MAX_INVALID_FRAC) ? 1U : 0U;
}


/* ===========================================================================
 * Alert e score di una mano
 * ========================================================================= */
static void hand_evaluate(HandMetrics_t *m)
{
    uint8_t sum = 0, n = 0, s;
    uint8_t tremor_in_band = (m->tremor_freq_hz >= TREMOR_F_MIN_HZ) &&
                             (m->tremor_freq_hz <= TREMOR_F_MAX_HZ);
    float   se_max = (m->se_amp_pct > m->se_vel_pct) ? m->se_amp_pct : m->se_vel_pct;

    m->alert_flags = ALERT_NONE;

    if (!(m->rest_valid && m->pinch_valid && m->tap_valid))
        m->alert_flags |= ALERT_INCOMPLETE;

    if (m->rest_valid)
    {
        if ((m->tremor_rms_g >= TREMOR_RMS_ALERT_G) && tremor_in_band)
            m->alert_flags |= ALERT_REST_TREMOR;
        s = tremor_in_band ? level_up(m->tremor_rms_g, score_tremor_g) : 0U;
        sum += s; n++;
    }

    if (m->pinch_valid)
    {
        if (m->release_ms >= RELEASE_ALERT_MS)
            m->alert_flags |= ALERT_SLOW_RELEASE;
        if (m->instab_pct >= INSTAB_ALERT_PCT)
            m->alert_flags |= ALERT_ISO_INSTAB;
        sum += level_up(m->release_ms, score_release_ms); n++;
        sum += level_up(m->instab_pct, score_instab_pct); n++;
    }

    if (m->tap_valid)
    {
        if (se_max >= TAP_DECREMENT_ALERT_PCT)
            m->alert_flags |= ALERT_TAP_DECREMENT;
        if (m->tap_freq_hz < TAP_FREQ_ALERT_HZ)
            m->alert_flags |= ALERT_TAP_SLOW;
        sum += level_up(se_max, score_tap_dec_pct); n++;
        sum += level_down(m->tap_freq_hz, score_tap_freq_hz); n++;
    }

    /* Score della mano: media arrotondata dei sotto-punteggi disponibili */
    m->score_valid = (n > 0U) ? 1U : 0U;
    m->score = (n > 0U) ? (uint8_t)(((float)sum / (float)n) + 0.5f) : 0U;
}


/* ===========================================================================
 * API
 * ========================================================================= */

void DSP_Init(void)
{
    memset(metrics, 0, sizeof(metrics));
    memset(&out, 0, sizeof(out));
    state     = DSP_IDLE;
    cur_test  = TEST_NONE;

    arm_biquad_cascade_df2T_init_f32(&iir_fsr_lp, IIR_NUM_STAGES, COEFF_FSR_LP_15HZ, state_fsr_lp);
    arm_biquad_cascade_df2T_init_f32(&iir_fsr_bp, IIR_NUM_STAGES, COEFF_FSR_BP_4_8HZ, state_fsr_bp);
    for (uint8_t i = 0; i < 3U; i++)
    {
        arm_biquad_cascade_df2T_init_f32(&iir_acc_bp[i], IIR_NUM_STAGES, COEFF_ACC_BP_4_6HZ, state_acc_bp[i]);
        arm_biquad_cascade_df2T_init_f32(&iir_gyro_lp[i], IIR_NUM_STAGES, COEFF_GYRO_LP_10HZ, state_gyro_lp[i]);
    }
}

uint8_t DSP_StartTest(NG_Hand_t hand, NG_Test_t test)
{
    if ((hand > HAND_LEFT) || (test == TEST_NONE) || (test > TEST_TAPPING))
        return 0;

    cur_hand = hand;
    cur_test = test;
    k        = 0;
    invalid  = 0;
    has_last_index = 0;

    n_relaxed = 0;

    switch (test)
    {
        case TEST_REST:  n_target = DSP_REST_SAMPLES;  break;
        case TEST_PINCH: n_target = DSP_PINCH_SAMPLES; break;
        default:         n_target = DSP_TAP_SAMPLES;   break;
    }

    state = DSP_RUNNING;
    return 1;
}

NG_DspState_t DSP_ProcessPacket(const SensorPacket_t *pkt)
{
    uint8_t sample_ok;

    if (pkt == NULL)
        return state;

    filter_packet(pkt);

    if (state != DSP_RUNNING)
        return state;

    /* Campioni persi in Fase 2 (salto di sample_index): contati come non validi */
    if (has_last_index && (pkt->sample_index > last_sample_index + 1U))
        invalid += pkt->sample_index - last_sample_index - 1U;
    last_sample_index = pkt->sample_index;
    has_last_index = 1;

    /* Canali necessari per ciascuna prova */
    switch (cur_test)
    {
        case TEST_PINCH:  sample_ok = out.fsr_valid;                   break;
        default:          sample_ok = out.fsr_valid && out.imu_valid;  break;
    }
    if (!sample_ok)
        invalid++;

    window_store();

    k++;

    if (k >= n_target)
    {
        HandMetrics_t *m = &metrics[cur_hand];

        switch (cur_test)
        {
            case TEST_REST:    rest_finalize(m); break;
            case TEST_PINCH:   pinch_finalize(m); break;
            case TEST_TAPPING: tap_finalize(m); break;
            default: break;
        }
        hand_evaluate(m);
        state = DSP_DONE;
    }

    return state;
}

/* Fase 4: interruzione della prova (es. guasto di un sensore). Le metriche gia' salvate
 * per questa mano non vengono modificate; la prova potra' essere ripetuta con DSP_StartTest. */
void DSP_AbortTest(void)
{
    if (state == DSP_RUNNING)
        state = DSP_IDLE;
}

NG_DspState_t DSP_GetState(void)        { return state; }

const HandMetrics_t *DSP_GetHandMetrics(NG_Hand_t hand)
{
    return (hand <= HAND_LEFT) ? &metrics[hand] : NULL;
}

const DSP_Outputs_t *DSP_GetOutputs(void)
{
    return &out;
}

void DSP_BuildReport(DiagnosticReport_t *rep)
{
    const HandMetrics_t *R, *L;
    uint8_t asym = 0;

    if (rep == NULL)
        return;

    memset(rep, 0, sizeof(DiagnosticReport_t));
    hand_evaluate(&metrics[HAND_RIGHT]);
    hand_evaluate(&metrics[HAND_LEFT]);
    rep->hand[HAND_RIGHT] = metrics[HAND_RIGHT];
    rep->hand[HAND_LEFT]  = metrics[HAND_LEFT];
    R = &rep->hand[HAND_RIGHT];
    L = &rep->hand[HAND_LEFT];

    /* Asimmetria calcolata solo se la prova e' valida su entrambe le mani */
    if (R->rest_valid && L->rest_valid)
    {
        /* Sotto la soglia di tremore su entrambe le mani il rapporto confronta solo rumore */
        if ((R->tremor_rms_g >= TREMOR_RMS_ALERT_G) || (L->tremor_rms_g >= TREMOR_RMS_ALERT_G))
            rep->ai_tremor_pct = asym_index(R->tremor_rms_g, L->tremor_rms_g);
    }
    if (R->pinch_valid && L->pinch_valid)
    {
        if ((R->instab_pct >= INSTAB_ALERT_PCT) || (L->instab_pct >= INSTAB_ALERT_PCT))
            rep->ai_instab_pct  = asym_index(R->instab_pct, L->instab_pct);
        if ((R->release_ms >= RELEASE_ALERT_MS) || (L->release_ms >= RELEASE_ALERT_MS))
            rep->ai_release_pct = asym_index(R->release_ms, L->release_ms);
    }
    if (R->tap_valid && L->tap_valid)
    {
        rep->ai_tap_freq_pct = asym_index(R->tap_freq_hz, L->tap_freq_hz);
        rep->diff_se_amp_pp  = R->se_amp_pct - L->se_amp_pct;
        rep->diff_se_vel_pp  = R->se_vel_pct - L->se_vel_pct;
    }

    if ((fabsf(rep->ai_tremor_pct)   >= ASYM_ALERT_PCT) ||
        (fabsf(rep->ai_instab_pct)   >= ASYM_ALERT_PCT) ||
        (fabsf(rep->ai_release_pct)  >= ASYM_ALERT_PCT) ||
        (fabsf(rep->ai_tap_freq_pct) >= ASYM_ALERT_PCT) ||
        (fabsf(rep->diff_se_amp_pp)  >= ASYM_ALERT_PCT) ||
        (fabsf(rep->diff_se_vel_pp)  >= ASYM_ALERT_PCT))
        asym = 1;

    rep->alert_flags = (uint16_t)(R->alert_flags | L->alert_flags);
    if (asym)
        rep->alert_flags |= ALERT_ASYMMETRY;

    rep->score_global = (R->score > L->score) ? R->score : L->score;
}


/* ===========================================================================
 * CSV
 * ========================================================================= */

int DSP_FormatCsvHeader(char *buf, size_t len)
{
    return snprintf(buf, len,
        "idx,t_ms,test,hand,fsr_v,fsr_lp,fsr_bp,acc_mag,acc_bp,gyro_mag,flags\r\n");
}

int DSP_FormatCsvLine(char *buf, size_t len, const SensorPacket_t *pkt)
{
    return snprintf(buf, len, "%lu,%lu,%u,%u,%.4f,%.2f,%.3f,%.4f,%.5f,%.2f,%u\r\n",
                    (unsigned long)pkt->sample_index, (unsigned long)pkt->timestamp_ms,
                    (unsigned)cur_test, (unsigned)cur_hand,
                    out.fsr_v, out.fsr_lp, out.fsr_bp,
                    out.acc_mag, out.acc_bp, out.gyro_mag,
                    (unsigned)pkt->fault_flags);
}

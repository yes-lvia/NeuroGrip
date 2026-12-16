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
const DSP_Config_t DSP_DEFAULT_CONFIG =
{
    /* Prova 1 */
    .rest_fsr_max_us         = 4.8f,
    .rest_min_relaxed_frac   = 0.90f,
    .tremor_zc_deadband_g    = 0.002f,
    .tremor_rms_alert_g      = 0.010f,
    .tremor_f_min_hz         = 3.5f,
    .tremor_f_max_hz         = 7.5f,

    /* Prova 2 */
    .pinch_min_peak_us       = 17.9f,
    .pinch_hold_skip_s       = 0.50f,
    .pinch_min_hold_s        = 1.00f,
    .release_alert_ms        = 300.0f,
    .instab_alert_pct        = 5.0f,

    /* Prova 3 */
    .tap_min_range_us        = 4.8f,
    .tap_th_high_frac        = 0.20f,
    .tap_th_low_frac         = 0.10f,
    .tap_refractory_ms       = 120.0f,
    .tap_gyro_min_dps        = 5.0f,
    .tap_decrement_alert_pct = 20.0f,
    .tap_freq_alert_hz       = 2.5f,

    /* Bilaterale e qualita' */
    .asym_alert_pct          = 30.0f,
    .max_invalid_frac        = 0.10f,

    /* Livelli di score */
    .score_tremor_g          = { 0.010f, 0.030f, 0.100f, 0.300f },
    .score_instab_pct        = { 3.0f,   6.0f,   10.0f,  20.0f  },
    .score_release_ms        = { 200.0f, 300.0f, 450.0f, 700.0f },
    .score_tap_dec_pct       = { 10.0f,  20.0f,  35.0f,  50.0f  },
    .score_tap_freq_hz       = { 4.0f,   3.0f,   2.0f,   1.0f   }
};

/* Fault che invalidano ciascun canale (FAULT_OLED_I2C e FAULT_DEADLINE
 * non alterano il valore misurato e non bloccano i filtri) */
#define FSR_FAULT_MASK      (FAULT_FSR_OPEN | FAULT_FSR_SHORT | FAULT_ADC)
#define IMU_FAULT_MASK      (FAULT_IMU_I2C | FAULT_IMU_ID)

#define TS_S                (1.0f / (float)NG_FS_HZ)
#define TS_MS_F             (1000.0f / (float)NG_FS_HZ)

/* ===========================================================================
 * Stato del modulo
 * ========================================================================= */
static DSP_Config_t   cfg;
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
static Biquad_t f_fsr_lp, f_fsr_bp, f_acc_bp[3], f_gyro_lp[3];
static uint8_t  prime_fsr = 1, prime_imu = 1;

/* Prova 1 */
static RmsAcc_t    rms_tremor[3];
static ZeroCross_t zc_tremor[3];
static uint32_t    n_used, n_relaxed;

static float buf_lp[DSP_TAP_SAMPLES];
static float buf_bp[DSP_PINCH_SAMPLES];
static float buf_gyro[DSP_TAP_SAMPLES];

/* Prova 3 */
static PeakDet_t peak_det;
static float     tap_amp[DSP_MAX_TAPS];
static float     tap_vel[DSP_MAX_TAPS];
static uint32_t  tap_idx[DSP_MAX_TAPS];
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

static float mean(const float *x, uint16_t n)
{
    float s = 0.0f;
    for (uint16_t i = 0; i < n; i++)
        s += x[i];
    return (n > 0U) ? (s / (float)n) : 0.0f;
}

/* Decremento percentuale tra i primi e gli ultimi DSP_SE_N valori */
static float sequence_effect(const float *x, uint16_t n)
{
    float first = mean(x, DSP_SE_N);
    float last  = mean(&x[n - DSP_SE_N], DSP_SE_N);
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

    out.fsr_valid = ((pkt->fault_flags & FSR_FAULT_MASK) == 0U) ? 1U : 0U;
    out.imu_valid = ((pkt->fault_flags & IMU_FAULT_MASK) == 0U) ? 1U : 0U;
    out.fsr_v     = pkt->fsr_voltage;

    /* --- FSR --- */
    if (out.fsr_valid)
    {
        if (prime_fsr)
        {
            Biquad_Init(&f_fsr_lp, &BQ_FSR_LP_15HZ,  pkt->fsr_conductance);
            Biquad_Init(&f_fsr_bp, &BQ_FSR_BP_4_8HZ, pkt->fsr_conductance);
            prime_fsr = 0;
        }
        out.fsr_lp = Biquad_Process(&f_fsr_lp, pkt->fsr_conductance);
        out.fsr_bp = Biquad_Process(&f_fsr_bp, pkt->fsr_conductance);
    }
    else
    {
        /* Campione con fault: la linea di ritardo non viene aggiornata */
        out.fsr_lp = Biquad_Hold(&f_fsr_lp);
        out.fsr_bp = Biquad_Hold(&f_fsr_bp);
    }

    /* --- IMU --- */
    if (out.imu_valid)
    {
        out.acc_mag = sqrtf(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);

        if (prime_imu)
        {
            for (uint8_t i = 0; i < 3U; i++)
            {
                Biquad_Init(&f_acc_bp[i], &BQ_ACC_BP_4_6HZ, a[i]);
                Biquad_Init(&f_gyro_lp[i], &BQ_GYRO_LP_10HZ, pkt->gyro_dps[i]);
            }
            prime_imu = 0;
        }
        for (uint8_t i = 0; i < 3U; i++)
        {
            out.acc_axis_bp[i] = Biquad_Process(&f_acc_bp[i], a[i]);
            out.gyro_lp[i] = Biquad_Process(&f_gyro_lp[i], pkt->gyro_dps[i]);
        }
    }
    else
    {
        for (uint8_t i = 0; i < 3U; i++)
        {
            out.acc_axis_bp[i] = Biquad_Hold(&f_acc_bp[i]);
            out.gyro_lp[i] = Biquad_Hold(&f_gyro_lp[i]);
        }
    }

    out.acc_bp = sqrtf(out.acc_axis_bp[0] * out.acc_axis_bp[0] +
                       out.acc_axis_bp[1] * out.acc_axis_bp[1] +
                       out.acc_axis_bp[2] * out.acc_axis_bp[2]);
    out.gyro_mag = sqrtf(out.gyro_lp[0] * out.gyro_lp[0] +
                         out.gyro_lp[1] * out.gyro_lp[1] +
                         out.gyro_lp[2] * out.gyro_lp[2]);
}


/* ===========================================================================
 * Prova 1: tremore a riposo
 * ========================================================================= */
static void rest_update(uint8_t sample_ok)
{
    if (!sample_ok)
        return;

    n_used++;
    if (out.fsr_lp < cfg.rest_fsr_max_us)
        n_relaxed++;

    for (uint8_t i = 0; i < 3U; i++)
    {
        Rms_Add(&rms_tremor[i], out.acc_axis_bp[i]);
        ZC_Update(&zc_tremor[i], out.acc_axis_bp[i]);
    }
}

static void rest_finalize(HandMetrics_t *m)
{
    float t_s = (float)n_used * TS_S;
    float rms[3];
    uint8_t axis = 0;

    for (uint8_t i = 0; i < 3U; i++)
    {
        rms[i] = Rms_Get(&rms_tremor[i]);
        if (rms[i] > rms[axis])
            axis = i;
    }

    m->rest_done         = 1;
    m->rest_relaxed_frac = (n_used > 0U) ? ((float)n_relaxed / (float)n_used) : 0.0f;
    m->tremor_rms_g      = sqrtf(rms[0] * rms[0] + rms[1] * rms[1] + rms[2] * rms[2]);

    /* f = attraversamenti / (2 T): ogni periodo contiene due attraversamenti */
    if ((zc_tremor[axis].crossings >= 4U) && (t_s > 0.0f))
        m->tremor_freq_hz = (float)zc_tremor[axis].crossings / (2.0f * t_s);
    else
        m->tremor_freq_hz = 0.0f;   /* oscillazione sotto la banda morta: frequenza non definita */

    m->rest_valid = ((n_used > 0U) &&
                     (m->rest_relaxed_frac >= cfg.rest_min_relaxed_frac) &&
                     (invalid_fraction() <= cfg.max_invalid_frac)) ? 1U : 0U;
}


/* ===========================================================================
 * Prova 2: pinza isometrica e rilascio
 * ========================================================================= */
static void pinch_update(void)
{
    /* Si memorizza anche il valore mantenuto dei campioni con fault, per conservare la base dei tempi */
    if (k < DSP_PINCH_SAMPLES)
    {
        buf_lp[k] = out.fsr_lp;
        buf_bp[k] = out.fsr_bp;
    }
}

static void pinch_finalize(HandMetrics_t *m)
{
    const uint32_t N = DSP_PINCH_SAMPLES;
    const uint32_t i_rel = DSP_PINCH_RELEASE_MS / NG_TS_MS;
    const uint32_t i_ref = (DSP_PINCH_RELEASE_MS - DSP_PINCH_REF_MS) / NG_TS_MS;
    uint32_t ip = DSP_WARMUP_SAMPLES, t_on, t90, t10, h0, h1;
    float p = 0.0f, ref, l90, l10, l50, t90c, t10c;
    RmsAcc_t r;

    m->pinch_done   = 1;
    m->pinch_valid  = 0;
    m->instab_rms_us = 0.0f;
    m->instab_pct   = 0.0f;
    m->release_ms   = 0.0f;

    /* 1. Picco massimo della forza filtrata */
    for (uint32_t i = DSP_WARMUP_SAMPLES; i < N; i++)
    {
        if (buf_lp[i] > p)
        {
            p  = buf_lp[i];
            ip = i;
        }
    }
    m->pinch_peak_us = p;
    if (p < cfg.pinch_min_peak_us)
        return;                                 /* presa assente o troppo debole */

    ref = mean(&buf_lp[i_ref], (uint16_t)(i_rel - i_ref));
    if (ref < cfg.pinch_min_peak_us)
        return;

    l90 = 0.9f * ref;
    l10 = 0.1f * ref;
    l50 = 0.5f * p;

    /* 2. Inizio della presa: ultimo attraversamento in salita del 50% prima del picco */
    t_on = ip;
    while ((t_on > DSP_WARMUP_SAMPLES) && (buf_lp[t_on - 1U] >= l50))
        t_on--;

    if (buf_lp[i_rel] < 0.5f * ref)
        return;

    /* 3. Fine del rilascio: primo campione sotto il 10% */
    t10 = i_rel;
    while ((t10 < N) && (buf_lp[t10] >= l10))
        t10++;
    if (t10 >= N)
        return;                                 /* rilascio non avvenuto entro la prova */

    /* 4. Inizio del rilascio: ultimo campione >= 90% prima di t10 */
    t90 = t10;
    while ((t90 > i_ref) && (buf_lp[t90] < l90))
        t90--;

    /* 5. Interpolazione lineare degli attraversamenti (risoluzione inferiore a Ts) */
    t90c = (float)t90 + (buf_lp[t90] - l90) / (buf_lp[t90] - buf_lp[t90 + 1U]);
    t10c = (float)(t10 - 1U) + (buf_lp[t10 - 1U] - l10) / (buf_lp[t10 - 1U] - buf_lp[t10]);
    m->release_ms = (t10c - t90c) * TS_MS_F;

    /* 6. Instabilita' isometrica: RMS 4-8 Hz nel mantenimento [t_on + skip, t90) */
    h0 = t_on + (uint32_t)(cfg.pinch_hold_skip_s * (float)NG_FS_HZ);
    h1 = t90;
    if ((h1 <= h0) || ((h1 - h0) < (uint32_t)(cfg.pinch_min_hold_s * (float)NG_FS_HZ)))
        return;                                 /* mantenimento troppo breve */

    Rms_Reset(&r);
    for (uint32_t i = h0; i < h1; i++)
        Rms_Add(&r, buf_bp[i]);
    m->instab_rms_us = Rms_Get(&r);
    m->instab_pct   = 100.0f * m->instab_rms_us / p;

    m->pinch_valid = (invalid_fraction() <= cfg.max_invalid_frac) ? 1U : 0U;
}


/* ===========================================================================
 * Prova 3: finger tapping
 * ========================================================================= */
static void tap_update(void)
{
    if (k < DSP_TAP_SAMPLES)
    {
        buf_lp[k]   = out.fsr_lp;
        buf_gyro[k] = out.gyro_mag;
    }
}

static void tap_detect(void)
{
    float    v, range, v_max, v_min;
    float    gyro_cycle_max = 0.0f;
    uint32_t idx;

    v_max = buf_lp[DSP_WARMUP_SAMPLES];
    v_min = v_max;
    for (uint32_t i = DSP_WARMUP_SAMPLES; i < DSP_TAP_SAMPLES; i++)
    {
        if (buf_lp[i] > v_max) v_max = buf_lp[i];
        if (buf_lp[i] < v_min) v_min = buf_lp[i];
    }

    n_taps = 0;
    range  = v_max - v_min;
    if (range < cfg.tap_min_range_us)
        return;

    PeakDet_Init(&peak_det, v_min + cfg.tap_th_high_frac * range, v_min + cfg.tap_th_low_frac * range,
                 (uint32_t)(cfg.tap_refractory_ms / TS_MS_F));

    for (uint32_t i = DSP_WARMUP_SAMPLES; i < DSP_TAP_SAMPLES; i++)
    {
        /* Massimo della velocita' angolare nel ciclo corrente (tra due contatti) */
        if (buf_gyro[i] > gyro_cycle_max)
            gyro_cycle_max = buf_gyro[i];

        if (PeakDet_Update(&peak_det, buf_lp[i], i, &v, &idx))
        {
            /* Fusione: il contatto sull'FSR e' accettato se il ciclo contiene un movimento
             * rilevato dal giroscopio (esclude variazioni di pressione senza movimento) */
            if (((cfg.tap_gyro_min_dps <= 0.0f) || (gyro_cycle_max >= cfg.tap_gyro_min_dps)) &&
                (n_taps < DSP_MAX_TAPS))
            {
                tap_amp[n_taps] = v;
                tap_vel[n_taps] = gyro_cycle_max;
                tap_idx[n_taps] = idx;
                n_taps++;
            }
            gyro_cycle_max = 0.0f;
        }
    }
}

static void tap_finalize(HandMetrics_t *m)
{
    uint32_t t_end = DSP_TAP_SAMPLES - DSP_TAP_STOP_MS / NG_TS_MS;

    tap_detect();

    m->tap_done    = 1;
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

    m->tap_valid = (invalid_fraction() <= cfg.max_invalid_frac) ? 1U : 0U;
}


/* ===========================================================================
 * Alert e score di una mano
 * ========================================================================= */
static void hand_evaluate(HandMetrics_t *m)
{
    uint8_t sum = 0, n = 0, s;
    uint8_t tremor_in_band = (m->tremor_freq_hz >= cfg.tremor_f_min_hz) &&
                             (m->tremor_freq_hz <= cfg.tremor_f_max_hz);
    float   se_max = (m->se_amp_pct > m->se_vel_pct) ? m->se_amp_pct : m->se_vel_pct;

    m->alert_flags = ALERT_NONE;

    if (!(m->rest_valid && m->pinch_valid && m->tap_valid))
        m->alert_flags |= ALERT_INCOMPLETE;

    if (m->rest_valid)
    {
        if ((m->tremor_rms_g >= cfg.tremor_rms_alert_g) && tremor_in_band)
            m->alert_flags |= ALERT_REST_TREMOR;
        s = tremor_in_band ? level_up(m->tremor_rms_g, cfg.score_tremor_g) : 0U;
        sum += s; n++;
    }

    if (m->pinch_valid)
    {
        if (m->release_ms >= cfg.release_alert_ms)
            m->alert_flags |= ALERT_SLOW_RELEASE;
        if (m->instab_pct >= cfg.instab_alert_pct)
            m->alert_flags |= ALERT_ISO_INSTAB;
        sum += level_up(m->release_ms, cfg.score_release_ms); n++;
        sum += level_up(m->instab_pct, cfg.score_instab_pct); n++;
    }

    if (m->tap_valid)
    {
        if (se_max >= cfg.tap_decrement_alert_pct)
            m->alert_flags |= ALERT_TAP_DECREMENT;
        if (m->tap_freq_hz < cfg.tap_freq_alert_hz)
            m->alert_flags |= ALERT_TAP_SLOW;
        sum += level_up(se_max, cfg.score_tap_dec_pct); n++;
        sum += level_down(m->tap_freq_hz, cfg.score_tap_freq_hz); n++;
    }

    /* Score della mano: media arrotondata dei sotto-punteggi disponibili */
    m->score_valid = (n > 0U) ? 1U : 0U;
    m->score = (n > 0U) ? (uint8_t)(((float)sum / (float)n) + 0.5f) : 0U;
}


/* ===========================================================================
 * API
 * ========================================================================= */

void DSP_Init(const DSP_Config_t *c)
{
    cfg = (c != NULL) ? *c : DSP_DEFAULT_CONFIG;
    memset(metrics, 0, sizeof(metrics));
    memset(&out, 0, sizeof(out));
    state     = DSP_IDLE;
    cur_test  = TEST_NONE;
    prime_fsr = 1;
    prime_imu = 1;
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

    /* Filtri reinizializzati al primo campione valido della prova */
    prime_fsr = 1;
    prime_imu = 1;

    switch (test)
    {
        case TEST_REST:
            n_target = DSP_REST_SAMPLES;
            for (uint8_t i = 0; i < 3U; i++)
            {
                Rms_Reset(&rms_tremor[i]);
                ZC_Reset(&zc_tremor[i], cfg.tremor_zc_deadband_g);
            }
            n_used = 0;
            n_relaxed = 0;
            break;

        case TEST_PINCH:
            n_target = DSP_PINCH_SAMPLES;
            break;

        case TEST_TAPPING:
        default:
            n_target = DSP_TAP_SAMPLES;
            n_taps = 0;
            break;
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

    /* I primi DSP_WARMUP_SAMPLES servono all'assestamento dei filtri */
    if ((cur_test == TEST_REST) && (k >= DSP_WARMUP_SAMPLES))
        rest_update(sample_ok);
    if (cur_test == TEST_PINCH)
        pinch_update();
    if (cur_test == TEST_TAPPING)
        tap_update();

    k++;

    if (k >= n_target)
    {
        HandMetrics_t *m = &metrics[cur_hand];

        switch (cur_test)
        {
            case TEST_REST:    rest_finalize(m);  m->invalid_samples[0] = (uint16_t)invalid; break;
            case TEST_PINCH:   pinch_finalize(m); m->invalid_samples[1] = (uint16_t)invalid; break;
            case TEST_TAPPING: tap_finalize(m);   m->invalid_samples[2] = (uint16_t)invalid; break;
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
        if ((R->tremor_rms_g >= cfg.tremor_rms_alert_g) || (L->tremor_rms_g >= cfg.tremor_rms_alert_g))
            rep->ai_tremor_pct = asym_index(R->tremor_rms_g, L->tremor_rms_g);
    }
    if (R->pinch_valid && L->pinch_valid)
    {
        if ((R->instab_pct >= cfg.instab_alert_pct) || (L->instab_pct >= cfg.instab_alert_pct))
            rep->ai_instab_pct  = asym_index(R->instab_pct, L->instab_pct);
        if ((R->release_ms >= cfg.release_alert_ms) || (L->release_ms >= cfg.release_alert_ms))
            rep->ai_release_pct = asym_index(R->release_ms, L->release_ms);
    }
    if (R->tap_valid && L->tap_valid)
    {
        rep->ai_tap_freq_pct = asym_index(R->tap_freq_hz, L->tap_freq_hz);
        rep->diff_se_amp_pp  = R->se_amp_pct - L->se_amp_pct;
        rep->diff_se_vel_pp  = R->se_vel_pct - L->se_vel_pct;
    }

    if ((fabsf(rep->ai_tremor_pct)   >= cfg.asym_alert_pct) ||
        (fabsf(rep->ai_instab_pct)   >= cfg.asym_alert_pct) ||
        (fabsf(rep->ai_release_pct)  >= cfg.asym_alert_pct) ||
        (fabsf(rep->ai_tap_freq_pct) >= cfg.asym_alert_pct) ||
        (fabsf(rep->diff_se_amp_pp)  >= cfg.asym_alert_pct) ||
        (fabsf(rep->diff_se_vel_pp)  >= cfg.asym_alert_pct))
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

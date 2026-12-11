/*
 * neurogrip_dsp.c
 *
 *  NeuroGrip - Fase 3
 *  Macchina di elaborazione delle 3 prove, biomarcatori, confronto DX/SX, alert e score.
 *
 *  Revisione rispetto alle specifiche del progetto:
 *   - prova 1: filtro passa-banda 4-6 Hz su ciascun asse dell'accelerometro. Il filtro sul modulo
 *     |a| non vedeva il tremore perpendicolare alla gravita' (|a| ~ 1 g + termine di 2 ordine);
 *   - prova 2: aggiunta la latenza di decontrazione, misurata dal comando "RILASCIA";
 *     riferimento = livello di mantenimento (media 0.5 s prima del comando) invece del picco;
 *   - prova 3: aggiunto il calo di frequenza (intervalli tra i colpi) nel Sequence Effect.
 *
 *  Allineamento alla teoria del corso:
 *   - filtri biquad DF-II T con linea di ritardo a zero, sempre attivi dall'accensione;
 *   - prova 1: RMS in banda (p. 304) e attraversamenti dello zero del segnale filtrato;
 *   - prove 2 e 3: segnale memorizzato e analizzato alla fine; picchi del tapping come massimi
 *     locali sopra una soglia relativa (p. 300-301); tempi con risoluzione Ts = 5 ms.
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
    .rest_fsr_max_v          = 0.15f,
    .rest_min_relaxed_frac   = 0.90f,

    .tremor_rms_alert_g      = 0.010f,
    .tremor_f_min_hz         = 3.5f,
    .tremor_f_max_hz         = 7.5f,

    /* Prova 2 */
    .pinch_min_peak_v        = 0.50f,
    .pinch_hold_skip_s       = 0.50f,
    .pinch_min_hold_s        = 1.00f,
    .latency_alert_ms        = 450.0f,      /* comprende il ritardo del display (~25-75 ms) */
    .release_alert_ms        = 300.0f,
    .instab_alert_pct        = 5.0f,

    /* Prova 3 */
    .tap_rel_th              = 0.30f,       /* sotto lo 0.5-0.7 degli esempi: i colpi finali
                                             * sono piu' deboli per effetto del Sequence Effect */
    .tap_min_range_v         = 0.50f,
    .tap_min_dist_ms         = 120.0f,
    .tap_decrement_alert_pct = 20.0f,
    .tap_freq_alert_hz       = 2.5f,

    /* Bilaterale e qualita' */
    .asym_alert_pct          = 30.0f,
    .max_invalid_frac        = 0.10f,

    /* Livelli di score */
    .score_tremor_g          = { 0.010f, 0.030f, 0.100f, 0.300f },
    .score_instab_pct        = { 3.0f,   6.0f,   10.0f,  20.0f  },
    .score_latency_ms        = { 350.0f, 450.0f, 600.0f, 800.0f },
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

/* Prova 1: un accumulatore RMS e un contatore di attraversamenti per asse */
static RmsAcc_t    rms_tremor[3];
static ZeroCross_t zc_tremor[3];
static uint32_t    n_used, n_relaxed;

/* Prove 2 e 3: segnali filtrati memorizzati per tutta la prova e analizzati alla fine,
 * come i segmenti di segnale della teoria (2 x 3000 float = 24 kB, condivisi dalle due prove)
 *   prova 2: buf_lp = FSR LP 15 Hz, buf_aux = FSR BP 4-8 Hz
 *   prova 3: buf_lp = FSR LP 15 Hz, buf_aux = modulo del giroscopio LP 10 Hz */
static float buf_lp[DSP_TAP_SAMPLES];
static float buf_aux[DSP_TAP_SAMPLES];

/* Prova 3 */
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

/* Calo di frequenza [%] tra i primi e gli ultimi DSP_SE_N intervalli tra colpi:
 * f = 1 / intervallo medio  ->  100 (f_primi - f_ultimi) / f_primi = 100 (1 - I_primi / I_ultimi) */
static float freq_decrement(const uint32_t *idx, uint16_t n)
{
    float i_first = (float)(idx[DSP_SE_N] - idx[0]) / (float)DSP_SE_N;
    float i_last  = (float)(idx[n - 1U] - idx[n - 1U - DSP_SE_N]) / (float)DSP_SE_N;

    return (i_last > 0.0f) ? (100.0f * (1.0f - i_first / i_last)) : 0.0f;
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

    /* --- FSR ---
     * I filtri elaborano tutti i campioni dall'accensione (anche durante istruzioni e conto
     * alla rovescia): all'inizio di una prova il transitorio iniziale e' gia' esaurito. */
    if (out.fsr_valid)
    {
        out.fsr_lp = Biquad_Process(&f_fsr_lp, pkt->fsr_voltage);
        out.fsr_bp = Biquad_Process(&f_fsr_bp, pkt->fsr_voltage);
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

        /* Il passa-banda ha guadagno nullo in continua: la componente di gravita'
         * di ciascun asse viene eliminata, qualunque sia l'orientamento della mano */
        for (uint8_t i = 0; i < 3U; i++)
        {
            out.acc_bp[i]  = Biquad_Process(&f_acc_bp[i], a[i]);
            out.gyro_lp[i] = Biquad_Process(&f_gyro_lp[i], pkt->gyro_dps[i]);
        }
    }
    else
    {
        for (uint8_t i = 0; i < 3U; i++)
        {
            out.acc_bp[i]  = Biquad_Hold(&f_acc_bp[i]);
            out.gyro_lp[i] = Biquad_Hold(&f_gyro_lp[i]);
        }
    }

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
    if (out.fsr_lp < cfg.rest_fsr_max_v)
        n_relaxed++;

    for (uint8_t i = 0; i < 3U; i++)
    {
        Rms_Add(&rms_tremor[i], out.acc_bp[i]);
        ZC_Update(&zc_tremor[i], out.acc_bp[i]);
    }
}

static void rest_finalize(HandMetrics_t *m)
{
    float    t_s = (float)n_used * TS_S;
    float    r, sum_sq = 0.0f, r_max = -1.0f;
    uint32_t zc = 0;

    m->rest_done         = 1;
    m->rest_relaxed_frac = (n_used > 0U) ? ((float)n_relaxed / (float)n_used) : 0.0f;

    /* RMS del vettore (somma delle potenze dei tre assi); la frequenza e' stimata
     * sull'asse con l'RMS maggiore, dove il rapporto segnale/rumore e' piu' alto */
    for (uint8_t i = 0; i < 3U; i++)
    {
        r = Rms_Get(&rms_tremor[i]);
        sum_sq += r * r;
        if (r > r_max)
        {
            r_max = r;
            zc    = zc_tremor[i].crossings;
        }
    }
    m->tremor_rms_g = sqrtf(sum_sq);

    /* f = attraversamenti / (2 T): ogni periodo contiene due attraversamenti */
    if ((zc >= 4U) && (t_s > 0.0f))
        m->tremor_freq_hz = (float)zc / (2.0f * t_s);
    else
        m->tremor_freq_hz = 0.0f;   /* troppo pochi attraversamenti: frequenza non definita */

    m->rest_valid = ((n_used > 0U) &&
                     (m->rest_relaxed_frac >= cfg.rest_min_relaxed_frac) &&
                     (invalid_fraction() <= cfg.max_invalid_frac)) ? 1U : 0U;
}


/* ===========================================================================
 * Prova 2: pinza isometrica e rilascio
 * ========================================================================= */
/* Memorizzazione dei segnali filtrati delle prove 2 e 3. Si memorizza anche il valore
 * mantenuto dei campioni con fault, per conservare la base dei tempi. */
static void store_sample(float lp, float aux)
{
    if (k < DSP_TAP_SAMPLES)
    {
        buf_lp[k]  = lp;
        buf_aux[k] = aux;
    }
}

static void pinch_finalize(HandMetrics_t *m)
{
    const uint32_t N   = DSP_PINCH_SAMPLES;
    const uint32_t cue = DSP_PINCH_CUE_SAMPLES;    /* campione del comando "RILASCIA" */
    uint32_t ip = DSP_WARMUP_SAMPLES, t_on, t90, t10, h0, h1;
    float p = 0.0f, L = 0.0f, l90, l10, l50;
    RmsAcc_t r;

    m->pinch_done   = 1;
    m->pinch_valid  = 0;
    m->pinch_hold_v = 0.0f;
    m->instab_rms_v = 0.0f;
    m->instab_pct   = 0.0f;
    m->latency_ms   = 0.0f;
    m->release_ms   = 0.0f;

    /* 1. Picco della forza filtrata nella fase di presa (prima del comando) */
    for (uint32_t i = DSP_WARMUP_SAMPLES; i < cue; i++)
    {
        if (buf_lp[i] > p)
        {
            p  = buf_lp[i];
            ip = i;
        }
    }
    m->pinch_peak_v = p;
    if (p < cfg.pinch_min_peak_v)
        return;                                 /* presa assente o troppo debole */

    /* 2. Livello di mantenimento: media degli ultimi 0.5 s prima del comando.
     *    E' il riferimento delle soglie: un calo lento della forza durante il mantenimento
     *    non viene scambiato per l'inizio del rilascio. */
    for (uint32_t i = cue - DSP_HOLD_REF_SAMPLES; i < cue; i++)
        L += buf_lp[i];
    L /= (float)DSP_HOLD_REF_SAMPLES;
    m->pinch_hold_v = L;
    if (L < cfg.pinch_min_peak_v)
        return;                                 /* presa non mantenuta fino al comando */

    l90 = 0.9f * L;
    l10 = 0.1f * L;
    l50 = 0.5f * L;

    /* Rilascio anticipato: al comando la forza e' gia' sotto il 90% del mantenimento */
    if (buf_lp[cue - 1U] < l90)
        return;

    /* 3. Inizio della presa: primo campione (andando indietro dal picco) sotto il 50% */
    t_on = ip;
    while ((t_on > DSP_WARMUP_SAMPLES) && (buf_lp[t_on - 1U] >= l50))
        t_on--;

    /* 4. Rilascio: primo campione dopo il comando sotto il 90%, poi primo campione sotto il 10%.
     *    Risoluzione temporale = Ts = 5 ms. */
    t90 = cue;
    while ((t90 < N) && (buf_lp[t90] >= l90))
        t90++;
    if (t90 >= N)
        return;                                 /* nessun rilascio entro la fine della prova */

    t10 = t90;
    while ((t10 < N) && (buf_lp[t10] >= l10))
        t10++;
    if (t10 >= N)
        return;                                 /* rilascio non completato entro la prova */

    m->latency_ms = (float)(t90 - cue) * TS_MS_F;   /* comando -> 90% */
    m->release_ms = (float)(t10 - t90) * TS_MS_F;   /* 90% -> 10%     */

    /* 5. Instabilita' isometrica: RMS 4-8 Hz nel mantenimento [t_on + 0.5 s, comando) */
    h0 = t_on + (uint32_t)(cfg.pinch_hold_skip_s * (float)NG_FS_HZ);
    h1 = cue;
    if ((h1 <= h0) || ((h1 - h0) < (uint32_t)(cfg.pinch_min_hold_s * (float)NG_FS_HZ)))
        return;                                 /* mantenimento troppo breve */

    Rms_Reset(&r);
    for (uint32_t i = h0; i < h1; i++)
        Rms_Add(&r, buf_aux[i]);
    m->instab_rms_v = Rms_Get(&r);
    m->instab_pct   = 100.0f * m->instab_rms_v / L;

    m->pinch_valid = (invalid_fraction() <= cfg.max_invalid_frac) ? 1U : 0U;
}


/* ===========================================================================
 * Prova 3: finger tapping
 * Analisi alla fine della prova sul segnale FSR memorizzato (teoria, p. 300-301):
 * soglia relativa sul segmento, picchi = massimi locali sopra soglia.
 * ========================================================================= */
static void tap_finalize(HandMetrics_t *m)
{
    const uint32_t start = DSP_WARMUP_SAMPLES;
    const uint32_t n     = DSP_TAP_SAMPLES - start;
    uint32_t from;
    float    th, range, vmax;

    m->tap_done    = 1;
    m->tap_count   = 0;
    m->tap_valid   = 0;
    m->tap_freq_hz = 0.0f;
    m->se_amp_pct  = 0.0f;
    m->se_vel_pct  = 0.0f;
    m->se_freq_pct = 0.0f;

    /* 1. Soglia relativa: th = TH * (max - min) + min */
    th = Peaks_RelThreshold(&buf_lp[start], n, cfg.tap_rel_th, &range);
    if (range < cfg.tap_min_range_v)
        return;                                 /* nessuna variazione di forza: nessun colpo */

    /* 2. Picchi: un picco per ogni contatto tra indice e pollice */
    n_taps = Peaks_Find(&buf_lp[start], n, th, (uint32_t)(cfg.tap_min_dist_ms / TS_MS_F),
                        tap_idx, DSP_MAX_TAPS);
    m->tap_count = n_taps;

    /* 3. Per ogni colpo: ampiezza = picco della forza; velocita' = massimo del giroscopio
     *    nel ciclo che termina con il colpo (dal colpo precedente a quello attuale).
     *    Il primo colpo non ha un ciclo completo prima di se': la sua velocita' non e' usata. */
    from = 0;
    for (uint16_t j = 0; j < n_taps; j++)
    {
        tap_amp[j] = buf_lp[start + tap_idx[j]];
        vmax = 0.0f;
        for (uint32_t i = from; i <= tap_idx[j]; i++)
            if (buf_aux[start + i] > vmax)
                vmax = buf_aux[start + i];
        tap_vel[j] = vmax;
        from = tap_idx[j];
    }

    /* Servono almeno 2*DSP_SE_N intervalli distinti (inizio e fine), cioe' 2*DSP_SE_N + 1 colpi */
    if (n_taps < (2U * DSP_SE_N + 1U))
        return;                                 /* colpi insufficienti per il Sequence Effect */

    /* 4. Frequenza media: (n - 1) intervalli tra il primo e l'ultimo colpo */
    m->tap_freq_hz = (float)(n_taps - 1U) / ((float)(tap_idx[n_taps - 1U] - tap_idx[0]) * TS_S);
    m->se_amp_pct  = sequence_effect(tap_amp, n_taps);
    m->se_vel_pct  = sequence_effect(&tap_vel[1], (uint16_t)(n_taps - 1U));
    m->se_freq_pct = freq_decrement(tap_idx, n_taps);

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

    if (m->se_freq_pct > se_max)
        se_max = m->se_freq_pct;                /* Sequence Effect: ampiezza, velocita' o frequenza */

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
        if ((m->latency_ms >= cfg.latency_alert_ms) || (m->release_ms >= cfg.release_alert_ms))
            m->alert_flags |= ALERT_SLOW_RELEASE;
        if (m->instab_pct >= cfg.instab_alert_pct)
            m->alert_flags |= ALERT_ISO_INSTAB;
        sum += level_up(m->latency_ms, cfg.score_latency_ms); n++;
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

    /* Filtri con linea di ritardo a zero; da qui elaborano tutti i campioni */
    Biquad_Init(&f_fsr_lp, &BQ_FSR_LP_15HZ);
    Biquad_Init(&f_fsr_bp, &BQ_FSR_BP_4_8HZ);
    for (uint8_t i = 0; i < 3U; i++)
    {
        Biquad_Init(&f_acc_bp[i],  &BQ_ACC_BP_4_6HZ);
        Biquad_Init(&f_gyro_lp[i], &BQ_GYRO_LP_10HZ);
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


    switch (test)
    {
        case TEST_REST:
            n_target = DSP_REST_SAMPLES;
            for (uint8_t i = 0; i < 3U; i++)
            {
                Rms_Reset(&rms_tremor[i]);
                ZC_Reset(&zc_tremor[i]);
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

    /* Prova 1: RMS e attraversamenti calcolati campione per campione, esclusi i primi 0.5 s
     * (avvio della prova). Prove 2 e 3: segnali memorizzati e analizzati alla fine. */
    switch (cur_test)
    {
        case TEST_REST:
            if (k >= DSP_WARMUP_SAMPLES)
                rest_update(sample_ok);
            break;
        case TEST_PINCH:
            store_sample(out.fsr_lp, out.fsr_bp);
            break;
        case TEST_TAPPING:
        default:
            store_sample(out.fsr_lp, out.gyro_mag);
            break;
    }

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
NG_Test_t     DSP_GetCurrentTest(void)  { return cur_test; }
NG_Hand_t     DSP_GetCurrentHand(void)  { return cur_hand; }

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
        rep->ai_instab_pct  = asym_index(R->instab_pct, L->instab_pct);
        rep->ai_latency_pct = asym_index(R->latency_ms, L->latency_ms);
        rep->ai_release_pct = asym_index(R->release_ms, L->release_ms);
    }
    if (R->tap_valid && L->tap_valid)
    {
        rep->ai_tap_freq_pct = asym_index(R->tap_freq_hz, L->tap_freq_hz);
        rep->diff_se_amp_pp  = R->se_amp_pct - L->se_amp_pct;
        rep->diff_se_vel_pp  = R->se_vel_pct - L->se_vel_pct;
        rep->diff_se_freq_pp = R->se_freq_pct - L->se_freq_pct;
    }

    if ((fabsf(rep->ai_tremor_pct)   >= cfg.asym_alert_pct) ||
        (fabsf(rep->ai_instab_pct)   >= cfg.asym_alert_pct) ||
        (fabsf(rep->ai_latency_pct)  >= cfg.asym_alert_pct) ||
        (fabsf(rep->ai_release_pct)  >= cfg.asym_alert_pct) ||
        (fabsf(rep->ai_tap_freq_pct) >= cfg.asym_alert_pct) ||
        (fabsf(rep->diff_se_amp_pp)  >= cfg.asym_alert_pct) ||
        (fabsf(rep->diff_se_vel_pp)  >= cfg.asym_alert_pct) ||
        (fabsf(rep->diff_se_freq_pp) >= cfg.asym_alert_pct))
        asym = 1;

    rep->alert_flags = (uint16_t)(R->alert_flags | L->alert_flags);
    if (asym)
        rep->alert_flags |= ALERT_ASYMMETRY;

    rep->score_global = (R->score > L->score) ? R->score : L->score;

    if (R->score > L->score)
        rep->more_affected = HAND_RIGHT;
    else if (L->score > R->score)
        rep->more_affected = HAND_LEFT;
    else
        rep->more_affected = -1;
}


/* ===========================================================================
 * CSV
 * ========================================================================= */

int DSP_FormatCsvHeader(char *buf, size_t len)
{
    return snprintf(buf, len,
        "idx,t_ms,test,hand,fsr_v,fsr_lp,fsr_bp,acc_mag,acc_bp_x,acc_bp_y,acc_bp_z,gyro_mag,flags\r\n");
}

int DSP_FormatCsvLine(char *buf, size_t len, const SensorPacket_t *pkt)
{
    return snprintf(buf, len, "%lu,%lu,%u,%u,%.4f,%.4f,%.5f,%.4f,%.5f,%.5f,%.5f,%.2f,%u\r\n",
                    (unsigned long)pkt->sample_index, (unsigned long)pkt->timestamp_ms,
                    (unsigned)cur_test, (unsigned)cur_hand,
                    (double)out.fsr_v, (double)out.fsr_lp, (double)out.fsr_bp, (double)out.acc_mag,
                    (double)out.acc_bp[0], (double)out.acc_bp[1], (double)out.acc_bp[2],
                    (double)out.gyro_mag, (unsigned)pkt->fault_flags);
}

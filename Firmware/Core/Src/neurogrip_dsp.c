/*
 * neurogrip_dsp.c
 *
 *  NeuroGrip - signal filtering, biomarkers of the 3 tests and alerts.
 */

#include <math.h>
#include <stdio.h>
#include <string.h>
#include "neurogrip_dsp.h"
#include "dsp_filters.h"

/* ---------------------------------------------------------------------------
 * Parameters (initial values to be tuned experimentally)
 * ------------------------------------------------------------------------- */

/* Alert thresholds, one per biomarker: alert if value >= threshold
 * (for the tapping frequency, alert if value < threshold) */
static const float alert_threshold[N_BIO] =
{
    0.010f,                                                     /* BIO_TREMOR   [g] */
    5.0f,                                                       /* BIO_INSTAB   [%] */
    300.0f,                                                     /* BIO_RELEASE  [ms] */
    2.5f,                                                       /* BIO_TAP_FREQ [Hz] */
    20.0f                                                       /* BIO_TAP_DECR [%] */
};
#define ASYMMETRY_PCT           30.0f                           /* Threshold of the right/left asymmetry index [%] */
#define MAX_INVALID_FRAC        0.10f                           /* Test invalid above 10% of lost samples */

/* Test 1 */
#define REST_FORCE_MAX_US       4.8f                            /* Below: no pressure (about 0.15 V at the divider) */
#define REST_RELAXED_MIN_PCT    90.0f                           /* Minimum percentage of relaxed hand */
#define TREMOR_F_MIN_HZ         3.5f                            /* Lower limit: 4 Hz minus 0.5 Hz tolerance */
#define TREMOR_F_MAX_HZ         6.5f                            /* Upper limit: 6 Hz plus 0.5 Hz tolerance */
#define TREMOR_PEAK_TH          0.5f                            /* Peak threshold: 50% of the range */

/* Test 2 */
#define PINCH_FORCE_MIN_US      17.9f                           /* Minimum force for a valid pinch (about 0.5 V) */
#define PINCH_REF_SAMPLES       (NG_FS_HZ / 2U)                 /* Reference for the release: last 0.5 s before the cue */

/* Test 3 */
#define TAP_FORCE_MIN_US        4.8f                            /* Minimum force of a contact (about 0.15 V) */
#define TAP_PEAK_TH             0.2f                            /* Peak threshold: 20% of the range */
#define TAP_SPEED_MIN_DPS       5.0f                            /* Minimum hand movement between two contacts [deg/s] */
#define TAP_N_MEAN              3U                              /* Taps averaged at the start and at the end */
#define MAX_PEAKS               125U                            /* Size of the peak arrays */

/* ---------------------------------------------------------------------------
 * Module state
 * ------------------------------------------------------------------------- */
static NG_DspState_t state    = DSP_IDLE;                       /* Processing state */
static NG_Hand_t     cur_hand = HAND_RIGHT;                     /* Hand under test */
static NG_Test_t     cur_test = TEST_NONE;                      /* Test in progress */
static uint32_t      k        = 0;                              /* Samples acquired in the test */
static uint32_t      n_target = 0;                              /* Expected samples */
static uint32_t      n_invalid = 0;                             /* Lost or faulty samples */
static uint32_t      n_relaxed = 0;                             /* Test 1: samples without pressure */
static uint32_t      last_index = 0;                            /* Number of the last sample */

static HandMetrics_t metrics[2];                                /* Results of both hands */
static DSP_Outputs_t out;                                       /* Latest filter outputs */

/* Filters: the coefficients are shared among the axes, the state is not */
static float32_t state_fsr_lp[2U * IIR_NUM_STAGES];             /* State of the force low-pass filter */
static float32_t state_fsr_bp[2U * IIR_NUM_STAGES];             /* State of the force band-pass filter */
static float32_t state_acc[3][2U * IIR_NUM_STAGES];             /* State of the acceleration filters */
static float32_t state_gyro[3][2U * IIR_NUM_STAGES];            /* State of the gyroscope filters */
static arm_biquad_cascade_df2T_instance_f32 iir_fsr_lp, iir_fsr_bp, iir_acc[3], iir_gyro[3];  /* Filter instances */

/* Signal window of the current test and detected peaks */
static float    window[3][DSP_TAP_SAMPLES];                     /* Up to 3 signals of 15 s */
static uint16_t peaks[MAX_PEAKS];                               /* Peak positions */
static float    tap_force[MAX_PEAKS];                           /* Force of each tap [uS] */
static float    tap_speed[MAX_PEAKS];                           /* Maximum hand speed before each tap [deg/s] */


/* ---------------------------------------------------------------------------
 * Helper functions
 * ------------------------------------------------------------------------- */

/* Magnitude of a 3-component vector */
static float magnitude(const float v[3])
{
    return sqrtf(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
}

/* Percentage decrease between the mean of the first and of the last TAP_N_MEAN values */
static float decrement(const float *x, uint16_t n)
{
    float first, last;

    arm_mean_f32(x, TAP_N_MEAN, &first);
    arm_mean_f32(&x[n - TAP_N_MEAN], TAP_N_MEAN, &last);
    return 100.0f * (first - last) / first;                     /* Decrease with respect to the initial value [%] */
}

/* One sample at a time through the filters. In case of a fault the filter is not updated
 * and the previous output remains valid. */
static void filter_packet(const SensorPacket_t *pkt)
{
    float gyro[3];

    out.fsr_v = pkt->fsr_voltage;                               /* FSR voltage for the CSV */

    if ((pkt->fault_flags & FAULT_MASK_FSR) == 0U)
    {
        /* Force: low-pass 15 Hz */
        arm_biquad_cascade_df2T_f32(&iir_fsr_lp, &pkt->fsr_conductance, &out.fsr_lp, IIR_INPUT_SIZE);
        /* Force: band-pass 4-8 Hz */
        arm_biquad_cascade_df2T_f32(&iir_fsr_bp, &pkt->fsr_conductance, &out.fsr_bp, IIR_INPUT_SIZE);
    }

    if ((pkt->fault_flags & FAULT_MASK_IMU) == 0U)
    {
        for (uint8_t i = 0; i < 3U; i++)
        {
            /* Acceleration: band-pass 4-6 Hz */
            arm_biquad_cascade_df2T_f32(&iir_acc[i], &pkt->accel_g[i], &out.acc_axis_bp[i], IIR_INPUT_SIZE);
            /* Gyroscope: band-pass 0.5-10 Hz */
            arm_biquad_cascade_df2T_f32(&iir_gyro[i], &pkt->gyro_dps[i], &gyro[i], IIR_INPUT_SIZE);
        }
        out.acc_mag  = magnitude(pkt->accel_g);
        out.acc_bp   = magnitude(out.acc_axis_bp);
        out.gyro_mag = magnitude(gyro);
    }
}

/* Saves the filtered signals needed by the current test */
static void window_store(void)
{
    if (cur_test == TEST_REST)
    {
        for (uint8_t i = 0; i < 3U; i++)
            window[i][k] = out.acc_axis_bp[i];
        if (out.fsr_lp < REST_FORCE_MAX_US)                     /* No pressure on the FSR */
            n_relaxed++;
    }
    else if (cur_test == TEST_PINCH)
    {
        window[0][k] = out.fsr_lp;
        window[1][k] = out.fsr_bp;
    }
    else                                                        /* Test 3: tapping */
    {
        window[0][k] = out.fsr_lp;
        window[1][k] = out.gyro_mag;
    }
}


/* ---------------------------------------------------------------------------
 * Test 1: rest tremor
 * ------------------------------------------------------------------------- */
static void rest_analyze(HandMetrics_t *m)
{
    const uint16_t n = DSP_REST_SAMPLES - DSP_SKIP_SAMPLES;
    float    rms[3], rms_max;
    uint32_t axis;                                              /* Axis with the highest RMS */
    uint16_t n_peaks;

    /* Amplitude: RMS in the 4-6 Hz band on the three axes */
    for (uint8_t i = 0; i < 3U; i++)
        arm_rms_f32(&window[i][DSP_SKIP_SAMPLES], n, &rms[i]);
    m->value[BIO_TREMOR] = magnitude(rms);                      /* Overall tremor amplitude [g] */

    /* Frequency: mean distance between the peaks on the axis with the largest oscillation */
    arm_max_f32(rms, 3, &rms_max, &axis);
    find_peaks(&window[axis][DSP_SKIP_SAMPLES], n, TREMOR_PEAK_TH, peaks, MAX_PEAKS, &n_peaks);
    if (n_peaks >= 2U)                                          /* At least one complete period */
        m->tremor_freq_hz = (float)((n_peaks - 1U) * NG_FS_HZ) / (float)(peaks[n_peaks - 1U] - peaks[0]);

    /* The test is valid only if the hand stayed relaxed */
    m->relaxed_pct = 100.0f * (float)n_relaxed / (float)DSP_REST_SAMPLES;
    m->valid[BIO_TREMOR] = (m->relaxed_pct >= REST_RELAXED_MIN_PCT);
}


/* ---------------------------------------------------------------------------
 * Test 2: pinch and release
 * ------------------------------------------------------------------------- */
static void pinch_analyze(HandMetrics_t *m)
{
    const float   *force    = window[0];
    const float   *force_bp = window[1];
    const uint32_t i_hold   = PINCH_HOLD_MS / NG_TS_MS;         /* Start index of the holding phase (4 s) */
    const uint32_t i_rel    = PINCH_RELEASE_MS / NG_TS_MS;      /* Index of the RELEASE cue (7 s) */
    uint32_t i10, i90;                                          /* Indices at 10% and 90% of the force */
    float mean, rms;
    float ref;                                                  /* Force just before the release cue [uS] */

    arm_mean_f32(&force[i_hold], i_rel - i_hold, &mean);
    m->pinch_force_us = mean;
    if ((mean < PINCH_FORCE_MIN_US) || (force[i_rel] < 0.5f * mean))  /* Weak pinch or early release */
        return;

    /* Instability: 4-8 Hz oscillation as a percentage of the mean force */
    arm_rms_f32(&force_bp[i_hold], i_rel - i_hold, &rms);
    m->value[BIO_INSTAB] = 100.0f * rms / mean;                 /* Instability [% of the mean force] */
    m->valid[BIO_INSTAB] = 1;

    /* Release time from 90% to 10% of the force held just before the cue. The mean of the whole holding
     * phase is not used: if the force slowly decreases, it would overestimate the release time. */
    arm_mean_f32(&force[i_rel - PINCH_REF_SAMPLES], PINCH_REF_SAMPLES, &ref);

    /* First sample below 10% after the "RELEASE" cue... */
    i10 = i_rel;
    while ((i10 < DSP_PINCH_SAMPLES) && (force[i10] >= 0.1f * ref))
        i10++;
    if (i10 == DSP_PINCH_SAMPLES)
        return;                                                 /* The hand was not opened within the test */

    /* ...and, going backwards, last sample above 90% */
    i90 = i10;
    while ((i90 > i_hold) && (force[i90] < 0.9f * ref))
        i90--;
    m->value[BIO_RELEASE] = (float)((i10 - i90) * NG_TS_MS);    /* Release time [ms] */
    m->valid[BIO_RELEASE] = 1;
}


/* ---------------------------------------------------------------------------
 * Test 3: finger tapping
 * ------------------------------------------------------------------------- */
static void tapping_analyze(HandMetrics_t *m)
{
    const uint16_t n     = TAP_STOP_MS / NG_TS_MS - DSP_SKIP_SAMPLES;  /* Up to "STOP" */
    const float   *force = &window[0][DSP_SKIP_SAMPLES];        /* Force, excluding the first 0.5 s */
    const float   *speed = &window[1][DSP_SKIP_SAMPLES];        /* Speed, excluding the first 0.5 s */
    uint32_t start = 0, index;
    uint16_t n_peaks, n_taps = 0;
    float    max;

    arm_max_f32(force, n, &max, &index);
    if (max < TAP_FORCE_MIN_US)
        return;                                                 /* No contact */

    /* One tap = a force peak (FSR) accompanied by a movement of the hand (gyroscope on the back of the hand) */
    find_peaks(force, n, TAP_PEAK_TH, peaks, MAX_PEAKS, &n_peaks);
    for (uint16_t i = 0; i < n_peaks; i++)
    {
        arm_max_f32(&speed[start], peaks[i] - start + 1U, &max, &index);
        start = peaks[i];
        if (max >= TAP_SPEED_MIN_DPS)
        {
            tap_force[n_taps] = force[peaks[i]];
            tap_speed[n_taps] = max;
            n_taps++;
        }
    }
    m->tap_count = n_taps;
    if (n_taps < 2U * TAP_N_MEAN)
        return;                                                 /* Not enough taps for the decrement */

    /* Taps per second over the whole window: pauses lower the frequency */
    m->value[BIO_TAP_FREQ] = (float)(n_taps * NG_FS_HZ) / (float)n;
    m->valid[BIO_TAP_FREQ] = 1;

    m->decr_force_pct = decrement(tap_force, n_taps);
    m->decr_speed_pct = decrement(tap_speed, n_taps);
    /* Larger of the two decreases, not below 0 */
    m->value[BIO_TAP_DECR] = fmaxf(fmaxf(m->decr_force_pct, m->decr_speed_pct), 0.0f);
    m->valid[BIO_TAP_DECR] = 1;
}


/* ---------------------------------------------------------------------------
 * Alerts: comparison of each biomarker with its threshold
 * ------------------------------------------------------------------------- */
static void set_alerts(HandMetrics_t *m)
{
    for (uint8_t i = 0; i < N_BIO; i++)
    {
        uint8_t over = (m->value[i] >= alert_threshold[i]);

        if (i == BIO_TAP_FREQ)
            over = !over;                                       /* Here the low value is abnormal */
        if ((i == BIO_TREMOR) &&
            ((m->tremor_freq_hz < TREMOR_F_MIN_HZ) || (m->tremor_freq_hz > TREMOR_F_MAX_HZ)))
            over = 0;                                           /* Oscillation outside the tremor band */

        m->alert[i] = m->valid[i] && over;
    }
}


/* ---------------------------------------------------------------------------
 * API
 * ------------------------------------------------------------------------- */

void DSP_Init(void)
{
    memset(metrics, 0, sizeof(metrics));
    memset(&out, 0, sizeof(out));
    state = DSP_IDLE;

    arm_biquad_cascade_df2T_init_f32(&iir_fsr_lp, IIR_NUM_STAGES, COEFF_FSR_LP, state_fsr_lp);
    arm_biquad_cascade_df2T_init_f32(&iir_fsr_bp, IIR_NUM_STAGES, COEFF_FSR_BP, state_fsr_bp);
    for (uint8_t i = 0; i < 3U; i++)
    {
        arm_biquad_cascade_df2T_init_f32(&iir_acc[i], IIR_NUM_STAGES, COEFF_ACC_BP, state_acc[i]);
        arm_biquad_cascade_df2T_init_f32(&iir_gyro[i], IIR_NUM_STAGES, COEFF_GYRO_BP, state_gyro[i]);
    }
}

void DSP_StartTest(NG_Hand_t hand, NG_Test_t test)
{
    HandMetrics_t *m = &metrics[hand];

    cur_hand  = hand;
    cur_test  = test;
    k         = 0;
    n_invalid = 0;
    n_relaxed = 0;

    /* Clears the results of any previous attempt of the same test */
    if (test == TEST_REST)
    {
        n_target = DSP_REST_SAMPLES;
        m->valid[BIO_TREMOR] = 0;
        m->relaxed_pct = 0.0f;
        m->tremor_freq_hz = 0.0f;
    }
    else if (test == TEST_PINCH)
    {
        n_target = DSP_PINCH_SAMPLES;
        m->valid[BIO_INSTAB]  = 0;
        m->valid[BIO_RELEASE] = 0;
    }
    else                                                        /* Test 3: tapping */
    {
        n_target = DSP_TAP_SAMPLES;
        m->valid[BIO_TAP_FREQ] = 0;
        m->valid[BIO_TAP_DECR] = 0;
        m->tap_count = 0;
    }
    state = DSP_RUNNING;
}

void DSP_AbortTest(void)
{
    if (state == DSP_RUNNING)
        state = DSP_IDLE;
}

NG_DspState_t DSP_ProcessPacket(const SensorPacket_t *pkt)
{
    HandMetrics_t *m = &metrics[cur_hand];
    uint16_t fault_mask = FAULT_MASK_FSR | FAULT_MASK_IMU;

    filter_packet(pkt);                                         /* Filters always active */

    if (state != DSP_RUNNING)
        return state;

    /* Invalid samples: lost (index jump) or with a faulty sensor */
    if ((k > 0U) && (pkt->sample_index > last_index + 1U))
        n_invalid += pkt->sample_index - last_index - 1U;
    last_index = pkt->sample_index;

    if (cur_test == TEST_PINCH)
        fault_mask = FAULT_MASK_FSR;                            /* Test 2 only uses the FSR */
    if (pkt->fault_flags & fault_mask)
        n_invalid++;

    window_store();
    k++;

    if (k == n_target)
    {
        if ((float)n_invalid <= MAX_INVALID_FRAC * (float)n_target)
        {
            if (cur_test == TEST_REST)
                rest_analyze(m);
            else if (cur_test == TEST_PINCH)
                pinch_analyze(m);
            else                                                /* Test 3: tapping */
                tapping_analyze(m);
        }
        set_alerts(m);
        state = DSP_DONE;
    }
    return state;
}

NG_DspState_t DSP_GetState(void)
{
    return state;
}

uint32_t DSP_GetInvalidSamples(void)
{
    return n_invalid;
}

const HandMetrics_t *DSP_GetHandMetrics(NG_Hand_t hand)
{
    return &metrics[hand];
}

const DSP_Outputs_t *DSP_GetOutputs(void)
{
    return &out;
}

/* Asymmetry: a biomarker beyond the threshold in at least one hand and an asymmetry index of at least
 * ASYMMETRY_PCT. Index = 100 * |R - L| / (R + L): 30% means that one value is about 1.9 times the other.
 * The decrement is excluded because it is already a percentage difference. */
void DSP_BuildReport(DiagnosticReport_t *rep)
{
    const HandMetrics_t *r = &metrics[HAND_RIGHT];
    const HandMetrics_t *l = &metrics[HAND_LEFT];

    rep->hand[HAND_RIGHT] = *r;
    rep->hand[HAND_LEFT]  = *l;
    rep->asymmetry = 0;

    for (uint8_t i = 0; i < BIO_TAP_DECR; i++)
    {
        if (r->valid[i] && l->valid[i] && (r->alert[i] || l->alert[i]))
        {
            float index = 100.0f * fabsf(r->value[i] - l->value[i]) / (r->value[i] + l->value[i]);
            if (index >= ASYMMETRY_PCT)
                rep->asymmetry = 1;
        }
    }
}


/* ---------------------------------------------------------------------------
 * CSV
 * ------------------------------------------------------------------------- */

int DSP_FormatCsvHeader(char *buf, size_t len)
{
    return snprintf(buf, len, "idx,t_ms,test,hand,fsr_v,fsr_lp,fsr_bp,acc_mag,acc_bp,gyro_mag,flags\r\n");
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

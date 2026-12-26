/*
 * neurogrip_dsp.c
 *
 *  NeuroGrip - signal filtering, biomarkers of the 3 tests and alerts.
 */

#include <math.h>                                               /* sqrtf, fabsf, fmaxf */
#include <stdio.h>                                              /* snprintf */
#include <string.h>                                             /* memset */
#include "neurogrip_dsp.h"                                      /* Module interface */
#include "dsp_filters.h"                                        /* Coefficients and find_peaks */

/* ---------------------------------------------------------------------------
 * Parameters (initial values to be tuned experimentally)
 * ------------------------------------------------------------------------- */

/* Alert thresholds, one per biomarker: alert if value >= threshold
 * (for the tapping frequency, alert if value < threshold) */
static const float alert_threshold[N_BIO] =                     /* Thresholds in NG_Bio_t order */
{
    0.010f,                                                     /* BIO_TREMOR   [g] */
    5.0f,                                                       /* BIO_INSTAB   [%] */
    300.0f,                                                     /* BIO_RELEASE  [ms] */
    2.5f,                                                       /* BIO_TAP_FREQ [Hz] */
    20.0f                                                       /* BIO_TAP_DECR [%] */
};
#define ASYMMETRY_PCT           30.0f                           /* Relative right/left difference */
#define MAX_INVALID_FRAC        0.10f                           /* Test invalid above 10% of lost samples */

/* Test 1 */
#define REST_FORCE_MAX_US       4.8f                            /* Below: no pressure (about 0.15 V) */
#define REST_RELAXED_MIN_PCT    90.0f                           /* Minimum percentage of relaxed hand */
#define TREMOR_F_MIN_HZ         3.5f                            /* Lower limit: 4 Hz minus 0.5 Hz tolerance */
#define TREMOR_F_MAX_HZ         6.5f                            /* Upper limit: 6 Hz plus 0.5 Hz tolerance */
#define TREMOR_PEAK_TH          0.5f                            /* Peak threshold: 50% of the range */

/* Test 2 */
#define PINCH_FORCE_MIN_US      17.9f                           /* Minimum force for a valid pinch (about 0.5 V) */

/* Test 3 */
#define TAP_FORCE_MIN_US        4.8f                            /* Minimum force of a contact (about 0.15 V) */
#define TAP_PEAK_TH             0.2f                            /* Peak threshold: 20% of the range */
#define TAP_SPEED_MIN_DPS       5.0f                            /* Minimum movement between two contacts */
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
static float    tap_speed[MAX_PEAKS];                           /* Speed of each tap [deg/s] */


/* ---------------------------------------------------------------------------
 * Helper functions
 * ------------------------------------------------------------------------- */

static float magnitude(const float v[3])                        /* Magnitude of a 3-component vector */
{
    return sqrtf(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);      /* Square root of the sum of squares */
}

/* Percentage decrease between the mean of the first and of the last TAP_N_MEAN values */
static float decrement(const float *x, uint16_t n)              /* Decrement calculation */
{
    float first, last;                                          /* Initial and final means */

    arm_mean_f32(x, TAP_N_MEAN, &first);                        /* Mean of the first 3 values */
    arm_mean_f32(&x[n - TAP_N_MEAN], TAP_N_MEAN, &last);        /* Mean of the last 3 values */
    return 100.0f * (first - last) / first;                     /* Decrease with respect to the initial value [%] */
}

/* One sample at a time through the filters. In case of a fault the filter is not updated
 * and the previous output remains valid. */
static void filter_packet(const SensorPacket_t *pkt)            /* Filtering of one sample */
{
    float gyro[3];                                              /* Filtered angular velocity */

    out.fsr_v = pkt->fsr_voltage;                               /* FSR voltage for the CSV */

    if ((pkt->fault_flags & FAULT_MASK_FSR) == 0U)              /* Valid FSR data */
    {
        /* Force: low-pass 15 Hz */
        arm_biquad_cascade_df2T_f32(&iir_fsr_lp, &pkt->fsr_conductance, &out.fsr_lp, IIR_INPUT_SIZE);
        /* Force: band-pass 4-8 Hz */
        arm_biquad_cascade_df2T_f32(&iir_fsr_bp, &pkt->fsr_conductance, &out.fsr_bp, IIR_INPUT_SIZE);
    }

    if ((pkt->fault_flags & FAULT_MASK_IMU) == 0U)              /* Valid IMU data */
    {
        for (uint8_t i = 0; i < 3U; i++)                        /* For each of the 3 axes */
        {
            /* Acceleration:  band-pass 4-6 Hz */
            arm_biquad_cascade_df2T_f32(&iir_acc[i], &pkt->accel_g[i], &out.acc_axis_bp[i], IIR_INPUT_SIZE);
            /* Gyroscope: band-pass 0.5-10 Hz */
            arm_biquad_cascade_df2T_f32(&iir_gyro[i], &pkt->gyro_dps[i], &gyro[i], IIR_INPUT_SIZE);
        }
        out.acc_mag  = magnitude(pkt->accel_g);                 /* Acceleration magnitude */
        out.acc_bp   = magnitude(out.acc_axis_bp);              /* Magnitude of the filtered acceleration */
        out.gyro_mag = magnitude(gyro);                         /* Magnitude of the filtered speed */
    }
}

/* Saves the filtered signals needed by the current test */
static void window_store(void)                                  /* Saves the sample in the window */
{
    if (cur_test == TEST_REST)                                  /* Test 1: rest */
    {
        for (uint8_t i = 0; i < 3U; i++)                        /* For each of the 3 axes */
            window[i][k] = out.acc_axis_bp[i];                  /* Saves the filtered acceleration */
        if (out.fsr_lp < REST_FORCE_MAX_US)                     /* No pressure on the FSR */
            n_relaxed++;                                        /* Counts the relaxed sample */
    }
    else if (cur_test == TEST_PINCH)                            /* Test 2: pinch */
    {
        window[0][k] = out.fsr_lp;                              /* Saves the force */
        window[1][k] = out.fsr_bp;                              /* Saves the force oscillation */
    }
    else                                                        /* Test 3: tapping */
    {
        window[0][k] = out.fsr_lp;                              /* Saves the force */
        window[1][k] = out.gyro_mag;                            /* Saves the angular velocity */
    }
}


/* ---------------------------------------------------------------------------
 * Test 1: rest tremor
 * ------------------------------------------------------------------------- */
static void rest_analyze(HandMetrics_t *m)                      /* Test 1 analysis */
{
    const uint16_t n = DSP_REST_SAMPLES - DSP_SKIP_SAMPLES;     /* Analyzed samples (9.5 s) */
    float    rms[3], rms_max;                                   /* RMS per axis and maximum value */
    uint32_t axis;                                              /* Axis with the highest RMS */
    uint16_t n_peaks;                                           /* Number of peaks */

    /* Amplitude: RMS in the 4-6 Hz band on the three axes */
    for (uint8_t i = 0; i < 3U; i++)                            /* For each of the 3 axes */
        arm_rms_f32(&window[i][DSP_SKIP_SAMPLES], n, &rms[i]);  /* RMS of the filtered acceleration */
    m->value[BIO_TREMOR] = magnitude(rms);                      /* Overall tremor amplitude [g] */

    /* Frequency: mean distance between the peaks on the axis with the largest oscillation */
    arm_max_f32(rms, 3, &rms_max, &axis);                       /* Selects the dominant axis */
    /* Finds the peaks on the dominant axis */
    find_peaks(&window[axis][DSP_SKIP_SAMPLES], n, TREMOR_PEAK_TH, peaks, MAX_PEAKS, &n_peaks);
    if (n_peaks >= 2U)                                          /* At least one complete period */
        /* Number of periods / duration [Hz] */
        m->tremor_freq_hz = (float)((n_peaks - 1U) * NG_FS_HZ) / (float)(peaks[n_peaks - 1U] - peaks[0]);

    /* The test is valid only if the hand stayed relaxed */
    m->relaxed_pct = 100.0f * (float)n_relaxed / (float)DSP_REST_SAMPLES;  /* Time without pressure [%] */
    m->valid[BIO_TREMOR] = (m->relaxed_pct >= REST_RELAXED_MIN_PCT);  /* Valid if relaxed for at least 90% of the time */
}


/* ---------------------------------------------------------------------------
 * Test 2: pinch and release
 * ------------------------------------------------------------------------- */
static void pinch_analyze(HandMetrics_t *m)                     /* Test 2 analysis */
{
    const float   *force    = window[0];                        /* Filtered force */
    const float   *force_bp = window[1];                        /* Force oscillation */
    const uint32_t i_hold   = PINCH_HOLD_MS / NG_TS_MS;         /* Start index of the holding phase (4 s) */
    const uint32_t i_rel    = PINCH_RELEASE_MS / NG_TS_MS;      /* Index of the RILASCIA (release) cue (7 s) */
    uint32_t i10, i90;                                          /* Indices at 10% and 90% of the force */
    float mean, rms;                                            /* Mean force and oscillation RMS */

    /* Mean force in the holding phase (from 4 s to 7 s) */
    arm_mean_f32(&force[i_hold], i_rel - i_hold, &mean);        /* Mean force between 4 s and 7 s */
    m->pinch_force_us = mean;                                   /* Saves the mean force */
    if ((mean < PINCH_FORCE_MIN_US) || (force[i_rel] < 0.5f * mean))  /* Weak pinch or early release */
        return;                                                 /* Pinch too weak or released too early */

    /* Instability: 4-8 Hz oscillation as a percentage of the mean force */
    arm_rms_f32(&force_bp[i_hold], i_rel - i_hold, &rms);       /* RMS of the 4-8 Hz oscillation */
    m->value[BIO_INSTAB] = 100.0f * rms / mean;                 /* Instability [% of the mean force] */
    m->valid[BIO_INSTAB] = 1;                                   /* Valid measurement */

    /* Release: first sample below 10% after "RILASCIA" (release)... */
    i10 = i_rel;                                                /* Starts from the RILASCIA (release) cue */
    while ((i10 < DSP_PINCH_SAMPLES) && (force[i10] >= 0.1f * mean))  /* Force still above 10% */
        i10++;                                                  /* Moves forward by one sample */
    if (i10 == DSP_PINCH_SAMPLES)                               /* End of the window reached */
        return;                                                 /* The hand was not opened within the test */

    /* ...and, going backwards, last sample above 90% */
    i90 = i10;                                                  /* Starts from the 10% point */
    while ((i90 > i_hold) && (force[i90] < 0.9f * mean))        /* Force still below 90% */
        i90--;                                                  /* Moves back by one sample */
    m->value[BIO_RELEASE] = (float)((i10 - i90) * NG_TS_MS);    /* Release time [ms] */
    m->valid[BIO_RELEASE] = 1;                                  /* Valid measurement */
}


/* ---------------------------------------------------------------------------
 * Test 3: finger tapping
 * ------------------------------------------------------------------------- */
static void tapping_analyze(HandMetrics_t *m)                   /* Test 3 analysis */
{
    const uint16_t n     = TAP_STOP_MS / NG_TS_MS - DSP_SKIP_SAMPLES;  /* Up to "STOP" */
    const float   *force = &window[0][DSP_SKIP_SAMPLES];        /* Force, excluding the first 0.5 s */
    const float   *speed = &window[1][DSP_SKIP_SAMPLES];        /* Speed, excluding the first 0.5 s */
    uint32_t start = 0, index;                                  /* Start of the interval and index of the maximum */
    uint16_t n_peaks, n_taps = 0;                               /* Peaks found and accepted taps */
    float    max;                                               /* Maximum value */

    arm_max_f32(force, n, &max, &index);                        /* Maximum force of the test */
    if (max < TAP_FORCE_MIN_US)                                 /* Force below the minimum */
        return;                                                 /* No contact */

    /* One tap = a force peak preceded by a finger movement (gyroscope) */
    find_peaks(force, n, TAP_PEAK_TH, peaks, MAX_PEAKS, &n_peaks);  /* Finds the force peaks */
    for (uint16_t i = 0; i < n_peaks; i++)                      /* For each peak */
    {
        arm_max_f32(&speed[start], peaks[i] - start + 1U, &max, &index);  /* Maximum speed since the previous peak */
        start = peaks[i];                                       /* Updates the start of the interval */
        if (max >= TAP_SPEED_MIN_DPS)                           /* Sufficient movement */
        {
            tap_force[n_taps] = force[peaks[i]];                /* Saves the tap force */
            tap_speed[n_taps] = max;                            /* Saves the tap speed */
            n_taps++;                                           /* Counts the tap */
        }
    }
    m->tap_count = n_taps;                                      /* Saves the number of taps */
    if (n_taps < 2U * TAP_N_MEAN)                               /* Fewer than 6 taps */
        return;                                                 /* Not enough taps for the decrement */

    /* Taps per second over the whole window: pauses lower the frequency */
    m->value[BIO_TAP_FREQ] = (float)(n_taps * NG_FS_HZ) / (float)n;  /* Taps / window duration [Hz] */
    m->valid[BIO_TAP_FREQ] = 1;                                 /* Valid measurement */

    m->decr_force_pct = decrement(tap_force, n_taps);           /* Force decrease [%] */
    m->decr_speed_pct = decrement(tap_speed, n_taps);           /* Speed decrease [%] */
    /* Larger decrease, not below 0 */
    m->value[BIO_TAP_DECR] = fmaxf(fmaxf(m->decr_force_pct, m->decr_speed_pct), 0.0f);
    m->valid[BIO_TAP_DECR] = 1;                                 /* Valid measurement */
}


/* ---------------------------------------------------------------------------
 * Alerts: comparison of each biomarker with its threshold
 * ------------------------------------------------------------------------- */
static void set_alerts(HandMetrics_t *m)                        /* Alert calculation for one hand */
{
    for (uint8_t i = 0; i < N_BIO; i++)                         /* For each biomarker */
    {
        uint8_t over = (m->value[i] >= alert_threshold[i]);     /* 1 = threshold reached or exceeded */

        if (i == BIO_TAP_FREQ)                                  /* Tapping frequency */
            over = !over;                                       /* Here the low value is abnormal */
        if ((i == BIO_TREMOR) &&                                /* Tremor */
            /* Frequency outside 3.5-6.5 Hz */
            ((m->tremor_freq_hz < TREMOR_F_MIN_HZ) || (m->tremor_freq_hz > TREMOR_F_MAX_HZ)))
            over = 0;                                           /* Oscillation outside the tremor band */

        m->alert[i] = m->valid[i] && over;                      /* Alert only if the measurement is valid */
    }
}


/* ---------------------------------------------------------------------------
 * API
 * ------------------------------------------------------------------------- */

void DSP_Init(void)                                             /* Module initialization */
{
    memset(metrics, 0, sizeof(metrics));                        /* Clears the results */
    memset(&out, 0, sizeof(out));                               /* Clears the filter outputs */
    state = DSP_IDLE;                                           /* No test in progress */

    /* Force low-pass */
    arm_biquad_cascade_df2T_init_f32(&iir_fsr_lp, IIR_NUM_STAGES, COEFF_FSR_LP, state_fsr_lp);
    /* Force band-pass */
    arm_biquad_cascade_df2T_init_f32(&iir_fsr_bp, IIR_NUM_STAGES, COEFF_FSR_BP, state_fsr_bp);
    for (uint8_t i = 0; i < 3U; i++)                            /* For each of the 3 axes */
    {
        /* Acceleration band-pass */
        arm_biquad_cascade_df2T_init_f32(&iir_acc[i], IIR_NUM_STAGES, COEFF_ACC_BP, state_acc[i]);
        /* Gyroscope band-pass */
        arm_biquad_cascade_df2T_init_f32(&iir_gyro[i], IIR_NUM_STAGES, COEFF_GYRO_BP, state_gyro[i]);
    }
}

void DSP_StartTest(NG_Hand_t hand, NG_Test_t test)              /* Test start */
{
    HandMetrics_t *m = &metrics[hand];                          /* Results of the selected hand */

    cur_hand  = hand;                                           /* Stores the hand */
    cur_test  = test;                                           /* Stores the test */
    k         = 0;                                              /* Clears the acquired samples */
    n_invalid = 0;                                              /* Clears the invalid samples */
    n_relaxed = 0;                                              /* Clears the relaxed samples */

    /* Clears the results of any previous attempt of the same test */
    if (test == TEST_REST)                                      /* Test 1: rest */
    {
        n_target = DSP_REST_SAMPLES;                            /* Duration: 10 s */
        m->valid[BIO_TREMOR] = 0;                               /* Tremor not valid yet */
        m->relaxed_pct = 0.0f;                                  /* Clears the relaxed time */
        m->tremor_freq_hz = 0.0f;                               /* Clears the frequency */
    }
    else if (test == TEST_PINCH)                                /* Test 2: pinch */
    {
        n_target = DSP_PINCH_SAMPLES;                           /* Duration: 10 s */
        m->valid[BIO_INSTAB]  = 0;                              /* Instability not valid yet */
        m->valid[BIO_RELEASE] = 0;                              /* Release not valid yet */
    }
    else                                                        /* Test 3: tapping */
    {
        n_target = DSP_TAP_SAMPLES;                             /* Duration: 15 s */
        m->valid[BIO_TAP_FREQ] = 0;                             /* Frequency not valid yet */
        m->valid[BIO_TAP_DECR] = 0;                             /* Decrement not valid yet */
        m->tap_count = 0;                                       /* Clears the number of taps */
    }
    state = DSP_RUNNING;                                        /* Test in progress */
}

void DSP_AbortTest(void)                                        /* Test interruption */
{
    if (state == DSP_RUNNING)                                   /* Only if a test is in progress */
        state = DSP_IDLE;                                       /* Back to idle */
}

NG_DspState_t DSP_ProcessPacket(const SensorPacket_t *pkt)      /* Processing of one sample */
{
    HandMetrics_t *m = &metrics[cur_hand];                      /* Results of the hand under test */
    uint16_t fault_mask = FAULT_MASK_FSR | FAULT_MASK_IMU;      /* Faults that invalidate the sample */

    filter_packet(pkt);                                         /* Filters always active */

    if (state != DSP_RUNNING)                                   /* No test in progress */
        return state;                                           /* Stops after filtering */

    /* Invalid samples: lost (index jump) or with a faulty sensor */
    if ((k > 0U) && (pkt->sample_index > last_index + 1U))      /* Jump in the numbering */
        n_invalid += pkt->sample_index - last_index - 1U;       /* Counts the lost samples */
    last_index = pkt->sample_index;                             /* Stores the sample number */

    if (cur_test == TEST_PINCH)                                 /* Test 2: pinch */
        fault_mask = FAULT_MASK_FSR;                            /* Test 2 only uses the FSR */
    if (pkt->fault_flags & fault_mask)                          /* Fault of a sensor in use */
        n_invalid++;                                            /* Counts the invalid sample */

    window_store();                                             /* Saves the filtered signals */
    k++;                                                        /* Increments the acquired samples */

    if (k == n_target)                                          /* Test duration reached */
    {
        if ((float)n_invalid <= MAX_INVALID_FRAC * (float)n_target)  /* Invalid samples within 10% */
        {
            if (cur_test == TEST_REST)                          /* Test 1: rest */
                rest_analyze(m);                                /* Computes tremor and frequency */
            else if (cur_test == TEST_PINCH)                    /* Test 2: pinch */
                pinch_analyze(m);                               /* Computes instability and release */
            else                                                /* Test 3: tapping */
                tapping_analyze(m);                             /* Computes frequency and decrement */
        }
        set_alerts(m);                                          /* Compares the values with the thresholds */
        state = DSP_DONE;                                       /* Results ready */
    }
    return state;                                               /* Returns the state */
}

NG_DspState_t DSP_GetState(void)                                /* State getter */
{
    return state;                                               /* Returns the state */
}

uint32_t DSP_GetInvalidSamples(void)                            /* Invalid sample getter */
{
    return n_invalid;                                           /* Returns the count */
}

const HandMetrics_t *DSP_GetHandMetrics(NG_Hand_t hand)         /* Results getter for one hand */
{
    return &metrics[hand];                                      /* Read-only pointer */
}

const DSP_Outputs_t *DSP_GetOutputs(void)                       /* Filter output getter */
{
    return &out;                                                /* Read-only pointer */
}

/* Asymmetry: a biomarker beyond the threshold in at least one hand and right and left values that
 * differ by at least ASYMMETRY_PCT. Index = 100 * |R - L| / (R + L).
 * The decrement is excluded because it is already a percentage difference. */
void DSP_BuildReport(DiagnosticReport_t *rep)                   /* Final report preparation */
{
    const HandMetrics_t *r = &metrics[HAND_RIGHT];              /* Right hand results */
    const HandMetrics_t *l = &metrics[HAND_LEFT];               /* Left hand results */

    rep->hand[HAND_RIGHT] = *r;                                 /* Copies the right hand results */
    rep->hand[HAND_LEFT]  = *l;                                 /* Copies the left hand results */
    rep->asymmetry = 0;                                         /* No initial asymmetry */

    for (uint8_t i = 0; i < BIO_TAP_DECR; i++)                  /* All biomarkers except the decrement */
    {
        if (r->valid[i] && l->valid[i] && (r->alert[i] || l->alert[i]))  /* Valid measurements and at least one alert */
        {
            /* Asymmetry index [%] */
            float index = 100.0f * fabsf(r->value[i] - l->value[i]) / (r->value[i] + l->value[i]);
            if (index >= ASYMMETRY_PCT)                         /* Difference of 30% or more */
                rep->asymmetry = 1;                             /* Reports the asymmetry */
        }
    }
}


/* ---------------------------------------------------------------------------
 * CSV
 * ------------------------------------------------------------------------- */

int DSP_FormatCsvHeader(char *buf, size_t len)                  /* CSV file header */
{
    /* Column names */
    return snprintf(buf, len, "idx,t_ms,test,hand,fsr_v,fsr_lp,fsr_bp,acc_mag,acc_bp,gyro_mag,flags\r\n");
}

int DSP_FormatCsvLine(char *buf, size_t len, const SensorPacket_t *pkt)  /* CSV row of one sample */
{
    return snprintf(buf, len, "%lu,%lu,%u,%u,%.4f,%.2f,%.3f,%.4f,%.5f,%.2f,%u\r\n",  /* Format of the 11 columns */
                    /* Sample number and time */
                    (unsigned long)pkt->sample_index, (unsigned long)pkt->timestamp_ms,
                    (unsigned)cur_test, (unsigned)cur_hand,     /* Test and hand */
                    out.fsr_v, out.fsr_lp, out.fsr_bp,          /* Voltage and filtered force */
                    out.acc_mag, out.acc_bp, out.gyro_mag,      /* Acceleration and angular velocity */
                    (unsigned)pkt->fault_flags);                /* Fault codes */
}

/*
 * neurogrip_dsp.h
 *
 *  NeuroGrip - signal filtering, biomarkers of the 3 tests and alerts.
 *
 *  Processing chain (as seen in class): filtering -> window -> feature extraction -> thresholds.
 *
 *  Usage:
 *   1. DSP_Init()
 *   2. DSP_StartTest(hand, test)
 *   3. DSP_ProcessPacket(&pkt) at every sample, until it returns DSP_DONE
 *   4. after the 3 tests on both hands: DSP_BuildReport(&report)
 *
 *  WARNING: the thresholds are initial values to be tuned with experimental tests.
 *  The result is indicative and is not equivalent to an MDS-UPDRS assessment.
 */

#ifndef INC_NEUROGRIP_DSP_H_                                    /* Multiple inclusion guard */
#define INC_NEUROGRIP_DSP_H_                                    /* Marks the file as already included */

#include <stdint.h>                                             /* Fixed-width integer types */
#include <stddef.h>                                             /* size_t type */
#include "neurogrip_types.h"                                    /* SensorPacket_t, fs and Ts */

/* Test duration [samples] */
#define DSP_REST_SAMPLES        (10U * NG_FS_HZ)                /* Test 1: 10 s */
#define DSP_PINCH_SAMPLES       (10U * NG_FS_HZ)                /* Test 2: 10 s */
#define DSP_TAP_SAMPLES         (15U * NG_FS_HZ)                /* Test 3: 15 s */
#define DSP_SKIP_SAMPLES        (NG_FS_HZ / 2U)                 /* First 0.5 s not analyzed */

/* Test 2: instants used for both the display cues and the calculations [ms] */
#define PINCH_SQUEEZE_MS        2000U                           /* "STRINGI" (squeeze) appears */
#define PINCH_HOLD_MS           4000U                           /* Stable force: start of the analysis */
#define PINCH_RELEASE_MS        7000U                           /* "RILASCIA" (release) appears */

/* Test 3: "STOP" appears and the analyzed window ends [ms] */
#define TAP_STOP_MS             14400U                          /* 14.4 s from the start of the test */

typedef enum { HAND_RIGHT = 0, HAND_LEFT = 1 } NG_Hand_t;       /* Hand under test */

typedef enum { TEST_NONE = 0, TEST_REST, TEST_PINCH, TEST_TAPPING } NG_Test_t;  /* Selected test */

typedef enum { DSP_IDLE = 0, DSP_RUNNING, DSP_DONE } NG_DspState_t;  /* Processing state */

/* The 5 biomarkers of the report */
typedef enum                                                    /* Biomarker indices in the arrays */
{
    BIO_TREMOR = 0,                                             /* Test 1: RMS of the 4-6 Hz acceleration [g] */
    BIO_INSTAB,                                                 /* Test 2: RMS of the 4-8 Hz force, % of the mean force */
    BIO_RELEASE,                                                /* Test 2: release time from 90% to 10% [ms] */
    BIO_TAP_FREQ,                                               /* Test 3: taps per second [Hz] */
    BIO_TAP_DECR,                                               /* Test 3: decrease between the first and last 3 taps [%] */
    N_BIO                                                       /* Number of biomarkers */
} NG_Bio_t;

/* Results of one hand */
typedef struct                                                  /* Metrics of one hand */
{
    float    value[N_BIO];                                      /* Measured value of each biomarker */
    uint8_t  valid[N_BIO];                                      /* 1 = valid measurement */
    uint8_t  alert[N_BIO];                                      /* 1 = valid measurement beyond the threshold */

    /* Details shown in the result of the single test */
    float    relaxed_pct;                                       /* Test 1: % of time without pressure on the FSR */
    float    tremor_freq_hz;                                    /* Test 1: oscillation frequency */
    float    pinch_force_us;                                    /* Test 2: mean force while holding [uS] */
    uint16_t tap_count;                                         /* Test 3: detected taps */
    float    decr_force_pct;                                    /* Test 3: decrease of the force peak (FSR) */
    float    decr_speed_pct;                                    /* Test 3: decrease of the speed (gyroscope) */
} HandMetrics_t;

typedef struct                                                  /* Final report of both hands */
{
    HandMetrics_t hand[2];                                      /* [HAND_RIGHT], [HAND_LEFT] */
    uint8_t       asymmetry;                                    /* 1 = marked difference between the two hands */
} DiagnosticReport_t;

/* Filter outputs for the last sample (display and CSV) */
typedef struct                                                  /* Filtered signals of the last sample */
{
    float   fsr_v;                                              /* FSR voltage [V] */
    float   fsr_lp;                                             /* Force, low-pass 15 Hz [uS] */
    float   fsr_bp;                                             /* Force, band-pass 4-8 Hz [uS] */
    float   acc_mag;                                            /* Acceleration magnitude [g] */
    float   acc_axis_bp[3];                                     /* Acceleration per axis, 4-6 Hz [g] */
    float   acc_bp;                                             /* Magnitude of the 4-6 Hz acceleration [g] */
    float   gyro_mag;                                           /* Magnitude of the 0.5-10 Hz gyroscope signal [deg/s] */
} DSP_Outputs_t;

void                 DSP_Init(void);                            /* Clears results and filters */
void                 DSP_StartTest(NG_Hand_t hand, NG_Test_t test);  /* Starts a test */
void                 DSP_AbortTest(void);                       /* Stops the test without computing the results */
NG_DspState_t        DSP_ProcessPacket(const SensorPacket_t *pkt);  /* Processes one sample */
NG_DspState_t        DSP_GetState(void);                        /* Current processing state */
uint32_t             DSP_GetInvalidSamples(void);               /* Lost or faulty samples in the last test */
const HandMetrics_t *DSP_GetHandMetrics(NG_Hand_t hand);        /* Results of the selected hand */
const DSP_Outputs_t *DSP_GetOutputs(void);                      /* Latest filter outputs */
void                 DSP_BuildReport(DiagnosticReport_t *rep);  /* Fills in the final report */

/* CSV header and row of the last sample. They return the number of characters written. */
int DSP_FormatCsvHeader(char *buf, size_t len);                 /* Writes the CSV header into buf */
int DSP_FormatCsvLine(char *buf, size_t len, const SensorPacket_t *pkt);  /* Writes a CSV row into buf */

#endif                                                          /* INC_NEUROGRIP_DSP_H_ */

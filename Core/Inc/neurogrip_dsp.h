/*
 * neurogrip_dsp.h
 *
 *  NeuroGrip - Fase 3
 *  Elaborazione dei pacchetti SensorPacket_t, calcolo dei biomarcatori delle 3 prove,
 *  confronto mano destra / mano sinistra, alert e score orientativo 0-4.
 *
 *  Uso:
 *   1. DSP_Init(NULL)                         -> configurazione di default
 *   2. DSP_StartTest(HAND_RIGHT, TEST_REST)   -> avvio di una prova
 *   3. DSP_ProcessPacket(&pkt) a ogni pacchetto della Fase 2, finche' restituisce DSP_DONE
 *   4. ripetere 2-3 per le 3 prove e le 2 mani
 *   5. DSP_BuildReport(&report)
 *
 *  Il modulo non dipende dalla HAL (verificabile su PC).
 *
 *  AVVERTENZA: soglie e score sono valori di partenza da tarare su dati di soggetti sani e
 *  di pazienti. L'output e' orientativo e non equivale a una valutazione MDS-UPDRS.
 */

#ifndef INC_NEUROGRIP_DSP_H_
#define INC_NEUROGRIP_DSP_H_

#include <stdint.h>
#include <stddef.h>
#include "neurogrip_types.h"

/* ---------------------------------------------------------------------------
 * Durata delle prove e parametri di elaborazione
 * ------------------------------------------------------------------------- */
#define DSP_REST_SAMPLES        (10U * NG_FS_HZ)    /* prova 1: 10 s = 2000 campioni */
#define DSP_PINCH_SAMPLES       (10U * NG_FS_HZ)    /* prova 2: 10 s = 2000 campioni */
#define DSP_TAP_SAMPLES         (15U * NG_FS_HZ)    /* prova 3: 15 s = 3000 campioni */
#define DSP_WARMUP_SAMPLES      (NG_FS_HZ / 2U)     /* 0.5 s iniziali esclusi dal calcolo (assestamento filtri) */
#define DSP_MAX_TAPS            100U                /* 15 s a 6.7 colpi/s                */
#define DSP_SE_N                3U                  /* colpi (e intervalli) mediati per il Sequence Effect */

/* Prova 2: istanti dei comandi mostrati sul display (usati anche da test_fsm).
 * La latenza di decontrazione e' misurata a partire dal comando "RILASCIA". */
#define DSP_PINCH_SQUEEZE_MS    2000U                               /* comando "STRINGI"   */
#define DSP_PINCH_RELEASE_MS    7000U                               /* comando "RILASCIA"  */
#define DSP_PINCH_CUE_SAMPLES   (DSP_PINCH_RELEASE_MS / NG_TS_MS)   /* 1400 campioni       */
#define DSP_HOLD_REF_SAMPLES    (NG_FS_HZ / 2U)     /* 0.5 s prima del comando: livello di mantenimento */

/* ---------------------------------------------------------------------------
 * Enum
 * ------------------------------------------------------------------------- */
typedef enum { HAND_RIGHT = 0, HAND_LEFT = 1 } NG_Hand_t;

typedef enum
{
    TEST_NONE = 0,
    TEST_REST,              /* prova 1: tremore a riposo       */
    TEST_PINCH,             /* prova 2: pinza e rilascio       */
    TEST_TAPPING            /* prova 3: finger tapping         */
} NG_Test_t;

typedef enum { DSP_IDLE = 0, DSP_RUNNING, DSP_DONE } NG_DspState_t;

/* Bitmask degli alert clinici */
typedef enum
{
    ALERT_NONE           = 0x0000U,
    ALERT_REST_TREMOR    = 0x0001U,  /* tremore a riposo nella banda 4-6 Hz               */
    ALERT_SLOW_RELEASE   = 0x0002U,  /* latenza di decontrazione o tempo di rilascio sopra soglia */
    ALERT_ISO_INSTAB     = 0x0004U,  /* instabilita' isometrica sopra soglia              */
    ALERT_TAP_DECREMENT  = 0x0008U,  /* Sequence Effect (ampiezza, velocita' o frequenza) sopra soglia */
    ALERT_TAP_SLOW       = 0x0010U,  /* frequenza di tapping sotto soglia                 */
    ALERT_ASYMMETRY      = 0x0020U,  /* asimmetria DX/SX marcata                          */
    ALERT_INCOMPLETE     = 0x0040U   /* prova mancante o non valida                       */
} NG_Alert_t;

/* ---------------------------------------------------------------------------
 * Configurazione (soglie). Livelli di score: 4 soglie crescenti -> score 0..4
 * ------------------------------------------------------------------------- */
typedef struct
{
    /* Prova 1 */
    float rest_fsr_max_v;           /* FSR filtrato sotto questa tensione = mano rilassata          */
    float rest_min_relaxed_frac;    /* frazione minima di campioni rilassati per validare la prova  */
    float tremor_zc_deadband_g;     /* banda morta degli attraversamenti dello zero                 */
    float tremor_rms_alert_g;       /* RMS 4-6 Hz oltre cui si segnala tremore                      */
    float tremor_f_min_hz;          /* intervallo di frequenza accettato per il tremore             */
    float tremor_f_max_hz;

    /* Prova 2 */
    float pinch_min_peak_v;         /* picco minimo per considerare valida la presa                 */
    float pinch_hold_skip_s;        /* secondi esclusi dopo l'inizio della presa (transitorio)      */
    float pinch_min_hold_s;         /* durata minima della fase di mantenimento                     */
    float latency_alert_ms;         /* latenza di decontrazione (comando -> 90%) oltre cui si segnala */
    float release_alert_ms;         /* tempo di rilascio 90% -> 10% oltre cui si segnala            */
    float instab_alert_pct;         /* RMS 4-8 Hz in % del livello di mantenimento                  */

    /* Prova 3 */
    float tap_th_high_v;            /* soglia alta di contatto FSR                                  */
    float tap_th_low_v;             /* soglia bassa (isteresi)                                      */
    float tap_refractory_ms;        /* tempo minimo tra due colpi                                   */
    float tap_gyro_min_dps;         /* picco minimo del giroscopio nel ciclo (fusione), 0 = disattivato */
    float tap_decrement_alert_pct;
    float tap_freq_alert_hz;        /* frequenza sotto cui si segnala lentezza                      */

    /* Confronto bilaterale e qualita' del segnale */
    float asym_alert_pct;           /* |indice di asimmetria| oltre cui si segnala                  */
    float max_invalid_frac;         /* frazione massima di campioni con fault o persi per prova     */

    /* Soglie dei livelli di score (crescenti; per la frequenza di tapping decrescenti) */
    float score_tremor_g[4];
    float score_instab_pct[4];
    float score_latency_ms[4];
    float score_release_ms[4];
    float score_tap_dec_pct[4];
    float score_tap_freq_hz[4];
} DSP_Config_t;

extern const DSP_Config_t DSP_DEFAULT_CONFIG;

/* ---------------------------------------------------------------------------
 * Risultati di una mano
 * ------------------------------------------------------------------------- */
typedef struct
{
    /* Prova 1: tremore a riposo */
    uint8_t  rest_done, rest_valid;
    float    rest_relaxed_frac;     /* frazione di campioni con FSR < soglia      */
    float    tremor_rms_g;          /* biomarcatore 1: RMS del vettore accelerazione 4-6 Hz [g]
                                     * = sqrt(RMSx^2 + RMSy^2 + RMSz^2), filtro sui 3 assi  */
    float    tremor_freq_hz;        /* frequenza dominante (zero-crossing, asse con RMS massimo) [Hz] */

    /* Prova 2: pinza isometrica e rilascio */
    uint8_t  pinch_done, pinch_valid;
    float    pinch_peak_v;          /* picco della forza filtrata prima del comando [V]  */
    float    pinch_hold_v;          /* livello di mantenimento: media 0.5 s prima di "RILASCIA" [V] */
    float    instab_rms_v;          /* biomarcatore 2: RMS FSR 4-8 Hz nel mantenimento [V] */
    float    instab_pct;            /* instab_rms_v / pinch_hold_v * 100 [%]            */
    float    latency_ms;            /* biomarcatore 3: latenza di decontrazione, dal comando
                                     * "RILASCIA" alla discesa sotto il 90% del mantenimento [ms] */
    float    release_ms;            /* biomarcatore 3b: tempo di rilascio 90% -> 10% [ms] */

    /* Prova 3: finger tapping */
    uint8_t  tap_done, tap_valid;
    uint16_t tap_count;
    float    tap_freq_hz;           /* biomarcatore 4a: frequenza media dei colpi [Hz]     */
    float    se_amp_pct;            /* biomarcatore 4b: decremento di ampiezza (FSR) [%]   */
    float    se_vel_pct;            /* biomarcatore 4c: decremento di velocita' (gyro) [%] */
    float    se_freq_pct;           /* biomarcatore 4d: decremento di frequenza (intervalli tra colpi) [%] */

    /* Qualita' del segnale: campioni con fault o persi, per prova (indice 0 = prova 1) */
    uint16_t invalid_samples[3];

    uint16_t alert_flags;           /* NG_Alert_t riferiti a questa mano */
    uint8_t  score;                 /* score orientativo 0-4             */
} HandMetrics_t;

/* ---------------------------------------------------------------------------
 * Report bilaterale
 * Indice di asimmetria: AI = 100 * (DX - SX) / (DX + SX)   [-100, +100]
 *   AI > 0 -> valore maggiore a destra. Per i decrementi percentuali (Sequence Effect)
 *   si usa la differenza DX - SX in punti percentuali.
 * ------------------------------------------------------------------------- */
typedef struct
{
    HandMetrics_t hand[2];          /* [HAND_RIGHT], [HAND_LEFT] */

    float ai_tremor_pct;
    float ai_instab_pct;
    float ai_latency_pct;
    float ai_release_pct;
    float ai_tap_freq_pct;
    float diff_se_amp_pp;
    float diff_se_vel_pp;
    float diff_se_freq_pp;

    uint16_t alert_flags;           /* OR degli alert delle due mani + ALERT_ASYMMETRY */
    uint8_t  score_global;          /* massimo tra gli score delle due mani            */
    int8_t   more_affected;         /* HAND_RIGHT, HAND_LEFT, -1 = nessuna differenza  */
} DiagnosticReport_t;

/* ---------------------------------------------------------------------------
 * Uscite istantanee dei filtri (per CSV e grafici)
 * ------------------------------------------------------------------------- */
typedef struct
{
    float fsr_v;            /* ingresso FSR [V]                     */
    float fsr_lp;           /* FSR LP 15 Hz [V]                     */
    float fsr_bp;           /* FSR BP 4-8 Hz [V]                    */
    float acc_mag;          /* modulo accelerazione [g]                         */
    float acc_bp[3];        /* accelerazione BP 4-6 Hz, assi X, Y, Z [g]        */
    float gyro_lp[3];       /* giroscopio LP 10 Hz [deg/s]          */
    float gyro_mag;         /* modulo del giroscopio filtrato [deg/s] */
    uint8_t fsr_valid;      /* 0 = campione FSR con fault (uscita mantenuta) */
    uint8_t imu_valid;      /* 0 = campione IMU con fault (uscita mantenuta) */
} DSP_Outputs_t;

/* ---------------------------------------------------------------------------
 * API
 * ------------------------------------------------------------------------- */
void                 DSP_Init(const DSP_Config_t *cfg);
uint8_t              DSP_StartTest(NG_Hand_t hand, NG_Test_t test);
void                 DSP_AbortTest(void);       /* Fase 4: annulla la prova in corso senza calcolare metriche */
NG_DspState_t        DSP_ProcessPacket(const SensorPacket_t *pkt);
NG_DspState_t        DSP_GetState(void);
NG_Test_t            DSP_GetCurrentTest(void);
NG_Hand_t            DSP_GetCurrentHand(void);
const HandMetrics_t *DSP_GetHandMetrics(NG_Hand_t hand);
const DSP_Outputs_t *DSP_GetOutputs(void);
void                 DSP_BuildReport(DiagnosticReport_t *rep);

/* CSV: intestazione e riga con segnali grezzi e filtrati dell'ultimo pacchetto elaborato.
 * Restituiscono il numero di caratteri scritti (come snprintf). */
int DSP_FormatCsvHeader(char *buf, size_t len);
int DSP_FormatCsvLine(char *buf, size_t len, const SensorPacket_t *pkt);

#endif /* INC_NEUROGRIP_DSP_H_ */

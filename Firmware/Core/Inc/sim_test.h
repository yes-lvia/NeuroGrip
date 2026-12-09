#ifndef INC_SIM_TEST_H_
#define INC_SIM_TEST_H_

#include <stdbool.h>
#include "parkinson_logic.h"

/* Risultati della validazione matematica dei filtri */
typedef struct {
    /* Test 1: Gravità costante 0 Hz (deve essere azzerata dal passa-banda) */
    float            dc_tremor_rms;
    ParkinsonAlert_t dc_alert;
    bool             test1_dc_passed;

    /* Test 2: Onda sinusoidale a 5 Hz (deve passare e attivare ALERT_REST_TREMOR) */
    float            sine5hz_tremor_rms;
    ParkinsonAlert_t sine5hz_alert;
    bool             test2_5hz_passed;

    /* Test 3: Calo graduale forza di presa (deve attivare ALERT_GRIP_FATIGUE) */
    float            fatigue_peak_pct;
    float            fatigue_end_pct;
    ParkinsonAlert_t fatigue_alert;
    bool             test3_fatigue_passed;

    /* Test 4: Valore fuori scala -1 (deve attivare ALERT_SENSOR_INVALID) */
    ParkinsonAlert_t invalid_alert;
    bool             test4_invalid_passed;

    /* true solo se tutti e 4 i test hanno dato l'esito atteso */
    bool             all_passed;
} SimTestReport_t;

/* Variabile globale ispezionabile dal Debugger di STM32CubeIDE */
extern volatile SimTestReport_t g_sim_report;

/* Esegue tutti e 4 i test sintetici a 100 Hz */
bool SimTest_RunAll(void);

#endif /* INC_SIM_TEST_H_ */

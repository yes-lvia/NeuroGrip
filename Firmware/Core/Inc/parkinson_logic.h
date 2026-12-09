/*
 * parkinson_logic.h
 *
 *  Created on: Dec 9, 2026
 *      Author: silvi
 */

#ifndef INC_PARKINSON_LOGIC_H_
#define INC_PARKINSON_LOGIC_H_

#include <stdint.h>
#include <stdbool.h>

/* Soglie iniziali (da tarare durante i test sperimentali) */
#define GRIP_ACTIVE_THRESH_PCT    15.0f   // % di forza oltre la quale la presa è considerata attiva
#define TREMOR_RMS_THRESH_G       0.08f   // Soglia RMS del tremore (in g) nella banda 4-6 Hz
#define FATIGUE_DROP_RATIO        0.70f   // Alert fatica se la forza scende sotto il 70% del picco
#define RIGIDITY_MAX_HOLD_MS      5000U   // Alert rigidità se la presa resta bloccata > 5 secondi
#define TREMOR_WINDOW_SAMPLES     100U    // Finestra di 1 secondo a 100 Hz per il calcolo RMS

/* Codici di alert per OLED, LED e data logging */
typedef enum {
    ALERT_NONE = 0,
    ALERT_REST_TREMOR,        // Tremore rilevato a riposo (senza presa)
    ALERT_ACTION_TREMOR,      // Tremore rilevato durante la presa attiva
    ALERT_GRIP_FATIGUE,       // Calo di forza durante una presa sostenuta (ipocinesia)
    ALERT_RIGIDITY_HOLD,      // Difficoltà di rilascio / presa eccessivamente prolungata
    ALERT_SENSOR_INVALID      // Lettura fuori range o dato mancante
} ParkinsonAlert_t;

/* Stato interno della logica clinica */
typedef struct {
    float            max_grip_calib;    // Forza massima volontaria (MVC) calibrata sul soggetto
    float            grip_percent;      // Forza attuale normalizzata (0 - 100%)
    float            peak_grip_pct;     // Picco di forza nella presa corrente
    float            tremor_rms;        // Ultimo valore RMS del tremore calcolato (in g)

    float            tremor_sq_sum;     // Somma dei quadrati per il calcolo RMS
    uint16_t         rms_sample_cnt;    // Contatore campioni nella finestra da 1 s
    uint32_t         grip_hold_ms;      // Durata della presa attuale (in ms)

    bool             is_gripping;       // true se il paziente sta stringendo
    ParkinsonAlert_t active_alert;      // Stato di alert corrente
} ParkinsonLogic_t;

/* Prototipi */
void             ParkinsonLogic_Init(ParkinsonLogic_t *ctx, float max_grip_calib);
ParkinsonAlert_t ParkinsonLogic_Update(ParkinsonLogic_t *ctx, float fsr_filtered, float tremor_filtered);

#endif /* INC_PARKINSON_LOGIC_H_ */

/*
 * parkinson_logic.c
 *
 *  Created on: Dec 9, 2026
 *      Author: silvi
 */
#include "parkinson_logic.h"
#include <math.h>
#include <string.h>

void ParkinsonLogic_Init(ParkinsonLogic_t *ctx, float max_grip_calib) {
    memset(ctx, 0, sizeof(ParkinsonLogic_t));
    // Evita divisioni per zero se non è ancora stata fatta la calibrazione
    ctx->max_grip_calib = (max_grip_calib > 100.0f) ? max_grip_calib : 3000.0f;
    ctx->active_alert = ALERT_NONE;
}

ParkinsonAlert_t ParkinsonLogic_Update(ParkinsonLogic_t *ctx, float fsr_filtered, float tremor_filtered) {
    /* 1. Controllo validità dati (gestione sensori scollegati o corrotti) */
    if (isnan(fsr_filtered) || isnan(tremor_filtered) ||
        fsr_filtered < 0.0f || fsr_filtered > 4095.0f) {
        ctx->active_alert = ALERT_SENSOR_INVALID;
        return ctx->active_alert;
    }

    /* 2. Normalizzazione forza di presa (0 - 100%) */
    ctx->grip_percent = (fsr_filtered / ctx->max_grip_calib) * 100.0f;
    if (ctx->grip_percent > 100.0f) {
        ctx->grip_percent = 100.0f;
    }

    /* 3. Aggiornamento stato della presa (chiamato ogni 10 ms a 100 Hz) */
    if (ctx->grip_percent >= GRIP_ACTIVE_THRESH_PCT) {
        ctx->is_gripping = true;
        ctx->grip_hold_ms += 10U;
        if (ctx->grip_percent > ctx->peak_grip_pct) {
            ctx->peak_grip_pct = ctx->grip_percent;
        }
    } else {
        ctx->is_gripping = false;
        ctx->grip_hold_ms = 0U;
        ctx->peak_grip_pct = 0.0f;
    }

    /* 4. Calcolo RMS del tremore su finestra mobile di 1 secondo (100 campioni) */
    ctx->tremor_sq_sum += (tremor_filtered * tremor_filtered);
    ctx->rms_sample_cnt++;

    if (ctx->rms_sample_cnt >= TREMOR_WINDOW_SAMPLES) {
        ctx->tremor_rms = sqrtf(ctx->tremor_sq_sum / (float)TREMOR_WINDOW_SAMPLES);
        ctx->tremor_sq_sum = 0.0f;
        ctx->rms_sample_cnt = 0U;
    }

    /* 5. Regole di fusione dati e priorità degli alert */
    ctx->active_alert = ALERT_NONE;

    if (ctx->is_gripping) {
        // Durante la presa: controlla fatica, rigidità e tremore d'azione
        if (ctx->grip_hold_ms >= RIGIDITY_MAX_HOLD_MS) {
            ctx->active_alert = ALERT_RIGIDITY_HOLD;
        } else if (ctx->peak_grip_pct > 30.0f &&
                   ctx->grip_percent < (ctx->peak_grip_pct * FATIGUE_DROP_RATIO)) {
            ctx->active_alert = ALERT_GRIP_FATIGUE;
        } else if (ctx->tremor_rms >= TREMOR_RMS_THRESH_G) {
            ctx->active_alert = ALERT_ACTION_TREMOR;
        }
    } else {
        // A riposo: controlla il tremore a riposo tipico del Parkinson
        if (ctx->tremor_rms >= TREMOR_RMS_THRESH_G) {
            ctx->active_alert = ALERT_REST_TREMOR;
        }
    }

    return ctx->active_alert;
}

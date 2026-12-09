/*
 * signal_proc.c
 *
 *  Created on: Dec 9, 2026
 *      Author: silvi
 */

#include "signal_proc.h"
#include <math.h>
#include <string.h>

/*
 * Coefficienti filtro IIR Biquad Passa-Banda (2° ordine)
 * fs = 100 Hz, f0 = 5 Hz, Q = 2.5 (banda passante 4 - 6 Hz)
 * Equazione: y[n] = b0*(x[n] - x[n-2]) - a1*y[n-1] - a2*y[n-2]
 */
#define BP_B0   ( 0.0582061f)
#define BP_A1   (-1.7913986f)
#define BP_A2   ( 0.8835879f)

/* --- Gestione Buffer Circolare --- */

void SignalProc_BufferInit(CircularBuffer_t *cb) {
    memset(cb, 0, sizeof(CircularBuffer_t));
}

void SignalProc_BufferPush(CircularBuffer_t *cb, SensorSample_t sample) {
    cb->data[cb->head] = sample;
    cb->head = (cb->head + 1U) % CIRC_BUFFER_SIZE;
    if (cb->count < CIRC_BUFFER_SIZE) {
        cb->count++;
    }
}

/* --- Filtro Passa-Basso FSR402 (Media Mobile) --- */

void SignalProc_FsrFilterInit(FsrFilter_t *f) {
    memset(f, 0, sizeof(FsrFilter_t));
}

float SignalProc_FsrFilterUpdate(FsrFilter_t *f, uint16_t fsr_raw) {
    // Rimuove il campione più vecchio e aggiunge il nuovo
    f->sum -= f->window[f->index];
    f->window[f->index] = fsr_raw;
    f->sum += fsr_raw;

    f->index = (f->index + 1U) % FSR_MA_WINDOW;
    if (f->count < FSR_MA_WINDOW) {
        f->count++;
    }

    return (float)f->sum / (float)f->count;
}

/* --- Filtro Passa-Banda 4-6 Hz (Tremore IMU) --- */

void SignalProc_TremorFilterInit(TremorBiquad_t *f) {
    memset(f, 0, sizeof(TremorBiquad_t));
}

float SignalProc_TremorFilterUpdate(TremorBiquad_t *f, float ax, float ay, float az) {
    // Modulo dell'accelerazione (indipendente dall'orientamento del polso)
    float mag = sqrtf(ax * ax + ay * ay + az * az);

    // Applicazione del filtro passa-banda (rimuove automaticamente la gravità DC)
    float y = BP_B0 * (mag - f->x2) - (BP_A1 * f->y1) - (BP_A2 * f->y2);

    // Aggiornamento dello stato per il campione successivo
    f->x2 = f->x1;
    f->x1 = mag;
    f->y2 = f->y1;
    f->y1 = y;

    return y;
}

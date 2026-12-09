/*
 * signal_proc.h
 *
 *  Created on: Dec 9, 2026
 *      Author: silvi
 */

#ifndef INC_SIGNAL_PROC_H_
#define INC_SIGNAL_PROC_H_

#include <stdint.h>

#define SAMPLE_RATE_HZ      100U
#define CIRC_BUFFER_SIZE    100U   // 1 secondo di dati a 100 Hz
#define FSR_MA_WINDOW       8U     // Finestra media mobile per FSR402

/* Singolo campione sincronizzato (IMU + FSR) */
typedef struct {
    float    ax;        // Accelerazione asse X (in g)
    float    ay;        // Accelerazione asse Y (in g)
    float    az;        // Accelerazione asse Z (in g)
    uint16_t fsr_raw;   // Lettura grezza ADC 12-bit (0 - 4095)
} SensorSample_t;

/* Buffer circolare per 1 secondo di campioni */
typedef struct {
    SensorSample_t data[CIRC_BUFFER_SIZE];
    uint16_t       head;
    uint16_t       count;
} CircularBuffer_t;

/* Stato del filtro passa-basso (media mobile) per l'FSR402 */
typedef struct {
    uint16_t window[FSR_MA_WINDOW];
    uint32_t sum;
    uint8_t  index;
    uint8_t  count;
} FsrFilter_t;

/* Stato del filtro IIR passa-banda (4-6 Hz) per il tremore */
typedef struct {
    float x1, x2;   // Ingressi precedenti
    float y1, y2;   // Uscite precedenti
} TremorBiquad_t;

/* Prototipi delle funzioni */
void  SignalProc_BufferInit(CircularBuffer_t *cb);
void  SignalProc_BufferPush(CircularBuffer_t *cb, SensorSample_t sample);

void  SignalProc_FsrFilterInit(FsrFilter_t *f);
float SignalProc_FsrFilterUpdate(FsrFilter_t *f, uint16_t fsr_raw);

void  SignalProc_TremorFilterInit(TremorBiquad_t *f);
float SignalProc_TremorFilterUpdate(TremorBiquad_t *f, float ax, float ay, float az);

#endif /* INC_SIGNAL_PROC_H_ */

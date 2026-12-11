/* Stub di acq_sync per la verifica su PC */
#ifndef STUB_ACQ_SYNC_H
#define STUB_ACQ_SYNC_H
#include <stdint.h>
#include "neurogrip_types.h"
uint16_t AcqSync_GetActiveFaults(void);
void     AcqSync_SetFsrContactExpected(uint8_t enable);
typedef struct { uint32_t missed_samples, dropped_packets, i2c_recoveries, adc_restarts; } AcqSync_Stats_t;
void     AcqSync_GetStats(AcqSync_Stats_t *s);
#endif

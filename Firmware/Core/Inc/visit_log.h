/*
 * visit_log.h
 *
 *  NeuroGrip - date and time of the visit events (DS1307 on I2C3).
 *
 *  Row sent over the UART for each event:
 *    # EVT,<visit id>,<type>,<hand>,<test>,<YYYY-MM-DD hh:mm:ss>,<tick_ms>
 *  tick_ms is HAL_GetTick(), like the t_ms column of the CSV: it links the samples to date and time
 *  (sample time = event time + t_ms - tick_ms).
 */

#ifndef INC_VISIT_LOG_H_                                        /* Multiple inclusion guard */
#define INC_VISIT_LOG_H_                                        /* Marks the file as already included */

#include <stdint.h>                                             /* Fixed-width integer types */
#include "i2c.h"                                                /* I2C handle */

#define VLOG_TIME_LEN       32U                                 /* Room for "YYYY-MM-DD hh:mm:ss" */

/* Initializes the DS1307 and sends the BOOT event. Returns 1 if the time is available. */
uint8_t     VisitLog_Init(I2C_HandleTypeDef *hi2c_rtc);         /* Clock startup */

/* 1 = last DS1307 reading successful and clock running */
uint8_t     VisitLog_RtcOk(void);                               /* Time validity */

/* Current date and time as text (buf of at least VLOG_TIME_LEN characters) */
void        VisitLog_Now(char *buf);                            /* Current time as text */

/* New visit: identifier obtained from the start date and time */
void        VisitLog_NewVisit(void);                            /* Creates the visit identifier */
const char *VisitLog_GetVisitId(void);                          /* Returns the identifier */

/* Sends an event. hand: 0 = right, 1 = left, -1 = none; test: 0..3 */
void        VisitLog_Event(const char *type, int8_t hand, uint8_t test);  /* Sends the event over the UART */

#endif                                                          /* INC_VISIT_LOG_H_ */

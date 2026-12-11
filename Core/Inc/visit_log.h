/*
 * visit_log.h
 *
 *  NeuroGrip - Aggiornamento RTC e registrazione su PC
 *  Data e ora degli eventi della visita (DS1307 su I2C3, driver del corso).
 *
 *  Righe di evento trasmesse sulla UART (salvate sul PC insieme al CSV):
 *    # EVT,<id visita>,<tipo>,<mano>,<prova>,<AAAA-MM-GG hh:mm:ss>,<tick_ms>
 *  tick_ms e' HAL_GetTick() nello stesso istante della lettura dell'RTC: poiche' anche la
 *  colonna t_ms del CSV e' HAL_GetTick(), il PC ricava l'ora assoluta di ogni campione come
 *    ora_evento + (t_ms - tick_ms)
 *  L'RTC ha risoluzione di 1 s: l'ora assoluta ha un'incertezza inferiore a 1 s, mentre
 *  i tempi relativi all'interno di una prova restano al millisecondo.
 *
 *  Impostazione dell'ora (come nell'esempio I2C_RTC_1 del corso): una sola volta, con
 *  VLOG_SET_TIME = 1 e i valori VLOG_SET_* qui sotto; poi VLOG_SET_TIME = 0 e nuova
 *  programmazione, altrimenti l'ora verrebbe reimpostata a ogni accensione.
 *  La batteria del modulo DS1307 mantiene l'ora a scheda spenta.
 */

#ifndef INC_VISIT_LOG_H_
#define INC_VISIT_LOG_H_

#include <stdint.h>
#include <stddef.h>
#include "i2c.h"

#define VLOG_SET_TIME       0U      /* 1 = scrive nel DS1307 la data e l'ora seguenti all'avvio */
#define VLOG_SET_YEAR       26U     /* anno - 2000             */
#define VLOG_SET_MONTH      12U
#define VLOG_SET_DATE       11U
#define VLOG_SET_DAY        6U      /* giorno della settimana 1..7 (convenzione libera del DS1307) */
#define VLOG_SET_HOURS      16U
#define VLOG_SET_MINUTES    0U
#define VLOG_SET_SECONDS    0U

#define VLOG_TIME_LEN       20U     /* "AAAA-MM-GG hh:mm:ss" + terminatore */
#define VLOG_ID_LEN         16U     /* "AAAAMMGG-hhmmss" + terminatore     */

/* Inizializza il DS1307 (ed eventualmente imposta l'ora) e trasmette l'evento BOOT.
 * Restituisce 1 se l'RTC e' disponibile con ora valida. */
uint8_t     VisitLog_Init(I2C_HandleTypeDef *hi2c_rtc);

/* 1 = RTC raggiungibile e con ora impostata nell'ultima lettura */
uint8_t     VisitLog_RtcOk(void);

/* Legge l'RTC e scrive "AAAA-MM-GG hh:mm:ss" (oppure "---------- --:--:--" se non disponibile) */
void        VisitLog_Now(char *buf, size_t len);

/* Nuova visita: identificativo ricavato da data e ora di inizio */
void        VisitLog_NewVisit(void);
const char *VisitLog_GetVisitId(void);
const char *VisitLog_GetVisitStart(void);

/* Trasmette una riga di evento. hand: 0 = DX, 1 = SX, -1 = nessuna; test: 0..3 */
void        VisitLog_Event(const char *type, int8_t hand, uint8_t test);

#endif /* INC_VISIT_LOG_H_ */

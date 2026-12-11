/*
 * visit_log.h
 *
 *  NeuroGrip - Aggiornamento RTC e registrazione su PC
 *  Data e ora degli eventi della visita (DS1307 su I2C3) e comandi ricevuti dalla UART.
 *
 *  Righe di evento trasmesse sulla UART (lette e salvate da PC_tools/neurogrip_logger.py):
 *    # EVT,<id visita>,<tipo>,<mano>,<prova>,<AAAA-MM-GG hh:mm:ss>,<tick_ms>
 *  tick_ms e' HAL_GetTick() nello stesso istante della lettura dell'RTC: poiche' anche la
 *  colonna t_ms del CSV e' HAL_GetTick(), il PC ricava l'ora assoluta di ogni campione come
 *    ora_evento + (t_ms - tick_ms)
 *  L'RTC ha risoluzione di 1 s: l'ora assoluta ha un'incertezza inferiore a 1 s, mentre
 *  i tempi relativi all'interno di una prova restano al millisecondo.
 *
 *  Comandi accettati dalla UART (terminati da '\n'), solo fuori dalle prove:
 *    SETTIME AAAA-MM-GG hh:mm:ss    imposta il DS1307 (inviato in automatico dal logger)
 *    GETTIME                        risponde "# TIME <data ora>"
 */

#ifndef INC_VISIT_LOG_H_
#define INC_VISIT_LOG_H_

#include <stdint.h>
#include <stddef.h>
#include "i2c.h"

#define VLOG_TIME_LEN       20U     /* "AAAA-MM-GG hh:mm:ss" + terminatore */
#define VLOG_ID_LEN         16U     /* "AAAAMMGG-hhmmss" + terminatore     */
#define VLOG_CMD_LEN        40U

/* Inizializza il DS1307 e trasmette l'evento BOOT. Restituisce 1 se l'RTC e' disponibile. */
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

/* Ricezione comandi: la prima va chiamata dalla callback di ricezione UART (un byte),
 * la seconda nel main loop; allowed = 0 durante una prova (comando rifiutato). */
void        VisitLog_RxByteISR(uint8_t c);
void        VisitLog_ProcessCommands(uint8_t allowed);

#endif /* INC_VISIT_LOG_H_ */

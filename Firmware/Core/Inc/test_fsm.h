/*
 * test_fsm.h
 *
 *  NeuroGrip - Fase 4
 *  Macchina a stati della visita ambulatoriale, comandata dal pulsante B1:
 *   - pressione breve (< 1.5 s): avvia / conferma / pagina successiva
 *   - pressione lunga (>= 1.5 s): reset della visita (ritorno al benvenuto)
 *
 *  Sequenza:
 *   WELCOME -> [INSTR -> READY -> RUN -> RESULT] x 3 prove (DX) -> HAND_SWITCH
 *           -> [INSTR -> READY -> RUN -> RESULT] x 3 prove (SX) -> REPORT
 *   Da RUN si passa a FAULT se si stacca l'FSR o l'IMU; da FAULT si ripete la prova.
 *   Il report ha 3 pagine (biomarcatori, asimmetria/alert/score, dati della visita).
 *   Aggiornamento RTC: ogni passaggio genera un evento con data e ora (visit_log.h).
 *
 *  FSM_Update() va chiamata una volta per campione (ogni 5 ms): tutte le temporizzazioni
 *  sono contate in campioni, quindi derivano dalla base dei tempi di TIM6.
 */

#ifndef INC_TEST_FSM_H_
#define INC_TEST_FSM_H_

#include <stdint.h>
#include "neurogrip_types.h"
#include "neurogrip_dsp.h"

/* ---------------------------------------------------------------------------
 * Pin (devono coincidere con il file .ioc)
 * ------------------------------------------------------------------------- */
#define FSM_BUTTON_PORT         GPIOC
#define FSM_BUTTON_PIN          GPIO_PIN_13     /* B1: livello alto quando premuto      */
#define FSM_GUIDE_LED_PORT      GPIOC
#define FSM_GUIDE_LED_PIN       GPIO_PIN_2      /* LED di guida sul dorso della mano    */

/* ---------------------------------------------------------------------------
 * Temporizzazioni [campioni da 5 ms]
 * ------------------------------------------------------------------------- */
#define FSM_MS(ms)              ((uint32_t)(ms) / NG_TS_MS)
#define BTN_STABLE_TICKS        4U              /* antirimbalzo: 20 ms                  */
#define BTN_LONG_TICKS          FSM_MS(1500)    /* pressione lunga                      */
#define READY_TICKS             FSM_MS(3000)    /* conto alla rovescia prima della prova */
#define UI_REFRESH_TICKS        FSM_MS(100)     /* aggiornamento OLED a 10 Hz            */
#define MAX_ATTEMPTS            2U              /* tentativi per prova non valida        */

/* Prova 2: finestra di presa guidata dal LED */
#define PINCH_SQUEEZE_START_MS  2000U           /* LED acceso: stringere                 */
#define PINCH_RELEASE_MS        7000U           /* LED spento: rilasciare                */

/* Prova 3: lampeggio iniziale e finale */
#define TAP_BLINK_WINDOW_MS     600U
#define TAP_BLINK_HALF_MS       100U            /* 5 Hz                                  */

/* Guasti che interrompono una prova (l'OLED non e' necessario alla misura) */
#define FSM_ABORT_FAULTS        (FAULT_MASK_FSR | FAULT_IMU_I2C | FAULT_IMU_ID | FAULT_ADC)

typedef enum
{
    FSM_WELCOME = 0,
    FSM_INSTR,          /* istruzioni della prova                    */
    FSM_READY,          /* conto alla rovescia 3 s                   */
    FSM_RUN,            /* prova in corso                            */
    FSM_RESULT,         /* esito della prova                         */
    FSM_HAND_SWITCH,    /* passaggio alla mano sinistra              */
    FSM_REPORT,         /* cruscotto finale (3 pagine)               */
    FSM_FAULT           /* prova annullata per guasto di un sensore  */
} FSM_State_t;

void        FSM_Init(void);
void        FSM_Update(uint8_t may_draw);   /* may_draw = 0: nessun disegno in questo campione */
FSM_State_t FSM_GetState(void);
void        FSM_RequestRedraw(void);    /* ridisegno forzato (es. OLED reinizializzato) */

#endif /* INC_TEST_FSM_H_ */

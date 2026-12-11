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
 *   Il report ha 4 pagine (prove 1-2, prova 3, asimmetria/alert/score, dati della visita).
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
/* Aggiornamento: LED esterni rimossi. Le indicazioni al paziente sono solo sul display OLED. */

/* ---------------------------------------------------------------------------
 * Temporizzazioni [campioni da 5 ms]
 * ------------------------------------------------------------------------- */
#define FSM_MS(ms)              ((uint32_t)(ms) / NG_TS_MS)
#define BTN_STABLE_TICKS        4U              /* antirimbalzo: 20 ms                  */
#define BTN_LONG_TICKS          FSM_MS(1500)    /* pressione lunga                      */
#define READY_TICKS             FSM_MS(3000)    /* conto alla rovescia prima della prova */
#define UI_REFRESH_TICKS        FSM_MS(100)     /* aggiornamento OLED a 10 Hz            */
#define MAX_ATTEMPTS            2U              /* tentativi per prova non valida        */

/* Prova 2: finestra di presa guidata dal display. Gli istanti sono definiti in neurogrip_dsp.h,
 * perche' il DSP misura la latenza di decontrazione a partire dal comando "RILASCIA". */
#define PINCH_SQUEEZE_START_MS  DSP_PINCH_SQUEEZE_MS    /* "STRINGI"                     */
#define PINCH_RELEASE_MS        DSP_PINCH_RELEASE_MS    /* "RILASCIA"                    */
#define REPORT_PAGES            4U

/* Prova 3: durata delle indicazioni "VIA!" e "STOP" */
#define TAP_CUE_WINDOW_MS       600U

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
    FSM_REPORT,         /* cruscotto finale (4 pagine)               */
    FSM_FAULT           /* prova annullata per guasto di un sensore  */
} FSM_State_t;

void        FSM_Init(void);
void        FSM_Update(uint8_t may_draw);   /* may_draw = 0: nessun disegno in questo campione */
FSM_State_t FSM_GetState(void);
void        FSM_RequestRedraw(void);    /* ridisegno forzato (es. OLED reinizializzato) */

#endif /* INC_TEST_FSM_H_ */

/*
 * oled_ui.h
 *
 *  NeuroGrip - Fase 4
 *  Schermate dell'interfaccia sul display SSD1306 128x64 (libreria stm32-ssd1306).
 *  Aggiornamento RTC: UI_Welcome con data e ora, nuova UI_VisitInfo (pagina 3/3 del report).
 *
 *  Strategia non bloccante:
 *   - il disegno avviene in un framebuffer in RAM (1024 byte), senza traffico I2C;
 *   - OLED_StartFrame() avvia l'invio del framebuffer;
 *   - OLED_Task(), chiamata una volta per campione (ogni 5 ms), invia UNA sola pagina
 *     (128 byte, circa 3 ms a 400 kHz). Un frame completo richiede 8 campioni = 40 ms.
 *  In questo modo nessuna chiamata I2C supera il periodo di campionamento Ts = 5 ms.
 */

#ifndef INC_OLED_UI_H_
#define INC_OLED_UI_H_

#include <stdint.h>
#include "i2c.h"
#include "ssd1306.h"
#include "neurogrip_dsp.h"

/* ---------------------------------------------------------------------------
 * Driver
 * ------------------------------------------------------------------------- */
HAL_StatusTypeDef OLED_Init(void);
void    OLED_SetEnabled(uint8_t en);                    /* 0 = display assente: nessun traffico I2C   */
void    OLED_StartFrame(void);                          /* avvia l'invio non bloccante del framebuffer */
uint8_t OLED_Task(void);                                /* invia al massimo una pagina; 1 = inviata    */
uint8_t OLED_IsBusy(void);                              /* 1 = invio del frame in corso                */

/* ---------------------------------------------------------------------------
 * Schermate dell'interfaccia
 * ------------------------------------------------------------------------- */
void UI_Welcome(const char *now, uint8_t rtc_ok);   /* now = "AAAA-MM-GG hh:mm:ss" */
void UI_Instructions(NG_Hand_t hand, NG_Test_t test);
void UI_Ready(NG_Hand_t hand, NG_Test_t test, uint8_t seconds_left);
void UI_Live(NG_Hand_t hand, NG_Test_t test, uint32_t elapsed_ms, uint32_t total_ms,
             const char *cue, float fsr_us, uint16_t faults, uint8_t full);
void UI_Result(NG_Hand_t hand, NG_Test_t test, const HandMetrics_t *m, uint8_t valid, uint8_t can_retry);
void UI_HandSwitch(void);
void UI_Fault(uint16_t cause, uint16_t now);   /* causa dell'annullamento e stato attuale */
void UI_Report(uint8_t page, const DiagnosticReport_t *rep);    /* page 0 e 1 */
void UI_VisitInfo(const char *visit_id, const char *start,        /* pagina 3 del report */
                  uint32_t missed, uint8_t rtc_ok);

#endif /* INC_OLED_UI_H_ */

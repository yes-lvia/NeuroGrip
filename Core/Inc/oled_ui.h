/*
 * oled_ui.h
 *
 *  NeuroGrip - Fase 4
 *  Driver leggero per display SSD1306 128x64 su I2C (HAL) e schermate dell'interfaccia.
 *  Aggiornamento RTC: UI_Welcome con data e ora, nuova UI_VisitInfo (pagina 4/4 del report).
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
#include "neurogrip_dsp.h"

/* ---------------------------------------------------------------------------
 * Parametri del display
 * ------------------------------------------------------------------------- */
#define SSD1306_I2C_ADDR        (0x3CU << 1)    /* indirizzo a 7 bit 0x3C (SA0 = 0), shiftato per la HAL */
#define SSD1306_TIMEOUT_MS      5U              /* una pagina richiede ~3 ms a 400 kHz */
#define SSD1306_WIDTH           128U
#define SSD1306_HEIGHT          64U
#define SSD1306_PAGES           8U              /* 8 pagine da 8 righe di pixel */

/* Byte di controllo I2C (datasheet SSD1306, par. 8.1.5): Co = 0, D/C# = 0 comando, 1 dato */
#define SSD1306_CTRL_CMD        0x00U
#define SSD1306_CTRL_DATA       0x40U

/* Testo: font 5x7 in una cella 6x8 -> 21 caratteri per riga, 8 righe */
#define OLED_CHAR_W             6U
#define OLED_CHAR_H             8U

/* ---------------------------------------------------------------------------
 * Driver
 * ------------------------------------------------------------------------- */
HAL_StatusTypeDef OLED_Init(I2C_HandleTypeDef *hi2c);   /* sequenza di inizializzazione (solo comandi) */
HAL_StatusTypeDef OLED_FlushBlocking(void);             /* invio completo (~25 ms): solo all'avvio     */
void    OLED_SetEnabled(uint8_t en);                    /* 0 = display assente: nessun traffico I2C   */
void    OLED_StartFrame(void);                          /* avvia l'invio non bloccante del framebuffer */
uint8_t OLED_Task(void);                                /* invia al massimo una pagina; 1 = inviata    */
uint8_t OLED_IsBusy(void);                              /* 1 = invio del frame in corso                */
uint32_t OLED_GetErrorCount(void);

/* ---------------------------------------------------------------------------
 * Grafica sul framebuffer (nessun accesso al bus)
 * color: 1 = pixel acceso, 0 = pixel spento
 * ------------------------------------------------------------------------- */
void OLED_Clear(void);
void OLED_SetPixel(int16_t x, int16_t y, uint8_t color);
void OLED_FillRect(int16_t x, int16_t y, int16_t w, int16_t h, uint8_t color);
void OLED_DrawRect(int16_t x, int16_t y, int16_t w, int16_t h, uint8_t color);
void OLED_DrawChar(int16_t x, int16_t y, char c, uint8_t scale, uint8_t color);
void OLED_DrawString(int16_t x, int16_t y, const char *s, uint8_t scale, uint8_t color);
const uint8_t *OLED_GetFramebuffer(void);               /* per il test su PC */

/* ---------------------------------------------------------------------------
 * Schermate dell'interfaccia
 * ------------------------------------------------------------------------- */
void UI_Welcome(const char *now, uint8_t rtc_ok);   /* now = "AAAA-MM-GG hh:mm:ss" */
void UI_Instructions(NG_Hand_t hand, NG_Test_t test);
void UI_Ready(NG_Hand_t hand, NG_Test_t test, uint8_t seconds_left);
void UI_Live(NG_Hand_t hand, NG_Test_t test, uint32_t elapsed_ms, uint32_t total_ms,
             const char *cue, float fsr_v, uint16_t faults);
void UI_Result(NG_Hand_t hand, NG_Test_t test, const HandMetrics_t *m, uint8_t valid, uint8_t can_retry);
void UI_HandSwitch(void);
void UI_Fault(uint16_t cause, uint16_t now);   /* causa dell'annullamento e stato attuale */
void UI_Report(uint8_t page, const DiagnosticReport_t *rep);    /* page 0, 1 e 2 */
void UI_VisitInfo(const char *visit_id, const char *start,        /* pagina 4 del report */
                  uint32_t missed, uint32_t imu_reinit, uint8_t rtc_ok);

#endif /* INC_OLED_UI_H_ */

/*
 * oled_ui.h
 *
 *  NeuroGrip - screens on the SSD1306 128x64 display (afiskon/stm32-ssd1306 library).
 *
 *  ssd1306_UpdateScreen() sends the whole screen and at 400 kHz blocks the CPU for about 25 ms,
 *  i.e. 5 samples. To avoid losing samples, the screen is sent one page (128 bytes, about 3 ms)
 *  at a time: OLED_Task() sends one page per sample, so a full screen takes 8 samples.
 */

#ifndef INC_OLED_UI_H_                                          /* Multiple inclusion guard */
#define INC_OLED_UI_H_                                          /* Marks the file as already included */

#include <stdint.h>                                             /* Fixed-width integer types */
#include "i2c.h"                                                /* HAL_StatusTypeDef and I2C handle */
#include "neurogrip_dsp.h"                                      /* Hand, test and result types */

HAL_StatusTypeDef OLED_Init(void);                              /* HAL_ERROR if the display does not respond */
void    OLED_StartFrame(void);                                  /* To be called after drawing: starts sending the screen */
uint8_t OLED_Task(void);                                        /* Sends one page; returns 0 if there is nothing to send */

/* Screens: they only write to the library RAM buffer, without I2C traffic */
void UI_Welcome(const char *now);                               /* Start screen with date and time */
void UI_Instructions(NG_Hand_t hand, NG_Test_t test);           /* Test instructions */
void UI_Ready(NG_Hand_t hand, NG_Test_t test, uint32_t seconds_left);  /* Countdown */
/* Test in progress */
void UI_Live(NG_Hand_t hand, NG_Test_t test, uint32_t elapsed_ms, uint32_t total_ms, const char *cue);
/* Test result */
void UI_Result(NG_Hand_t hand, NG_Test_t test, const HandMetrics_t *m, uint8_t valid, uint8_t can_retry);
void UI_HandSwitch(void);                                       /* Switch to the left hand */
void UI_Fault(uint16_t cause, uint16_t now);                    /* Sensor fault */
void UI_ReportValues(const DiagnosticReport_t *rep);            /* Page 1: DX (right) and SX (left) values */
void UI_ReportAlerts(const DiagnosticReport_t *rep);            /* Page 2: DX (right) and SX (left) alerts */

#endif                                                          /* INC_OLED_UI_H_ */

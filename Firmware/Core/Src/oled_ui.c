/*
 * oled_ui.c
 *
 *  NeuroGrip - screens on the SSD1306 128x64 display (afiskon/stm32-ssd1306 library).
 */

#include <math.h>                                               /* fmaxf */
#include <stdio.h>                                              /* snprintf */
#include <string.h>                                             /* strlen and strcpy */
#include "oled_ui.h"                                            /* Module interface */
#include "ssd1306.h"                                            /* Display library */
#include "ssd1306_fonts.h"                                      /* Library fonts */

#define N_PAGES     (SSD1306_HEIGHT / 8)                        /* 64 rows / 8 = 8 pages */

static uint8_t next_page = N_PAGES;                             /* N_PAGES = no transfer in progress */


/* ---------------------------------------------------------------------------
 * Display management
 * ------------------------------------------------------------------------- */

HAL_StatusTypeDef OLED_Init(void)                               /* Display initialization */
{
    /* Checks the presence at 0x3C */
    if (HAL_I2C_IsDeviceReady(&SSD1306_I2C_PORT, SSD1306_I2C_ADDR, 3, SSD1306_I2C_TIMEOUT) != HAL_OK)
        return HAL_ERROR;                                       /* Display missing */

    ssd1306_Init();                                             /* Configures and clears the display */
    return HAL_OK;                                              /* Display ready */
}

void OLED_StartFrame(void)                                      /* Starts sending the screen */
{
    next_page = 0;                                              /* Restarts from the first page */
}

uint8_t OLED_Task(void)                                         /* Sends one page */
{
    if (next_page >= N_PAGES)                                   /* All pages sent */
        return 0;                                               /* Nothing to send */

    ssd1306_UpdatePage(next_page);                              /* Sends the current page */
    next_page++;                                                /* Moves to the next page */
    return 1;                                                   /* Page sent */
}


/* ---------------------------------------------------------------------------
 * Helper functions
 * ------------------------------------------------------------------------- */

/* Writes a text */
static void text(uint8_t x, uint8_t y, const char *s, SSD1306_Font_t font, SSD1306_COLOR color)
{
    ssd1306_SetCursor(x, y);                                    /* Sets the cursor */
    ssd1306_WriteString((char *)s, font, color);                /* Writes to the buffer */
}

/* Text line 0..7 (6x8 font, 21 characters) */
static void line(uint8_t row, const char *s)                    /* Writes a line */
{
    text(0, (uint8_t)(row * 8U), s, Font_6x8, White);           /* Line height: 8 pixels */
}

/* Title bar: text on the left and on the right, inverted colors */
static void header(const char *left, const char *right)         /* Title bar */
{
    ssd1306_Fill(Black);                                        /* Clears the buffer */
    ssd1306_FillRectangle(0, 0, 127, 7, White);                 /* Filled bar at the top */
    text(1, 0, left, Font_6x8, Black);                          /* Text on the left */
    text((uint8_t)(127U - strlen(right) * 6U), 0, right, Font_6x8, Black);  /* Right-aligned text */
}

static const char *hand_name(NG_Hand_t hand)                    /* Hand abbreviation */
{
    return (hand == HAND_RIGHT) ? "DX" : "SX";                  /* DX = right, SX = left */
}

/* Title of a test, for example "PROVA 2/3 PINZA      DX" */
static void test_header(const char *prefix, NG_Hand_t hand, NG_Test_t test)  /* Title of a test */
{
    static const char *names[] = { "-", "RIPOSO", "PINZA", "TAPPING" };  /* Names in NG_Test_t order */
    char title[22];                                             /* Title text */

    /* Combines prefix, number and name */
    snprintf(title, sizeof(title), "%s %u/3 %s", prefix, (unsigned)test, names[test]);
    header(title, hand_name(hand));                             /* Draws the bar */
}


/* ---------------------------------------------------------------------------
 * Visit screens
 * ------------------------------------------------------------------------- */

void UI_Welcome(const char *now)                                /* Start screen */
{
    ssd1306_Fill(Black);                                        /* Clears the buffer */
    text(14, 2, "NeuroGrip", Font_11x18, White);                /* Device name */
    line(3, "Supporto diagnostico");                            /* Device purpose */
    line(4, now);                                               /* Date and time */
    line(6, " Inizio: mano DX");                                /* Starting hand */
    line(7, " B1 breve: avvia");                                /* Start command */
}

void UI_Instructions(NG_Hand_t hand, NG_Test_t test)            /* Test instructions */
{
    test_header("PROVA", hand, test);                           /* Title bar */

    if (test == TEST_REST)                                      /* Test 1: rest */
    {
        line(2, "Braccio appoggiato,");                         /* Arm position */
        line(3, "mano rilassata,");                             /* Hand position */
        line(4, "dita ferme. 10 s");                            /* Finger position and duration */
        line(5, "Display: MANO FERMA");                         /* Cue during the test */
    }
    else if (test == TEST_PINCH)                                /* Test 2: pinch */
    {
        line(2, "Indice contro pollice");                       /* Finger position */
        line(3, "Display STRINGI:");                            /* Squeeze cue */
        line(4, "forte e mantieni.");                           /* Required action */
        line(5, "Display RILASCIA:");                           /* Release cue */
        line(6, "apri subito. 10 s");                           /* Required action and duration */
    }
    else                                                        /* Test 3: tapping */
    {
        line(2, "Batti indice/pollice");                        /* Required movement */
        line(3, "piu' ampio e veloce");                         /* How to perform it */
        line(4, "possibile per 15 s.");                         /* Duration */
        line(5, "Display VIA!: inizia");                        /* Start cue */
        line(6, "Display STOP: fine");                          /* Stop cue */
    }
    line(7, "B1 breve: pronto");                                /* Confirm command */
}

void UI_Ready(NG_Hand_t hand, NG_Test_t test, uint32_t seconds_left)  /* Countdown */
{
    char num[12];                                               /* Number text */

    test_header("PROVA", hand, test);                           /* Title bar */
    line(2, "    Inizio tra");                                  /* Introductory text */
    snprintf(num, sizeof(num), "%lu", (unsigned long)seconds_left);  /* Converts the seconds to text */
    text(56, 26, num, Font_16x26, White);                       /* Number in large font */
}

/* Test in progress: remaining time, progress bar, cue and real-time signals */
/* Screen of the running test */
void UI_Live(NG_Hand_t hand, NG_Test_t test, uint32_t elapsed_ms, uint32_t total_ms, const char *cue)
{
    const DSP_Outputs_t *out = DSP_GetOutputs();                /* Current filtered signals */
    char buf[32];                                               /* Temporary text */

    test_header("PROVA", hand, test);                           /* Title bar */

    /* Remaining seconds, rounded up */
    snprintf(buf, sizeof(buf), "%2lu s", (unsigned long)((total_ms - elapsed_ms + 999U) / 1000U));
    text(42, 9, buf, Font_11x18, White);                        /* Time in medium font */

    ssd1306_DrawRectangle(0, 28, 127, 34, White);               /* Progress bar frame */
    /* Filling proportional to the elapsed time */
    ssd1306_FillRectangle(2, 30, (uint8_t)(2U + elapsed_ms * 123U / total_ms), 32, White);

    /* Centered cue: characters are 11 pixels wide */
    text((uint8_t)((128U - strlen(cue) * 11U) / 2U), 36, cue, Font_11x18, White);  /* Cue for the patient */

    if (test == TEST_REST)                                      /* Test 1: rest */
        snprintf(buf, sizeof(buf), "Tremore %.3f g", (double)out->acc_bp);  /* Instantaneous tremor */
    else                                                        /* Tests 2 and 3 */
        /* Instantaneous force, non-negative */
        snprintf(buf, sizeof(buf), "Forza %.0f uS", (double)fmaxf(out->fsr_lp, 0.0f));
    line(7, buf);                                               /* Writes the last line */
}

/* Test result */
void UI_Result(NG_Hand_t hand, NG_Test_t test, const HandMetrics_t *m, uint8_t valid, uint8_t can_retry)
{
    char buf[32];                                               /* Temporary text */

    test_header("ESITO", hand, test);                           /* Title bar */

    if (!valid)                                                 /* Invalid test */
    {
        line(3, "Prova NON valida");                            /* Reports the negative outcome */
        line(7, can_retry ? "B1 breve: ripeti" : "B1 breve: avanti");  /* Repeat or move on */
        return;                                                 /* No value to show */
    }

    if (test == TEST_REST)                                      /* Test 1: rest */
    {
        snprintf(buf, sizeof(buf), "Tremore %.3f g", (double)m->value[BIO_TREMOR]);  /* Tremor amplitude */
        line(2, buf);                                           /* Writes line 2 */
        snprintf(buf, sizeof(buf), "Frequenza %.1f Hz", (double)m->tremor_freq_hz);  /* Tremor frequency */
        line(3, buf);                                           /* Writes line 3 */
    }
    else if (test == TEST_PINCH)                                /* Test 2: pinch */
    {
        snprintf(buf, sizeof(buf), "Forza %.0f uS", (double)m->pinch_force_us);  /* Mean force */
        line(2, buf);                                           /* Writes line 2 */
        /* Pinch instability */
        snprintf(buf, sizeof(buf), "Instabilita' %.1f %%", (double)m->value[BIO_INSTAB]);
        line(3, buf);                                           /* Writes line 3 */
        snprintf(buf, sizeof(buf), "Rilascio %.0f ms", (double)m->value[BIO_RELEASE]);  /* Release time */
        line(4, buf);                                           /* Writes line 4 */
    }
    else                                                        /* Test 3: tapping */
    {
        snprintf(buf, sizeof(buf), "Colpi %u", (unsigned)m->tap_count);  /* Number of taps */
        line(2, buf);                                           /* Writes line 2 */
        snprintf(buf, sizeof(buf), "Frequenza %.2f Hz", (double)m->value[BIO_TAP_FREQ]);  /* Tap frequency */
        line(3, buf);                                           /* Writes line 3 */
        snprintf(buf, sizeof(buf), "Decremento %.0f %%", (double)m->value[BIO_TAP_DECR]);  /* Decrement */
        line(4, buf);                                           /* Writes line 4 */
    }
    line(5, "Prova VALIDA");                                    /* Positive outcome */
    line(7, "B1 breve: avanti");                                /* Command to continue */
}

void UI_HandSwitch(void)                                        /* Hand switch */
{
    header("CAMBIO MANO", "SX");                                /* Title bar */
    line(2, "Mano DX completata.");                             /* Right hand finished */
    line(3, "Spostare ditale FSR e");                           /* Moving the force sensor */
    line(4, "fascia IMU sulla");                                /* Moving the IMU */
    line(5, "mano SINISTRA.");                                  /* Hand to be tested */
    line(7, "B1 breve: continua");                              /* Command to continue */
}

void UI_Fault(uint16_t cause, uint16_t now)                     /* Sensor fault */
{
    header("ERRORE SENSORE", "");                               /* Title bar */
    if (cause & FAULT_FSR_OPEN)   line(2, "FSR scollegato");    /* FSR not connected */
    if (cause & FAULT_FSR_SHORT)  line(2, "FSR in corto");      /* FSR short circuit */
    if (cause & FAULT_IMU_I2C)    line(3, "IMU non risponde");  /* IMU I2C error */
    if (cause & FAULT_IMU_ID)     line(3, "IMU non riconosciuto");  /* Wrong IMU identifier */
    line(5, "Prova annullata.");                                /* Test interrupted */
    line(6, now ? "Controllare i cavi" : "Sensori OK");         /* Current sensor status */
    if (!now)                                                   /* Fault cleared */
        line(7, "B1 breve: ripeti");                            /* Command to repeat */
}


/* ---------------------------------------------------------------------------
 * Final report: one line per biomarker, DX (right) and SX (left) columns
 * ------------------------------------------------------------------------- */

void UI_ReportValues(const DiagnosticReport_t *rep)             /* Report: values page */
{
    /* Labels in NG_Bio_t order */
    static const char *label[N_BIO]  = { "Tremore g", "Instab. %", "Rilasc ms", "Tap Hz", "Decrem. %" };
    /* Formats in NG_Bio_t order */
    static const char *format[N_BIO] = { "%.3f", "%.1f", "%.0f", "%.2f", "%.0f" };
    char value[2][12];                                          /* Right and left value texts */
    char buf[40];                                               /* Line text */

    header("REPORT 1/2", "DX    SX");                           /* Title bar with the columns */
    for (uint8_t i = 0; i < N_BIO; i++)                         /* For each biomarker */
    {
        for (uint8_t h = 0; h < 2U; h++)                        /* Right hand, then left hand */
        {
            if (rep->hand[h].valid[i])                          /* Valid measurement */
                /* Converts the value to text */
                snprintf(value[h], sizeof(value[h]), format[i], (double)rep->hand[h].value[i]);
            else                                                /* Invalid measurement */
                strcpy(value[h], "--");                         /* No value */
        }
        /* Combines label and two columns */
        snprintf(buf, sizeof(buf), "%-9s%6s%6s", label[i], value[HAND_RIGHT], value[HAND_LEFT]);
        line((uint8_t)(i + 1U), buf);                           /* Writes the biomarker line */
    }
    line(7, "B1 breve: alert");                                 /* Command for page 2 */
}

void UI_ReportAlerts(const DiagnosticReport_t *rep)             /* Report: alerts page */
{
    /* Labels in NG_Bio_t order */
    static const char *label[N_BIO] = { "Tremore", "Instabilita'", "Rilascio lento", "Tapping lento", "Decremento" };
    const char *flag[2];                                        /* Right and left alert texts */
    char buf[40];                                               /* Line text */

    header("REPORT 2/2", "DX SX");                              /* Title bar with the columns */
    for (uint8_t i = 0; i < N_BIO; i++)                         /* For each biomarker */
    {
        for (uint8_t h = 0; h < 2U; h++)                        /* Right hand, then left hand */
        {
            if (!rep->hand[h].valid[i])                         /* Invalid measurement */
                flag[h] = "--";                                 /* No outcome */
            else                                                /* Valid measurement */
                flag[h] = rep->hand[h].alert[i] ? "SI" : "no";  /* SI (yes) = value beyond the threshold */
        }
        /* Combines label and outcomes */
        snprintf(buf, sizeof(buf), "%-16s%s %s", label[i], flag[HAND_RIGHT], flag[HAND_LEFT]);
        line((uint8_t)(i + 1U), buf);                           /* Writes the biomarker line */
    }
    line(6, rep->asymmetry ? "Asimmetria DX/SX: SI" : "Asimmetria DX/SX: no");  /* Result of the right/left comparison */
    line(7, "Esito non diagnostico");                           /* Disclaimer */
}

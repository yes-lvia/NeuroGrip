/*
 * oled_ui.c
 *
 *  NeuroGrip - screens on the SSD1306 128x64 display (afiskon/stm32-ssd1306 library).
 */

#include <math.h>
#include <stdio.h>
#include <string.h>
#include "oled_ui.h"
#include "ssd1306.h"
#include "ssd1306_fonts.h"

#define N_PAGES     (SSD1306_HEIGHT / 8)                        /* 64 rows / 8 = 8 pages */

static uint8_t next_page = N_PAGES;                             /* N_PAGES = no transfer in progress */


/* ---------------------------------------------------------------------------
 * Display management
 * ------------------------------------------------------------------------- */

HAL_StatusTypeDef OLED_Init(void)
{
    if (HAL_I2C_IsDeviceReady(&SSD1306_I2C_PORT, SSD1306_I2C_ADDR, 3, SSD1306_I2C_TIMEOUT) != HAL_OK)
        return HAL_ERROR;                                       /* Display missing */

    ssd1306_Init();
    return HAL_OK;
}

void OLED_StartFrame(void)
{
    next_page = 0;
}

uint8_t OLED_Task(void)
{
    if (next_page >= N_PAGES)
        return 0;                                               /* Nothing to send */

    ssd1306_UpdatePage(next_page);
    next_page++;
    return 1;
}


/* ---------------------------------------------------------------------------
 * Helper functions
 * ------------------------------------------------------------------------- */

/* Writes a text */
static void text(uint8_t x, uint8_t y, const char *s, SSD1306_Font_t font, SSD1306_COLOR color)
{
    ssd1306_SetCursor(x, y);
    ssd1306_WriteString((char *)s, font, color);
}

/* Text line 0..7 (6x8 font, 21 characters) */
static void line(uint8_t row, const char *s)
{
    text(0, (uint8_t)(row * 8U), s, Font_6x8, White);
}

/* Title bar: text on the left and on the right, inverted colors */
static void header(const char *left, const char *right)
{
    ssd1306_Fill(Black);
    ssd1306_FillRectangle(0, 0, 127, 7, White);
    text(1, 0, left, Font_6x8, Black);
    text((uint8_t)(127U - strlen(right) * 6U), 0, right, Font_6x8, Black);
}

/* Hand abbreviation */
static const char *hand_name(NG_Hand_t hand)
{
    return (hand == HAND_RIGHT) ? "RH" : "LH";                  /* RH = right hand, LH = left hand */
}

/* Title of a test, for example "TEST 2/3 PINCH      RH" */
static void test_header(const char *prefix, NG_Hand_t hand, NG_Test_t test)
{
    static const char *names[] = { "-", "REST", "PINCH", "TAPPING" };
    char title[22];

    snprintf(title, sizeof(title), "%s %u/3 %s", prefix, (unsigned)test, names[test]);
    header(title, hand_name(hand));
}


/* ---------------------------------------------------------------------------
 * Visit screens
 * ------------------------------------------------------------------------- */

void UI_Welcome(const char *now)
{
    ssd1306_Fill(Black);
    text(14, 2, "NeuroGrip", Font_11x18, White);
    line(3, "Motor sign assessment");
    line(4, now);
    line(6, " Start: right hand");
    line(7, " B1 short: start");
}

void UI_Instructions(NG_Hand_t hand, NG_Test_t test)
{
    test_header("TEST", hand, test);

    if (test == TEST_REST)
    {
        line(2, "Arm supported,");
        line(3, "hand relaxed,");
        line(4, "fingers still. 10 s");
        line(5, "Display: HOLD STILL");
    }
    else if (test == TEST_PINCH)
    {
        line(2, "Index against thumb");
        line(3, "Display SQUEEZE:");
        line(4, "press hard and hold.");
        line(5, "Display RELEASE:");
        line(6, "open at once. 10 s");
    }
    else                                                        /* Test 3: tapping */
    {
        line(2, "Tap index on thumb");
        line(3, "as wide and fast");
        line(4, "as possible for 15 s.");
        line(5, "Display GO!: start");
        line(6, "Display STOP: end");
    }
    line(7, "B1 short: ready");
}

void UI_Ready(NG_Hand_t hand, NG_Test_t test, uint32_t seconds_left)
{
    char num[12];

    test_header("TEST", hand, test);
    line(2, "     Starting in");
    snprintf(num, sizeof(num), "%lu", (unsigned long)seconds_left);
    text(56, 26, num, Font_16x26, White);
}

/* Test in progress: remaining time, progress bar, cue and real-time signals */
void UI_Live(NG_Hand_t hand, NG_Test_t test, uint32_t elapsed_ms, uint32_t total_ms, const char *cue)
{
    const DSP_Outputs_t *out = DSP_GetOutputs();
    char buf[32];

    test_header("TEST", hand, test);

    /* Remaining seconds, rounded up */
    snprintf(buf, sizeof(buf), "%2lu s", (unsigned long)((total_ms - elapsed_ms + 999U) / 1000U));
    text(42, 9, buf, Font_11x18, White);

    ssd1306_DrawRectangle(0, 28, 127, 34, White);
    ssd1306_FillRectangle(2, 30, (uint8_t)(2U + elapsed_ms * 123U / total_ms), 32, White);

    /* Centered cue: characters are 11 pixels wide */
    text((uint8_t)((128U - strlen(cue) * 11U) / 2U), 36, cue, Font_11x18, White);

    if (test == TEST_REST)
        snprintf(buf, sizeof(buf), "Tremor %.3f g", (double)out->acc_bp);
    else                                                        /* Tests 2 and 3 */
        snprintf(buf, sizeof(buf), "Force %.0f uS", (double)fmaxf(out->fsr_lp, 0.0f));
    line(7, buf);
}

void UI_Result(NG_Hand_t hand, NG_Test_t test, const HandMetrics_t *m, uint8_t valid, uint8_t can_retry)
{
    char buf[32];

    test_header("RESULT", hand, test);

    if (!valid)
    {
        line(3, "Test NOT valid");
        line(7, can_retry ? "B1 short: repeat" : "B1 short: next");
        return;
    }

    if (test == TEST_REST)
    {
        snprintf(buf, sizeof(buf), "Tremor %.3f g", (double)m->value[BIO_TREMOR]);
        line(2, buf);
        snprintf(buf, sizeof(buf), "Frequency %.1f Hz", (double)m->tremor_freq_hz);
        line(3, buf);
    }
    else if (test == TEST_PINCH)
    {
        snprintf(buf, sizeof(buf), "Force %.0f uS", (double)m->pinch_force_us);
        line(2, buf);
        snprintf(buf, sizeof(buf), "Instability %.1f %%", (double)m->value[BIO_INSTAB]);
        line(3, buf);
        snprintf(buf, sizeof(buf), "Release %.0f ms", (double)m->value[BIO_RELEASE]);
        line(4, buf);
    }
    else                                                        /* Test 3: tapping */
    {
        snprintf(buf, sizeof(buf), "Taps %u", (unsigned)m->tap_count);
        line(2, buf);
        snprintf(buf, sizeof(buf), "Frequency %.2f Hz", (double)m->value[BIO_TAP_FREQ]);
        line(3, buf);
        snprintf(buf, sizeof(buf), "Decrement %.0f %%", (double)m->value[BIO_TAP_DECR]);
        line(4, buf);
    }
    line(5, "Test VALID");
    line(7, "B1 short: next");
}

void UI_HandSwitch(void)
{
    header("CHANGE HAND", "LH");
    line(2, "Right hand completed.");
    line(3, "Move FSR cap and IMU");
    line(4, "strap (back of hand)");
    line(5, "to the LEFT hand.");
    line(7, "B1 short: continue");
}

void UI_Fault(uint16_t cause, uint16_t now)
{
    header("SENSOR FAULT", "");
    if (cause & FAULT_FSR_OPEN)   line(2, "FSR disconnected");
    if (cause & FAULT_FSR_SHORT)  line(2, "FSR short circuit");
    if (cause & FAULT_IMU_I2C)    line(3, "IMU not responding");
    if (cause & FAULT_IMU_ID)     line(3, "IMU not recognized");
    line(5, "Test cancelled.");
    /* The disconnected-FSR check is active only during the pinch, so this fault is always cleared here:
     * the operator must check the cable before repeating the test. */
    line(6, (now || (cause & FAULT_FSR_OPEN)) ? "Check the cables" : "Sensors OK");
    if (!now)                                                   /* No active fault */
        line(7, "B1 short: repeat");
}


/* ---------------------------------------------------------------------------
 * Final report: one line per biomarker, RH (right hand) and LH (left hand) columns
 * ------------------------------------------------------------------------- */

void UI_ReportValues(const DiagnosticReport_t *rep)
{
    /* Labels in NG_Bio_t order */
    static const char *label[N_BIO]  = { "Tremor g", "Instab. %", "Rel. ms", "Tap Hz", "Decrem. %" };
    static const char *format[N_BIO] = { "%.3f", "%.1f", "%.0f", "%.2f", "%.0f" };
    char value[2][12];
    char buf[40];

    header("REPORT 1/2", "RH    LH");
    for (uint8_t i = 0; i < N_BIO; i++)
    {
        for (uint8_t h = 0; h < 2U; h++)
        {
            if (rep->hand[h].valid[i])
                snprintf(value[h], sizeof(value[h]), format[i], (double)rep->hand[h].value[i]);
            else
                strcpy(value[h], "--");
        }
        snprintf(buf, sizeof(buf), "%-9s%6s%6s", label[i], value[HAND_RIGHT], value[HAND_LEFT]);
        line((uint8_t)(i + 1U), buf);
    }
    line(7, "B1 short: alerts");
}

void UI_ReportAlerts(const DiagnosticReport_t *rep)
{
    /* Labels in NG_Bio_t order */
    static const char *label[N_BIO] = { "Tremor", "Instability", "Slow release", "Slow tapping", "Decrement" };
    const char *flag[2];
    char buf[40];

    header("REPORT 2/2", "RH  LH");
    for (uint8_t i = 0; i < N_BIO; i++)
    {
        for (uint8_t h = 0; h < 2U; h++)
        {
            if (!rep->hand[h].valid[i])
                flag[h] = "--";
            else
                flag[h] = rep->hand[h].alert[i] ? "YES" : "no";  /* YES = value beyond the threshold */
        }
        snprintf(buf, sizeof(buf), "%-14s%3s %3s", label[i], flag[HAND_RIGHT], flag[HAND_LEFT]);
        line((uint8_t)(i + 1U), buf);
    }
    line(6, rep->asymmetry ? "Asymmetry RH/LH: YES" : "Asymmetry RH/LH: no");
    line(7, "Not a diagnosis");
}

/*
 * oled_ui.c
 *
 *  NeuroGrip - Fase 4
 *  Driver SSD1306 128x64 (I2C, HAL) con invio a pagine e schermate dell'interfaccia.
 *  Aggiornamento RTC: data e ora nella schermata iniziale, pagina 3/3 del report (dati visita).
 *  Aggiornamento LED: le indicazioni al paziente sono in caratteri grandi nella schermata live.
 *
 *  Riferimenti: datasheet SSD1306 rev. 1.1 (par. 8.1.5 interfaccia I2C, cap. 10 comandi)
 *  e application note SSD1306 rev. 0.4 (Fig. 2, sequenza di inizializzazione).
 */

#include <stdio.h>
#include <string.h>
#include "oled_ui.h"
#include "ssd1306_fonts.h"

/* ===========================================================================
 * Stato del driver
 * ========================================================================= */
static uint8_t  enabled   = 0;
static uint8_t  busy      = 0;
static uint8_t  next_page = 0;


/* ===========================================================================
 * API del driver
 * ========================================================================= */

HAL_StatusTypeDef OLED_Init(void)
{
    busy    = 0;
    enabled = 0;

    if (HAL_I2C_IsDeviceReady(&SSD1306_I2C_PORT, SSD1306_I2C_ADDR, 3, SSD1306_I2C_TIMEOUT) != HAL_OK)
        return HAL_ERROR;

    ssd1306_Init();
    enabled = 1;
    return HAL_OK;
}

void OLED_SetEnabled(uint8_t en)
{
    enabled = (en != 0U) ? 1U : 0U;
    if (!enabled)
        busy = 0;
}

void OLED_StartFrame(void)
{
    if (enabled && !busy)
    {
        busy = 1;
        next_page = 0;
    }
}

uint8_t OLED_Task(void)
{
    if (!busy)
        return 0;

    ssd1306_UpdatePage(next_page);

    next_page++;
    if (next_page >= SSD1306_HEIGHT / 8)
        busy = 0;
    return 1;
}

uint8_t OLED_IsBusy(void)
{
    return busy;
}


/* ===========================================================================
 * Schermate
 * ========================================================================= */

static void text(uint8_t x, uint8_t y, const char *s, SSD1306_Font_t font, SSD1306_COLOR color)
{
    ssd1306_SetCursor(x, y);
    ssd1306_WriteString((char *)s, font, color);
}

static const char *hand_name(NG_Hand_t h)  { return (h == HAND_RIGHT) ? "DX" : "SX"; }

static const char *test_name(NG_Test_t t)
{
    switch (t)
    {
        case TEST_REST:    return "RIPOSO";
        case TEST_PINCH:   return "PINZA";
        case TEST_TAPPING: return "TAPPING";
        default:           return "-";
    }
}

/* Barra di titolo in negativo (testo spento su fondo acceso) */
static void header(const char *left, const char *right)
{
    ssd1306_FillRectangle(0, 0, 127, 7, White);
    text(1, 0, left, Font_6x8, Black);
    if (right != NULL)
        text((uint8_t)(127U - strlen(right) * Font_6x8.width), 0, right, Font_6x8, Black);
}

/* Testo a riga fissa (riga 0..7, 21 caratteri) */
static void line(uint8_t row, const char *s)
{
    text(0, (uint8_t)(row * Font_6x8.height), s, Font_6x8, White);
}

void UI_Welcome(const char *now, uint8_t rtc_ok)
{
    ssd1306_Fill(Black);
    text(14, 2, "NeuroGrip", Font_11x18, White);
    line(3, "Supporto diagnostico");
    line(4, rtc_ok ? now : "Orologio non valido");     /* "AAAA-MM-GG hh:mm:ss" = 19 caratteri */
    line(6, " Inizio: mano DX");
    line(7, " B1 breve: avvia");
}

void UI_Instructions(NG_Hand_t hand, NG_Test_t test)
{
    char title[22];

    ssd1306_Fill(Black);
    snprintf(title, sizeof(title), "PROVA %u/3 %s", (unsigned)test, test_name(test));
    header(title, hand_name(hand));

    switch (test)
    {
        case TEST_REST:
            line(2, "Braccio appoggiato,");
            line(3, "mano rilassata,");
            line(4, "dita ferme. 10 s");
            line(5, "Display: MANO FERMA");
            break;
        case TEST_PINCH:
            line(2, "Indice contro pollice");
            line(3, "Display STRINGI:");
            line(4, "forte e mantieni.");
            line(5, "Display RILASCIA:");
            line(6, "apri subito. 10 s");
            break;
        case TEST_TAPPING:
            line(2, "Batti indice/pollice");
            line(3, "piu' ampio e veloce");
            line(4, "possibile per 15 s.");
            line(5, "Display VIA!: inizia");
            line(6, "Display STOP: fine");
            break;
        default:
            break;
    }
    line(7, "B1 breve: pronto");
}

void UI_Ready(NG_Hand_t hand, NG_Test_t test, uint8_t seconds_left)
{
    char title[22], num[4];

    ssd1306_Fill(Black);
    snprintf(title, sizeof(title), "PROVA %u/3 %s", (unsigned)test, test_name(test));
    header(title, hand_name(hand));
    line(2, "    Inizio tra");
    snprintf(num, sizeof(num), "%u", (unsigned)seconds_left);
    text(56, 26, num, Font_16x26, White);
}

void UI_Live(NG_Hand_t hand, NG_Test_t test, uint32_t elapsed_ms, uint32_t total_ms,
             const char *cue, float fsr_us, uint16_t faults, uint8_t full)
{
    static const char *last_cue = NULL;
    char buf[32];
    uint32_t left_s = (total_ms > elapsed_ms) ? ((total_ms - elapsed_ms + 999U) / 1000U) : 0U;
    uint32_t bar_w  = ((elapsed_ms * 124U) / ((total_ms > 0U) ? total_ms : 1U));

    if (full)
    {
        ssd1306_Fill(Black);
        snprintf(buf, sizeof(buf), "P%u %s", (unsigned)test, test_name(test));
        header(buf, hand_name(hand));
        ssd1306_DrawRectangle(0, 28, 127, 34, White);
        last_cue = NULL;
    }

    /* Tempo residuo */
    snprintf(buf, sizeof(buf), "%2lu s", (unsigned long)left_s);
    text(42, 9, buf, Font_11x18, White);

    /* Barra di avanzamento */
    if (bar_w > 124U) bar_w = 124U;
    if (bar_w > 0U)
        ssd1306_FillRectangle(2, 30, (uint8_t)(1U + bar_w), 32, White);

    /* Indicazione per il paziente in caratteri grandi (fino a 10 caratteri) */
    if ((cue != NULL) && (cue != last_cue))
    {
        int pad = (strlen(cue) < 10U) ? (int)(10U - strlen(cue)) / 2 : 0;
        snprintf(buf, sizeof(buf), "%*s%-*.10s", pad, "", 10 - pad, cue);
        text(9, 36, buf, Font_11x18, White);
        last_cue = cue;
    }

    /* Stato sensori */
    if (fsr_us < 0.0f)
        fsr_us = 0.0f;              /* rumore attorno a 0 dopo il filtraggio */
    snprintf(buf, sizeof(buf), "FSR%5.0fuS %s IMU %s", (double)fsr_us,
             (faults & FAULT_MASK_FSR) ? "!!" : "ok",
             (faults & (FAULT_IMU_I2C | FAULT_IMU_ID)) ? "!!" : "ok");
    line(7, buf);
}

void UI_Result(NG_Hand_t hand, NG_Test_t test, const HandMetrics_t *m, uint8_t valid, uint8_t can_retry)
{
    char buf[22];

    ssd1306_Fill(Black);
    snprintf(buf, sizeof(buf), "ESITO P%u %s", (unsigned)test, test_name(test));
    header(buf, hand_name(hand));

    switch (test)
    {
        case TEST_REST:
            snprintf(buf, sizeof(buf), "Tremore %.3f g", (double)m->tremor_rms_g);       line(2, buf);
            snprintf(buf, sizeof(buf), "Frequenza %.1f Hz", (double)m->tremor_freq_hz);  line(3, buf);
            snprintf(buf, sizeof(buf), "Riposo %.0f%%", (double)(100.0f * m->rest_relaxed_frac)); line(4, buf);
            break;
        case TEST_PINCH:
            snprintf(buf, sizeof(buf), "Picco %.0f uS", (double)m->pinch_peak_us);       line(2, buf);
            snprintf(buf, sizeof(buf), "Instab. %.2f %%", (double)m->instab_pct);        line(3, buf);
            snprintf(buf, sizeof(buf), "Rilascio %.0f ms", (double)m->release_ms);       line(4, buf);
            break;
        case TEST_TAPPING:
            snprintf(buf, sizeof(buf), "Colpi %u  %.2f Hz", m->tap_count, (double)m->tap_freq_hz); line(2, buf);
            snprintf(buf, sizeof(buf), "SE ampiezza %.0f%%", (double)m->se_amp_pct);    line(3, buf);
            snprintf(buf, sizeof(buf), "SE velocita' %.0f%%", (double)m->se_vel_pct);   line(4, buf);
            break;
        default:
            break;
    }

    line(5, valid ? "Prova VALIDA" : "Prova NON valida");
    line(7, (!valid && can_retry) ? "B1 breve: ripeti" : "B1 breve: avanti");
}

void UI_HandSwitch(void)
{
    ssd1306_Fill(Black);
    header("CAMBIO MANO", "SX");
    line(2, "Mano DX completata.");
    line(3, "Spostare ditale FSR e");
    line(4, "fascia IMU sulla");
    line(5, "mano SINISTRA.");
    line(7, "B1 breve: continua");
}

void UI_Fault(uint16_t cause, uint16_t now)
{
    uint8_t r = 1;

    ssd1306_Fill(Black);
    header("ERRORE SENSORE", NULL);
    line(r++, "Causa:");
    if ((cause & FAULT_FSR_OPEN) && (r < 5U))  line(r++, " FSR scollegato");
    if ((cause & FAULT_FSR_SHORT) && (r < 5U)) line(r++, " FSR in corto");
    if ((cause & FAULT_IMU_I2C) && (r < 5U))   line(r++, " IMU non risponde");
    if ((cause & FAULT_IMU_ID) && (r < 5U))    line(r++, " IMU non riconosciuto");
    line(5, now ? "Stato: guasto attivo" : "Stato: sensori OK");
    line(6, "Prova annullata.");
    line(7, now ? "Controllare i cavi" : "B1 breve: ripeti");
}

/* Valore numerico in un campo di 6 caratteri, "--" se la prova non e' valida */
static void fmt_val(char *dst, size_t n, uint8_t valid, float v, uint8_t decimals)
{
    /* Mezza unita' dell'ultima cifra: valori negativi piu' piccoli verrebbero stampati come "-0" */
    static const float half_lsb[4] = { 0.5f, 0.05f, 0.005f, 0.0005f };

    if ((v < 0.0f) && (v > -half_lsb[decimals & 3U]))
        v = 0.0f;
    if (!valid)
        snprintf(dst, n, "%6s", "--");
    else
        snprintf(dst, n, "%6.*f", (int)decimals, (double)v);
}

static void fmt_score(char *dst, size_t n, uint8_t valid, uint8_t score)
{
    if (!valid)
        snprintf(dst, n, "--");
    else
        snprintf(dst, n, " %u", (unsigned)(score % 10U));
}

static void row3(uint8_t row, const char *label, uint8_t vr, float r, uint8_t vl, float l, uint8_t dec)
{
    char a[8], b[8], buf[24];
    fmt_val(a, sizeof(a), vr, r, dec);
    fmt_val(b, sizeof(b), vl, l, dec);
    snprintf(buf, sizeof(buf), "%-9.9s%s%s", label, a, b);
    line(row, buf);
}

void UI_Report(uint8_t page, const DiagnosticReport_t *rep)
{
    const HandMetrics_t *R = &rep->hand[HAND_RIGHT];
    const HandMetrics_t *L = &rep->hand[HAND_LEFT];
    char buf[32], dx[4], sx[4], gl[4];

    ssd1306_Fill(Black);

    if (page == 0U)
    {
        /* Pagina 1: i 4 biomarcatori, DX contro SX */
        header("REPORT 1/3", "DX    SX");
        row3(1, "Tremore g", R->rest_valid,  R->tremor_rms_g, L->rest_valid,  L->tremor_rms_g, 3);
        row3(2, "Instab %",  R->pinch_valid, R->instab_pct,   L->pinch_valid, L->instab_pct,   1);
        row3(3, "Rilasc ms", R->pinch_valid, R->release_ms,   L->pinch_valid, L->release_ms,   0);
        row3(4, "Tap Hz",    R->tap_valid,   R->tap_freq_hz,  L->tap_valid,   L->tap_freq_hz,  2);
        row3(5, "SE amp %",  R->tap_valid,   R->se_amp_pct,   L->tap_valid,   L->se_amp_pct,   0);
        row3(6, "SE vel %",  R->tap_valid,   R->se_vel_pct,   L->tap_valid,   L->se_vel_pct,   0);
        line(7, "B1 pag. / lungo reset");
        return;
    }

    /* Pagina 2: asimmetria, alert, score */
    header("REPORT 2/3", "ASIM %");
    snprintf(buf, sizeof(buf), "Tre%+6.0f Ins%+6.0f", (double)rep->ai_tremor_pct, (double)rep->ai_instab_pct);
    line(1, buf);
    snprintf(buf, sizeof(buf), "Ril%+6.0f Tap%+6.0f", (double)rep->ai_release_pct, (double)rep->ai_tap_freq_pct);
    line(2, buf);
    snprintf(buf, sizeof(buf), "SEa%+6.0f SEv%+6.0f", (double)rep->diff_se_amp_pp, (double)rep->diff_se_vel_pp);
    line(3, buf);

    /* Alert attivi come sigle di 3 lettere */
    strcpy(buf, "AL:");
    if (rep->alert_flags == ALERT_NONE)            strcat(buf, " nessuno");
    if (rep->alert_flags & ALERT_REST_TREMOR)      strcat(buf, " TRE");
    if (rep->alert_flags & ALERT_SLOW_RELEASE)     strcat(buf, " RIL");
    if (rep->alert_flags & ALERT_ISO_INSTAB)       strcat(buf, " INS");
    if (rep->alert_flags & ALERT_TAP_DECREMENT)    strcat(buf, " DEC");
    line(4, buf);
    strcpy(buf, "   ");
    if (rep->alert_flags & ALERT_TAP_SLOW)         strcat(buf, " LEN");
    if (rep->alert_flags & ALERT_ASYMMETRY)        strcat(buf, " ASI");
    if (rep->alert_flags & ALERT_INCOMPLETE)       strcat(buf, " INC");
    line(5, buf);

    fmt_score(dx, sizeof(dx), R->score_valid, R->score);
    fmt_score(sx, sizeof(sx), L->score_valid, L->score);
    fmt_score(gl, sizeof(gl), R->score_valid || L->score_valid, rep->score_global);
    snprintf(buf, sizeof(buf), "Score DX%s SX%s G%s", dx, sx, gl);
    line(6, buf);
    line(7, "Indicativo, non UPDRS");
}

void UI_VisitInfo(const char *visit_id, const char *start, uint32_t missed, uint8_t rtc_ok)
{
    char buf[32];

    ssd1306_Fill(Black);
    header("REPORT 3/3", "VISITA");
    snprintf(buf, sizeof(buf), "ID %s", visit_id);
    line(1, buf);
    line(2, "Inizio:");
    line(3, start);
    line(4, rtc_ok ? "Orologio RTC: ok" : "Orologio RTC: NO");
    snprintf(buf, sizeof(buf), "Campioni persi %lu", (unsigned long)missed);
    line(5, buf);
    line(7, "Dati completi: su PC");
}

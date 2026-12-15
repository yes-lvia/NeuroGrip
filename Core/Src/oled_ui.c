/*
 * oled_ui.c
 *
 *  NeuroGrip - Fase 4
 *  Driver SSD1306 128x64 (I2C, HAL) con invio a pagine e schermate dell'interfaccia.
 *  Aggiornamento RTC: data e ora nella schermata iniziale, pagina 4/4 del report (dati visita).
 *  Revisione: latenza di decontrazione (prova 2) e calo di frequenza (prova 3) a display.
 *  Aggiornamento LED: le indicazioni al paziente sono in caratteri grandi nella schermata live.
 *
 *  Riferimenti: datasheet SSD1306 rev. 1.1 (par. 8.1.5 interfaccia I2C, cap. 10 comandi)
 *  e application note SSD1306 rev. 0.4 (Fig. 2, sequenza di inizializzazione).
 */

#include <stdio.h>
#include <string.h>
#include "oled_ui.h"

/* ===========================================================================
 * Font ASCII 5x7 (caratteri 0x20..0x7E). Ogni carattere = 5 colonne,
 * bit 0 = riga superiore. Il byte coincide con l'organizzazione verticale
 * della memoria GDDRAM del SSD1306 (1 byte = 8 pixel in colonna).
 * ========================================================================= */
static const uint8_t font5x7[95][5] =
{
    {0x00,0x00,0x00,0x00,0x00}, /* ' ' */ {0x00,0x00,0x5F,0x00,0x00}, /* ! */
    {0x00,0x07,0x00,0x07,0x00}, /* "   */ {0x14,0x7F,0x14,0x7F,0x14}, /* # */
    {0x24,0x2A,0x7F,0x2A,0x12}, /* $   */ {0x23,0x13,0x08,0x64,0x62}, /* % */
    {0x36,0x49,0x55,0x22,0x50}, /* &   */ {0x00,0x05,0x03,0x00,0x00}, /* ' */
    {0x00,0x1C,0x22,0x41,0x00}, /* (   */ {0x00,0x41,0x22,0x1C,0x00}, /* ) */
    {0x08,0x2A,0x1C,0x2A,0x08}, /* *   */ {0x08,0x08,0x3E,0x08,0x08}, /* + */
    {0x00,0x50,0x30,0x00,0x00}, /* ,   */ {0x08,0x08,0x08,0x08,0x08}, /* - */
    {0x00,0x60,0x60,0x00,0x00}, /* .   */ {0x20,0x10,0x08,0x04,0x02}, /* / */
    {0x3E,0x51,0x49,0x45,0x3E}, /* 0   */ {0x00,0x42,0x7F,0x40,0x00}, /* 1 */
    {0x42,0x61,0x51,0x49,0x46}, /* 2   */ {0x21,0x41,0x45,0x4B,0x31}, /* 3 */
    {0x18,0x14,0x12,0x7F,0x10}, /* 4   */ {0x27,0x45,0x45,0x45,0x39}, /* 5 */
    {0x3C,0x4A,0x49,0x49,0x30}, /* 6   */ {0x01,0x71,0x09,0x05,0x03}, /* 7 */
    {0x36,0x49,0x49,0x49,0x36}, /* 8   */ {0x06,0x49,0x49,0x29,0x1E}, /* 9 */
    {0x00,0x36,0x36,0x00,0x00}, /* :   */ {0x00,0x56,0x36,0x00,0x00}, /* ; */
    {0x08,0x14,0x22,0x41,0x00}, /* <   */ {0x14,0x14,0x14,0x14,0x14}, /* = */
    {0x00,0x41,0x22,0x14,0x08}, /* >   */ {0x02,0x01,0x51,0x09,0x06}, /* ? */
    {0x32,0x49,0x79,0x41,0x3E}, /* @   */ {0x7E,0x11,0x11,0x11,0x7E}, /* A */
    {0x7F,0x49,0x49,0x49,0x36}, /* B   */ {0x3E,0x41,0x41,0x41,0x22}, /* C */
    {0x7F,0x41,0x41,0x22,0x1C}, /* D   */ {0x7F,0x49,0x49,0x49,0x41}, /* E */
    {0x7F,0x09,0x09,0x09,0x01}, /* F   */ {0x3E,0x41,0x49,0x49,0x7A}, /* G */
    {0x7F,0x08,0x08,0x08,0x7F}, /* H   */ {0x00,0x41,0x7F,0x41,0x00}, /* I */
    {0x20,0x40,0x41,0x3F,0x01}, /* J   */ {0x7F,0x08,0x14,0x22,0x41}, /* K */
    {0x7F,0x40,0x40,0x40,0x40}, /* L   */ {0x7F,0x02,0x0C,0x02,0x7F}, /* M */
    {0x7F,0x04,0x08,0x10,0x7F}, /* N   */ {0x3E,0x41,0x41,0x41,0x3E}, /* O */
    {0x7F,0x09,0x09,0x09,0x06}, /* P   */ {0x3E,0x41,0x51,0x21,0x5E}, /* Q */
    {0x7F,0x09,0x19,0x29,0x46}, /* R   */ {0x46,0x49,0x49,0x49,0x31}, /* S */
    {0x01,0x01,0x7F,0x01,0x01}, /* T   */ {0x3F,0x40,0x40,0x40,0x3F}, /* U */
    {0x1F,0x20,0x40,0x20,0x1F}, /* V   */ {0x3F,0x40,0x38,0x40,0x3F}, /* W */
    {0x63,0x14,0x08,0x14,0x63}, /* X   */ {0x07,0x08,0x70,0x08,0x07}, /* Y */
    {0x61,0x51,0x49,0x45,0x43}, /* Z   */ {0x00,0x7F,0x41,0x41,0x00}, /* [ */
    {0x02,0x04,0x08,0x10,0x20}, /* \   */ {0x00,0x41,0x41,0x7F,0x00}, /* ] */
    {0x04,0x02,0x01,0x02,0x04}, /* ^   */ {0x40,0x40,0x40,0x40,0x40}, /* _ */
    {0x00,0x01,0x02,0x04,0x00}, /* `   */ {0x20,0x54,0x54,0x54,0x78}, /* a */
    {0x7F,0x48,0x44,0x44,0x38}, /* b   */ {0x38,0x44,0x44,0x44,0x20}, /* c */
    {0x38,0x44,0x44,0x48,0x7F}, /* d   */ {0x38,0x54,0x54,0x54,0x18}, /* e */
    {0x08,0x7E,0x09,0x01,0x02}, /* f   */ {0x0C,0x52,0x52,0x52,0x3E}, /* g */
    {0x7F,0x08,0x04,0x04,0x78}, /* h   */ {0x00,0x44,0x7D,0x40,0x00}, /* i */
    {0x20,0x40,0x44,0x3D,0x00}, /* j   */ {0x7F,0x10,0x28,0x44,0x00}, /* k */
    {0x00,0x41,0x7F,0x40,0x00}, /* l   */ {0x7C,0x04,0x18,0x04,0x78}, /* m */
    {0x7C,0x08,0x04,0x04,0x78}, /* n   */ {0x38,0x44,0x44,0x44,0x38}, /* o */
    {0x7C,0x14,0x14,0x14,0x08}, /* p   */ {0x08,0x14,0x14,0x18,0x7C}, /* q */
    {0x7C,0x08,0x04,0x04,0x08}, /* r   */ {0x48,0x54,0x54,0x54,0x20}, /* s */
    {0x04,0x3F,0x44,0x40,0x20}, /* t   */ {0x3C,0x40,0x40,0x20,0x7C}, /* u */
    {0x1C,0x20,0x40,0x20,0x1C}, /* v   */ {0x3C,0x40,0x30,0x40,0x3C}, /* w */
    {0x44,0x28,0x10,0x28,0x44}, /* x   */ {0x0C,0x50,0x50,0x50,0x3C}, /* y */
    {0x44,0x64,0x54,0x4C,0x44}, /* z   */ {0x00,0x08,0x36,0x41,0x00}, /* { */
    {0x00,0x00,0x7F,0x00,0x00}, /* |   */ {0x00,0x41,0x36,0x08,0x00}, /* } */
    {0x02,0x01,0x02,0x04,0x02}  /* ~   */
};

/* ===========================================================================
 * Stato del driver
 * ========================================================================= */
static I2C_HandleTypeDef *i2c_oled = NULL;
static uint8_t  fb[SSD1306_PAGES][SSD1306_WIDTH];  /* framebuffer: fb[pagina][colonna] */
static uint8_t  enabled   = 0;
static uint8_t  busy      = 0;
static uint8_t  next_page = 0;
static uint32_t err_count = 0;

/* Sequenza di inizializzazione (application note SSD1306, Fig. 2; DAh = 12h per 128x64) */
static const uint8_t init_cmds[] =
{
    0xAE,           /* display OFF                                           */
    0xD5, 0x80,     /* clock divide ratio / frequenza oscillatore            */
    0xA8, 0x3F,     /* multiplex ratio = 64                                  */
    0xD3, 0x00,     /* display offset = 0                                    */
    0x40,           /* display start line = 0                                */
    0x8D, 0x14,     /* charge pump abilitata (moduli alimentati a 3.3-5 V)   */
    0x20, 0x02,     /* page addressing mode (valore di reset)                */
    0xA1,           /* segment re-map: colonna 127 -> SEG0                   */
    0xC8,           /* scansione COM invertita (immagine non capovolta)      */
    0xDA, 0x12,     /* COM pins: configurazione alternativa (128x64)         */
    0x81, 0x7F,     /* contrasto                                             */
    0xD9, 0xF1,     /* pre-charge con charge pump interna                    */
    0xDB, 0x20,     /* VCOMH deselect ~0.77 VCC (valore di reset)            */
    0xA4,           /* uscita da RAM (non "entire display ON")               */
    0xA6            /* display normale (non invertito)                       */
    /* Il comando 0xAF (display ON) e' inviato da OLED_Init solo dopo aver scritto
     * tutta la memoria del display: la GDDRAM all'accensione contiene valori casuali */
};


/* ===========================================================================
 * Accesso al bus
 * ========================================================================= */



static HAL_StatusTypeDef write_bytes(uint8_t ctrl, const uint8_t *data, uint16_t len)
{
    if (i2c_oled == NULL)
        return HAL_ERROR;
    /* Il byte di controllo e' trasmesso come "indirizzo di memoria" da 8 bit */
    return HAL_I2C_Mem_Write(i2c_oled, SSD1306_I2C_ADDR, ctrl, I2C_MEMADD_SIZE_8BIT,
                             (uint8_t *)data, len, SSD1306_TIMEOUT_MS);
}

static HAL_StatusTypeDef send_page(uint8_t page)
{
    /* Page addressing mode: pagina 'page', colonna 0 (nibble basso 00h, nibble alto 10h) */
    uint8_t cmd[3] = { (uint8_t)(0xB0U | page), 0x00U, 0x10U };

    if (write_bytes(SSD1306_CTRL_CMD, cmd, 3) != HAL_OK)
        return HAL_ERROR;
    return write_bytes(SSD1306_CTRL_DATA, fb[page], SSD1306_WIDTH);
}


/* ===========================================================================
 * API del driver
 * ========================================================================= */

HAL_StatusTypeDef OLED_Init(I2C_HandleTypeDef *hi2c)
{
    if (hi2c == NULL)
        return HAL_ERROR;

    i2c_oled = hi2c;
    busy = 0;

    const uint8_t display_on = 0xAF;

    /* 1. Configurazione, con il display ancora spento */
    if (write_bytes(SSD1306_CTRL_CMD, init_cmds, sizeof(init_cmds)) != HAL_OK)
    {
        enabled = 0;
        err_count++;
        return HAL_ERROR;
    }

    /* 2. Scrittura di tutte le 8 pagine della GDDRAM (~25 ms a 400 kHz): all'avvio il
     *    framebuffer e' vuoto (schermo nero), dopo un guasto contiene l'ultima schermata */
    enabled = 1;
    if (OLED_FlushBlocking() != HAL_OK)
    {
        enabled = 0;        /* il display resta spento: nessun contenuto casuale visibile */
        return HAL_ERROR;
    }

    /* 3. Accensione */
    if (write_bytes(SSD1306_CTRL_CMD, &display_on, 1) != HAL_OK)
    {
        enabled = 0;
        err_count++;
        return HAL_ERROR;
    }
    return HAL_OK;
}

HAL_StatusTypeDef OLED_FlushBlocking(void)
{
    if (!enabled)
        return HAL_ERROR;
    for (uint8_t p = 0; p < SSD1306_PAGES; p++)
    {
        if (send_page(p) != HAL_OK)
        {
            err_count++;
            return HAL_ERROR;
        }
    }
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

    if (send_page(next_page) != HAL_OK)
    {
        err_count++;
        busy = 0;           /* frame abbandonato: sara' ritrasmesso al prossimo aggiornamento */
        return 1;
    }

    next_page++;
    if (next_page >= SSD1306_PAGES)
        busy = 0;
    return 1;
}

uint8_t  OLED_IsBusy(void)        { return busy; }
uint32_t OLED_GetErrorCount(void) { return err_count; }
const uint8_t *OLED_GetFramebuffer(void) { return &fb[0][0]; }


/* ===========================================================================
 * Grafica
 * ========================================================================= */

void OLED_Clear(void)
{
    memset(fb, 0, sizeof(fb));
}

void OLED_SetPixel(int16_t x, int16_t y, uint8_t color)
{
    if ((x < 0) || (y < 0) || (x >= (int16_t)SSD1306_WIDTH) || (y >= (int16_t)SSD1306_HEIGHT))
        return;
    if (color)
        fb[y >> 3][x] |=  (uint8_t)(1U << (y & 7));
    else
        fb[y >> 3][x] &= (uint8_t)~(1U << (y & 7));
}

void OLED_FillRect(int16_t x, int16_t y, int16_t w, int16_t h, uint8_t color)
{
    for (int16_t j = y; j < y + h; j++)
        for (int16_t i = x; i < x + w; i++)
            OLED_SetPixel(i, j, color);
}

void OLED_DrawRect(int16_t x, int16_t y, int16_t w, int16_t h, uint8_t color)
{
    for (int16_t i = x; i < x + w; i++)
    {
        OLED_SetPixel(i, y, color);
        OLED_SetPixel(i, y + h - 1, color);
    }
    for (int16_t j = y; j < y + h; j++)
    {
        OLED_SetPixel(x, j, color);
        OLED_SetPixel(x + w - 1, j, color);
    }
}

void OLED_DrawChar(int16_t x, int16_t y, char c, uint8_t scale, uint8_t color)
{
    if ((c < 0x20) || (c > 0x7E))
        c = '?';

    for (uint8_t col = 0; col < 5U; col++)
    {
        uint8_t bits = font5x7[(uint8_t)c - 0x20U][col];
        for (uint8_t row = 0; row < 7U; row++)
        {
            if (bits & (1U << row))
                OLED_FillRect((int16_t)(x + col * scale), (int16_t)(y + row * scale),
                              scale, scale, color);
        }
    }
}

void OLED_DrawString(int16_t x, int16_t y, const char *s, uint8_t scale, uint8_t color)
{
    while (*s != '\0')
    {
        OLED_DrawChar(x, y, *s, scale, color);
        x = (int16_t)(x + OLED_CHAR_W * scale);
        s++;
    }
}


/* ===========================================================================
 * Schermate
 * ========================================================================= */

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
    OLED_FillRect(0, 0, 128, 8, 1);
    OLED_DrawString(1, 0, left, 1, 0);
    if (right != NULL)
        OLED_DrawString((int16_t)(127 - (int16_t)(strlen(right) * OLED_CHAR_W)), 0, right, 1, 0);
}

/* Testo a riga fissa (riga 0..7, 21 caratteri) */
static void line(uint8_t row, const char *s)
{
    OLED_DrawString(0, (int16_t)(row * OLED_CHAR_H), s, 1, 1);
}

void UI_Welcome(const char *now, uint8_t rtc_ok)
{
    OLED_Clear();
    OLED_DrawString(10, 2, "NeuroGrip", 2, 1);
    line(3, "Supporto diagnostico");
    line(4, rtc_ok ? now : "Orologio non valido");     /* "AAAA-MM-GG hh:mm:ss" = 19 caratteri */
    line(6, " Inizio: mano DX");
    line(7, " B1 breve: avvia");
}

void UI_Instructions(NG_Hand_t hand, NG_Test_t test)
{
    char title[22];

    OLED_Clear();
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

    OLED_Clear();
    snprintf(title, sizeof(title), "PROVA %u/3 %s", (unsigned)test, test_name(test));
    header(title, hand_name(hand));
    line(2, "    Inizio tra");
    snprintf(num, sizeof(num), "%u", (unsigned)seconds_left);
    OLED_DrawString(52, 28, num, 4, 1);
}

void UI_Live(NG_Hand_t hand, NG_Test_t test, uint32_t elapsed_ms, uint32_t total_ms,
             const char *cue, float fsr_v, uint16_t faults)
{
    char buf[22];
    uint32_t left_s = (total_ms > elapsed_ms) ? ((total_ms - elapsed_ms + 999U) / 1000U) : 0U;
    int16_t  bar_w  = (int16_t)((elapsed_ms * 124U) / ((total_ms > 0U) ? total_ms : 1U));

    OLED_Clear();
    snprintf(buf, sizeof(buf), "P%u %s", (unsigned)test, test_name(test));
    header(buf, hand_name(hand));

    /* Tempo residuo */
    snprintf(buf, sizeof(buf), "%2lu s", (unsigned long)left_s);
    OLED_DrawString(40, 11, buf, 2, 1);

    /* Barra di avanzamento */
    OLED_DrawRect(0, 27, 128, 7, 1);
    if (bar_w > 124) bar_w = 124;
    OLED_FillRect(2, 29, bar_w, 3, 1);

    /* Indicazione per il paziente in caratteri doppi (fino a 10 caratteri) */
    if (cue != NULL)
    {
        uint8_t sc = (strlen(cue) <= 10U) ? 2U : 1U;
        OLED_DrawString((int16_t)((128 - (int16_t)(strlen(cue) * OLED_CHAR_W * sc)) / 2), 38, cue, sc, 1);
    }

    /* Stato sensori */
    if (fsr_v < 0.0f)
        fsr_v = 0.0f;               /* rumore attorno a 0 V dopo il filtraggio */
    snprintf(buf, sizeof(buf), "FSR %.2fV %s IMU %s", (double)fsr_v,
             (faults & FAULT_MASK_FSR) ? "!!" : "ok",
             (faults & (FAULT_IMU_I2C | FAULT_IMU_ID)) ? "!!" : "ok");
    line(7, buf);
}

void UI_Result(NG_Hand_t hand, NG_Test_t test, const HandMetrics_t *m, uint8_t valid, uint8_t can_retry)
{
    char buf[22];

    OLED_Clear();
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
            snprintf(buf, sizeof(buf), "Mantenim. %.2f V", (double)m->pinch_hold_v);     line(2, buf);
            snprintf(buf, sizeof(buf), "Instab. %.2f %%", (double)m->instab_pct);        line(3, buf);
            snprintf(buf, sizeof(buf), "Latenza %.0f ms", (double)m->latency_ms);        line(4, buf);
            snprintf(buf, sizeof(buf), "Rilascio %.0f ms", (double)m->release_ms);       line(5, buf);
            break;
        case TEST_TAPPING:
            snprintf(buf, sizeof(buf), "Colpi %u  %.2f Hz", m->tap_count, (double)m->tap_freq_hz); line(2, buf);
            snprintf(buf, sizeof(buf), "SE ampiezza %.0f%%", (double)m->se_amp_pct);    line(3, buf);
            snprintf(buf, sizeof(buf), "SE velocita' %.0f%%", (double)m->se_vel_pct);   line(4, buf);
            snprintf(buf, sizeof(buf), "SE frequenza %.0f%%", (double)m->se_freq_pct);  line(5, buf);
            break;
        default:
            break;
    }

    line(6, valid ? "Prova VALIDA" : "Prova NON valida");
    line(7, (!valid && can_retry) ? "B1 breve: ripeti" : "B1 breve: avanti");
}

void UI_HandSwitch(void)
{
    OLED_Clear();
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

    OLED_Clear();
    header("ERRORE SENSORE", NULL);
    line(r++, "Causa:");
    if ((cause & FAULT_FSR_OPEN) && (r < 5U))  line(r++, " FSR scollegato");
    if ((cause & FAULT_FSR_SHORT) && (r < 5U)) line(r++, " FSR in corto");
    if ((cause & FAULT_IMU_I2C) && (r < 5U))   line(r++, " IMU non risponde");
    if ((cause & FAULT_IMU_ID) && (r < 5U))    line(r++, " IMU non riconosciuto");
    if ((cause & FAULT_ADC) && (r < 5U))       line(r++, " ADC fermo");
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
    char buf[32];

    OLED_Clear();

    if (page == 0U)
    {
        /* Pagina 1: prove 1 e 2, DX contro SX */
        header("REPORT 1/4", "DX    SX");
        row3(1, "Tremore g", R->rest_valid,  R->tremor_rms_g,   L->rest_valid,  L->tremor_rms_g,   3);
        row3(2, "Trem. Hz",  R->rest_valid,  R->tremor_freq_hz, L->rest_valid,  L->tremor_freq_hz, 1);
        row3(3, "Instab %",  R->pinch_valid, R->instab_pct,     L->pinch_valid, L->instab_pct,     1);
        row3(4, "Latenz ms", R->pinch_valid, R->latency_ms,     L->pinch_valid, L->latency_ms,     0);
        row3(5, "Rilasc ms", R->pinch_valid, R->release_ms,     L->pinch_valid, L->release_ms,     0);
        line(7, "Indicativo, non UPDRS");
        return;
    }

    if (page == 1U)
    {
        /* Pagina 2: prova 3 (finger tapping), DX contro SX */
        header("REPORT 2/4", "DX    SX");
        row3(1, "Colpi",     R->tap_valid, (float)R->tap_count, L->tap_valid, (float)L->tap_count, 0);
        row3(2, "Tap Hz",    R->tap_valid, R->tap_freq_hz,  L->tap_valid, L->tap_freq_hz,  2);
        row3(3, "SE amp %",  R->tap_valid, R->se_amp_pct,   L->tap_valid, L->se_amp_pct,   0);
        row3(4, "SE vel %",  R->tap_valid, R->se_vel_pct,   L->tap_valid, L->se_vel_pct,   0);
        row3(5, "SE freq %", R->tap_valid, R->se_freq_pct,  L->tap_valid, L->se_freq_pct,  0);
        line(7, "B1 pag. / lungo reset");
        return;
    }

    /* Pagina 3: asimmetria, alert, score */
    header("REPORT 3/4", "ASIM %");
    snprintf(buf, sizeof(buf), "Tre%+6.0f Ins%+6.0f", (double)rep->ai_tremor_pct, (double)rep->ai_instab_pct);
    line(1, buf);
    snprintf(buf, sizeof(buf), "Lat%+6.0f Ril%+6.0f", (double)rep->ai_latency_pct, (double)rep->ai_release_pct);
    line(2, buf);
    snprintf(buf, sizeof(buf), "Tap%+6.0f SEa%+6.0f", (double)rep->ai_tap_freq_pct, (double)rep->diff_se_amp_pp);
    line(3, buf);
    snprintf(buf, sizeof(buf), "SEv%+6.0f SEf%+6.0f", (double)rep->diff_se_vel_pp, (double)rep->diff_se_freq_pp);
    line(4, buf);

    /* Alert attivi come sigle di 3 lettere */
    strcpy(buf, "AL:");
    if (rep->alert_flags == ALERT_NONE)            strcat(buf, " nessuno");
    if (rep->alert_flags & ALERT_REST_TREMOR)      strcat(buf, " TRE");
    if (rep->alert_flags & ALERT_SLOW_RELEASE)     strcat(buf, " RIL");
    if (rep->alert_flags & ALERT_ISO_INSTAB)       strcat(buf, " INS");
    if (rep->alert_flags & ALERT_TAP_DECREMENT)    strcat(buf, " DEC");
    line(5, buf);
    strcpy(buf, "   ");
    if (rep->alert_flags & ALERT_TAP_SLOW)         strcat(buf, " LEN");
    if (rep->alert_flags & ALERT_ASYMMETRY)        strcat(buf, " ASI");
    if (rep->alert_flags & ALERT_INCOMPLETE)       strcat(buf, " INC");
    line(6, buf);

    snprintf(buf, sizeof(buf), "Score DX %u SX %u G %u", R->score, L->score, rep->score_global);
    line(7, buf);
}

void UI_VisitInfo(const char *visit_id, const char *start, uint32_t missed, uint32_t imu_reinit, uint8_t rtc_ok)
{
    char buf[32];

    OLED_Clear();
    header("REPORT 4/4", "VISITA");
    snprintf(buf, sizeof(buf), "ID %s", visit_id);
    line(1, buf);
    line(2, "Inizio:");
    line(3, start);
    line(4, rtc_ok ? "Orologio RTC: ok" : "Orologio RTC: NO");
    snprintf(buf, sizeof(buf), "Campioni persi %lu", (unsigned long)missed);
    line(5, buf);
    snprintf(buf, sizeof(buf), "Riavvii IMU %lu", (unsigned long)imu_reinit);
    line(6, buf);
    line(7, "Dati completi: su PC");
}

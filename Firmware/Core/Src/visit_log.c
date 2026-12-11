/*
 * visit_log.c
 *
 *  NeuroGrip - Aggiornamento RTC e registrazione su PC
 *  Data e ora degli eventi (DS1307) e comandi UART per la sincronizzazione dell'orologio.
 */

#include <stdio.h>
#include <string.h>
#include "main.h"
#include "ds1307.h"
#include "visit_log.h"

static uint8_t rtc_ok = 0;
static char    visit_id[VLOG_ID_LEN]       = "nessuna";
static char    visit_start[VLOG_TIME_LEN]  = "---------- --:--:--";

/* Ricezione: la ISR riempie line_buf; a fine riga la copia in cmd_buf e alza cmd_ready */
static char             line_buf[VLOG_CMD_LEN];
static uint8_t          line_len = 0;
static char             cmd_buf[VLOG_CMD_LEN];
static volatile uint8_t cmd_ready = 0;


/* ===========================================================================
 * Funzioni di supporto
 * ========================================================================= */

/* Giorno della settimana 1..7 (1 = domenica, convenzione libera del DS1307)
 * con il metodo di Sakamoto per il calendario gregoriano */
static uint8_t day_of_week(uint16_t y, uint8_t m, uint8_t d)
{
    static const uint8_t t[12] = { 0, 3, 2, 5, 0, 3, 5, 1, 4, 6, 2, 4 };
    if (m < 3U)
        y--;
    return (uint8_t)(((y + y / 4U - y / 100U + y / 400U + t[m - 1U] + d) % 7U) + 1U);
}

static uint8_t read_rtc(DS1307_DateTimeTypeDef *dt)
{
    rtc_ok = (ds1307rtc_get_date_time(dt) == DS1307_OK) ? 1U : 0U;
    return rtc_ok;
}

static void format_time(const DS1307_DateTimeTypeDef *dt, char *buf, size_t len)
{
    snprintf(buf, len, "20%02u-%02u-%02u %02u:%02u:%02u",
             dt->year, dt->month, dt->date, dt->hours, dt->minutes, dt->seconds);
}

static void cmd_settime(const char *arg)
{
    unsigned y, mo, d, h, mi, s;
    DS1307_DateTimeTypeDef dt;
    char now[VLOG_TIME_LEN];

    if ((sscanf(arg, "%u-%u-%u %u:%u:%u", &y, &mo, &d, &h, &mi, &s) != 6) ||
        (y < 2000U) || (y > 2099U) || (mo < 1U) || (mo > 12U) || (d < 1U) || (d > 31U) ||
        (h > 23U) || (mi > 59U) || (s > 59U))
    {
        printf("# ERR SETTIME formato: SETTIME AAAA-MM-GG hh:mm:ss\r\n");
        return;
    }

    dt.year    = (uint8_t)(y - 2000U);
    dt.month   = (uint8_t)mo;
    dt.date    = (uint8_t)d;
    dt.hours   = (uint8_t)h;
    dt.minutes = (uint8_t)mi;
    dt.seconds = (uint8_t)s;
    dt.day     = day_of_week((uint16_t)y, (uint8_t)mo, (uint8_t)d);

    if (ds1307rtc_set_date_time(&dt) != DS1307_OK)
    {
        rtc_ok = 0;
        printf("# ERR SETTIME: DS1307 non risponde\r\n");
        return;
    }
    VisitLog_Now(now, sizeof(now));
    printf("# OK SETTIME %s\r\n", now);
}


/* ===========================================================================
 * API
 * ========================================================================= */

uint8_t VisitLog_Init(I2C_HandleTypeDef *hi2c_rtc)
{
    DS1307_DateTimeTypeDef dt;

    if (ds1307rtc_init(hi2c_rtc) != DS1307_OK)
        rtc_ok = 0;
    else
        (void)read_rtc(&dt);

    VisitLog_Event("BOOT", -1, 0);
    return rtc_ok;
}

uint8_t VisitLog_RtcOk(void)
{
    return rtc_ok;
}

void VisitLog_Now(char *buf, size_t len)
{
    DS1307_DateTimeTypeDef dt;

    if (read_rtc(&dt))
        format_time(&dt, buf, len);
    else
        snprintf(buf, len, "---------- --:--:--");
}

void VisitLog_NewVisit(void)
{
    VisitLog_Now(visit_start, sizeof(visit_start));

    if (rtc_ok)
    {
        /* "AAAA-MM-GG hh:mm:ss" -> "AAAAMMGG-hhmmss" */
        const char *s = visit_start;
        snprintf(visit_id, sizeof(visit_id), "%.4s%.2s%.2s-%.2s%.2s%.2s",
                 s, s + 5, s + 8, s + 11, s + 14, s + 17);
    }
    else
    {
        /* Senza RTC l'identificativo deriva dal tempo dall'accensione */
        snprintf(visit_id, sizeof(visit_id), "T%lu", (unsigned long)(HAL_GetTick() / 1000U));
    }
}

const char *VisitLog_GetVisitId(void)    { return visit_id; }
const char *VisitLog_GetVisitStart(void) { return visit_start; }

void VisitLog_Event(const char *type, int8_t hand, uint8_t test)
{
    char now[VLOG_TIME_LEN];
    uint32_t tick;

    /* Lettura dell'RTC e del tick nello stesso istante (la lettura I2C dura ~1 ms) */
    VisitLog_Now(now, sizeof(now));
    tick = HAL_GetTick();

    printf("# EVT,%s,%s,%s,%u,%s,%lu\r\n", visit_id, type,
           (hand == 0) ? "DX" : (hand == 1) ? "SX" : "-",
           (unsigned)test, now, (unsigned long)tick);
}

void VisitLog_RxByteISR(uint8_t c)
{
    if (cmd_ready)
        return;                             /* comando precedente non ancora elaborato */

    if ((c == '\n') || (c == '\r'))
    {
        if (line_len > 0U)
        {
            memcpy(cmd_buf, line_buf, line_len);
            cmd_buf[line_len] = '\0';
            line_len = 0;
            cmd_ready = 1;
        }
        return;
    }

    if (line_len < (VLOG_CMD_LEN - 1U))
        line_buf[line_len++] = (char)c;
    else
        line_len = 0;                       /* riga troppo lunga: scartata */
}

void VisitLog_ProcessCommands(uint8_t allowed)
{
    char now[VLOG_TIME_LEN];

    if (!cmd_ready)
        return;

    if (!allowed)
        printf("# ERR prova in corso: comando ignorato\r\n");
    else if (strncmp(cmd_buf, "SETTIME ", 8) == 0)
        cmd_settime(&cmd_buf[8]);
    else if (strcmp(cmd_buf, "GETTIME") == 0)
    {
        VisitLog_Now(now, sizeof(now));
        printf("# TIME %s rtc=%u\r\n", now, rtc_ok);
    }
    else
        printf("# ERR comando sconosciuto: %s\r\n", cmd_buf);

    cmd_ready = 0;
}

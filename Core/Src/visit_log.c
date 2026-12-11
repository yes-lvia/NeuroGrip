/*
 * visit_log.c
 *
 *  NeuroGrip - Aggiornamento RTC e registrazione su PC
 *  Data e ora degli eventi della visita (DS1307, driver del corso).
 */

#include <stdio.h>
#include <string.h>
#include "main.h"
#include "ds1307.h"
#include "visit_log.h"

static uint8_t rtc_ok = 0;
static char    visit_id[VLOG_ID_LEN]       = "nessuna";
static char    visit_start[VLOG_TIME_LEN]  = "---------- --:--:--";


/* ===========================================================================
 * Funzioni di supporto
 * ========================================================================= */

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


/* ===========================================================================
 * API
 * ========================================================================= */

uint8_t VisitLog_Init(I2C_HandleTypeDef *hi2c_rtc)
{
    DS1307_DateTimeTypeDef dt;

    if (ds1307rtc_init(hi2c_rtc) != DS1307_OK)
    {
        rtc_ok = 0;
    }
    else
    {
        if (VLOG_SET_TIME)
        {
            /* Impostazione una tantum, come nell'esempio I2C_RTC_1 */
            dt.year    = VLOG_SET_YEAR;
            dt.month   = VLOG_SET_MONTH;
            dt.date    = VLOG_SET_DATE;
            dt.day     = VLOG_SET_DAY;
            dt.hours   = VLOG_SET_HOURS;
            dt.minutes = VLOG_SET_MINUTES;
            dt.seconds = VLOG_SET_SECONDS;
            ds1307rtc_set_date_time(&dt);
        }
        (void)read_rtc(&dt);
    }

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

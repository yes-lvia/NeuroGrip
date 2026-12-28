/*
 * visit_log.c
 *
 *  NeuroGrip - date and time of the visit events (DS1307 on I2C3).
 */

#include <stdio.h>
#include "main.h"
#include "ds1307.h"
#include "visit_log.h"

static DS1307_DateTimeTypeDef datetime;                         /* Last date and time read */
static uint8_t rtc_ok = 0;                                      /* 1 = valid time */
static char    visit_id[32] = "none";                        /* Visit identifier */


/* Updates datetime. If the CH bit (bit 7 of the seconds) is 1 the clock is stopped, i.e. the time
 * has never been set: the converted seconds are >= 80 and the reading is not valid. */
static void read_rtc(void)
{
    rtc_ok = (ds1307rtc_get_date_time(&datetime) == DS1307_OK) && (datetime.seconds <= 59U);
}

uint8_t VisitLog_Init(I2C_HandleTypeDef *hi2c_rtc)
{
    if (ds1307rtc_init(hi2c_rtc) != DS1307_OK)
        printf("DS1307 not detected\r\n");

    VisitLog_Event("BOOT", -1, 0);
    return rtc_ok;
}

uint8_t VisitLog_RtcOk(void)
{
    return rtc_ok;
}

void VisitLog_Now(char *buf)
{
    read_rtc();
    if (rtc_ok)
        /* Format YYYY-MM-DD hh:mm:ss */
        snprintf(buf, VLOG_TIME_LEN, "20%02u-%02u-%02u %02u:%02u:%02u", datetime.year, datetime.month,
                 datetime.date, datetime.hours, datetime.minutes, datetime.seconds);
    else
        snprintf(buf, VLOG_TIME_LEN, "---------- --:--:--");
}

void VisitLog_NewVisit(void)
{
    read_rtc();
    if (rtc_ok)
        /* Format YYYYMMDD-hhmmss */
        snprintf(visit_id, sizeof(visit_id), "20%02u%02u%02u-%02u%02u%02u", datetime.year, datetime.month,
                 datetime.date, datetime.hours, datetime.minutes, datetime.seconds);
    else
        /* Seconds since power-on */
        snprintf(visit_id, sizeof(visit_id), "T%lu", (unsigned long)(HAL_GetTick() / 1000U));
}

const char *VisitLog_GetVisitId(void)
{
    return visit_id;
}

void VisitLog_Event(const char *type, int8_t hand, uint8_t test)
{
    char now[VLOG_TIME_LEN];
    const char *hand_name = "-";

    if (hand == 0)
        hand_name = "RH";
    else if (hand == 1)
        hand_name = "LH";

    VisitLog_Now(now);
    printf("# EVT,%s,%s,%s,%u,%s,%lu\r\n", visit_id, type, hand_name, (unsigned)test, now,
           (unsigned long)HAL_GetTick());
}

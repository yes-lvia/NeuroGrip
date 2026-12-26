/*
 * visit_log.c
 *
 *  NeuroGrip - date and time of the visit events (DS1307 on I2C3).
 */

#include <stdio.h>                                              /* printf and snprintf */
#include "main.h"                                               /* HAL functions */
#include "ds1307.h"                                             /* DS1307 driver */
#include "visit_log.h"                                          /* Module interface */

static DS1307_DateTimeTypeDef datetime;                         /* Last date and time read */
static uint8_t rtc_ok = 0;                                      /* 1 = valid time */
static char    visit_id[32] = "nessuna";                        /* Visit identifier */


/* Updates datetime. If the CH bit (bit 7 of the seconds) is 1 the clock is stopped, i.e. the time
 * has never been set: the converted seconds are >= 80 and the reading is not valid. */
static void read_rtc(void)                                      /* Clock reading */
{
    /* Valid if the reading succeeds and the clock is running */
    rtc_ok = (ds1307rtc_get_date_time(&datetime) == DS1307_OK) && (datetime.seconds <= 59U);
}

uint8_t VisitLog_Init(I2C_HandleTypeDef *hi2c_rtc)              /* Clock initialization */
{
    if (ds1307rtc_init(hi2c_rtc) != DS1307_OK)                  /* DS1307 missing */
        printf("DS1307 non rilevato\r\n");                      /* Reports the error over the UART */

    VisitLog_Event("BOOT", -1, 0);                              /* Records the power-on */
    return rtc_ok;                                              /* Returns the time validity */
}

uint8_t VisitLog_RtcOk(void)                                    /* Clock status */
{
    return rtc_ok;                                              /* 1 = valid time */
}

void VisitLog_Now(char *buf)                                    /* Date and time as text */
{
    read_rtc();                                                 /* Updates date and time */
    if (rtc_ok)                                                 /* Valid time */
        /* Format YYYY-MM-DD hh:mm:ss */
        snprintf(buf, VLOG_TIME_LEN, "20%02u-%02u-%02u %02u:%02u:%02u", datetime.year, datetime.month,
                 /* Day, hours, minutes and seconds */
                 datetime.date, datetime.hours, datetime.minutes, datetime.seconds);
    else                                                        /* Time not available */
        snprintf(buf, VLOG_TIME_LEN, "---------- --:--:--");    /* Placeholder text */
}

void VisitLog_NewVisit(void)                                    /* Identifier creation */
{
    read_rtc();                                                 /* Updates date and time */
    if (rtc_ok)                                                 /* Valid time */
        /* Format YYYYMMDD-hhmmss */
        snprintf(visit_id, sizeof(visit_id), "20%02u%02u%02u-%02u%02u%02u", datetime.year, datetime.month,
                 /* Day, hours, minutes and seconds */
                 datetime.date, datetime.hours, datetime.minutes, datetime.seconds);
    else                                                        /* Time not available */
        /* Seconds since power-on */
        snprintf(visit_id, sizeof(visit_id), "T%lu", (unsigned long)(HAL_GetTick() / 1000U));
}

const char *VisitLog_GetVisitId(void)                           /* Identifier getter */
{
    return visit_id;                                            /* Returns the text */
}

void VisitLog_Event(const char *type, int8_t hand, uint8_t test)  /* Sends an event over the UART */
{
    char now[VLOG_TIME_LEN];                                    /* Date and time of the event */
    const char *hand_name = "-";                                /* No associated hand */

    if (hand == 0)                                              /* Right hand */
        hand_name = "DX";                                       /* Text for the right hand */
    else if (hand == 1)                                         /* Left hand */
        hand_name = "SX";                                       /* Text for the left hand */

    VisitLog_Now(now);                                          /* Reads date and time */
    /* Sends the event row */
    printf("# EVT,%s,%s,%s,%u,%s,%lu\r\n", visit_id, type, hand_name, (unsigned)test, now,
           (unsigned long)HAL_GetTick());                       /* Time in milliseconds */
}

/*
 * ds1307.h
 *
 *  Created on: Nov 24, 2026
 *      Author: Martino Giaquinto
 */

#ifndef INC_DS1307_H_                                           /* Multiple inclusion guard */
#define INC_DS1307_H_                                           /* Symbol marking the file as included */

#include "stdint.h"                                             /* Fixed-width integer types */
#include "i2c.h"                                                /* I2C handle */

#define DS1307_OK 		0                                       /* Operation completed */
#define DS1307_ERR		-1                                      /* Device not found */
#define DS1307_IC2_ERR	-2                                      /* I2C communication error */


typedef struct                                                  /* Date and time structure */
{
    uint8_t  seconds;                                           /* Seconds (0-59) */
    uint8_t  minutes;                                           /* Minutes (0-59) */
    uint8_t  hours;                                             /* Hours (0-23) */
    uint8_t  day;                                               /* Day of the week (1-7) */
    uint8_t  date;                                              /* Day of the month (1-31) */
    uint8_t  month;                                             /* Month (1-12) */
    uint8_t  year;                                              /* Year (0-99) */

} DS1307_DateTimeTypeDef;


int8_t ds1307rtc_init(I2C_HandleTypeDef* hi2c);                 /* Check that the RTC is connected */

int8_t ds1307rtc_get_date_time(DS1307_DateTimeTypeDef* hdt);    /* Read date and time */

int8_t ds1307rtc_set_date_time(const DS1307_DateTimeTypeDef* hdt);  /* Write date and time */


#endif /* INC_DS1307_H_ */

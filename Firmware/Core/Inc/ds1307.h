/*
 * ds1307.h
 *
 *  Created on: Nov 24, 2026
 *      Author: Martino Giaquinto
 */

#ifndef INC_DS1307_H_
#define INC_DS1307_H_

#include "stdint.h"
#include "i2c.h"

#define DS1307_OK 		0
#define DS1307_ERR		-1
#define DS1307_IC2_ERR	-2
#define DS1307_NOT_SET	-3	/* NeuroGrip: oscillatore fermo, data/ora da impostare */


typedef struct
{
    uint8_t  seconds;
    uint8_t  minutes;
    uint8_t  hours;
    uint8_t  day;
    uint8_t  date;
    uint8_t  month;
    uint8_t  year;

} DS1307_DateTimeTypeDef;


int8_t ds1307rtc_init(I2C_HandleTypeDef* hi2c);

int8_t ds1307rtc_get_date_time(DS1307_DateTimeTypeDef* hdt);

int8_t ds1307rtc_set_date_time(const DS1307_DateTimeTypeDef* hdt);


#endif /* INC_DS1307_H_ */

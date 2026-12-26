/*
 * ds1307.c
 *
 *  Created on: Nov 24, 2026
 *      Author: Martino Giaquinto
 *
 */


#include "stdint.h"                                             /* Fixed-width integer types */
#include "string.h"                                             /* String functions */

#include "ds1307.h"                                             /* Module interface */

#define ADDRESS_SIZE				1                           /* Register address size (bytes) */
#define DATA_TRANSFER_SIZE			7 //1 Seconds, 2 Minutes, 3 Hours, 4 Day, 5 Date, 6 Month, 7 Year

//DEVICE ADDRESS (From the user guide)
#define DS1307_ADDRESS 				0xD0 //It is 1101000<<1

//LIST OF INTERNAL ADDRESSES (From the user guide)
#define DS1307_SECONDS				0x00                        /* Seconds register (bit 7 = CH) */
#define DS1307_MINUTES				0x01                        /* Minutes register */
#define DS1307_HOURS				0x02                        /* Hours register */
#define DS1307_DAY					0x03                        /* Day of the week register */
#define DS1307_DATE					0x04                        /* Day of the month register */
#define DS1307_MONTH				0x05                        /* Month register */
#define DS1307_YEAR					0x06                        /* Year register (00-99) */
#define DS1307_CONTROL				0x07                        /* Control register (not used) */

/* Bits in control register */
#define DS1307_CONTROL_OUT			7                           /* SQW/OUT output level */
#define DS1307_CONTROL_SQWE			4                           /* Square wave enable */
#define DS1307_CONTROL_RS1			1                           /* Square wave frequency, bit 1 */
#define DS1307_CONTROL_RS0			0                           /* Square wave frequency, bit 0 */

#define MAX_RETRY					3                           /* Device detection attempts */
#define DS1307_TIMEOUT_MS			5                           /* I2C timeout (ms) */

static I2C_HandleTypeDef* i2c_rtc = NULL;                       /* I2C bus handle */

/*
* @fn          uint8_t bcd2Dec ( uint8_t val )
* @brief       Convert BCD to Decimal
* @param[in]   val value to convert from BCD to Decimal
* @return      res Converted value
*/
uint8_t bcd2Dec ( uint8_t bcd_val )                             /* BCD to decimal conversion */
{
    uint8_t dec_val = ((bcd_val/16*10) + (bcd_val % 16));       /* Tens * 10 + units */
    return dec_val;                                             /* Return the decimal value */
}

/*
* @fn           uint8_t dec2Bcd ( uint8_t val )
* @brief        Convert Decimal to BCD
* @param[in]    val value to convert from Decimal to BCD
* @return       res Converted value
*/
uint8_t dec2Bcd ( uint8_t dec_val )                             /* Decimal to BCD conversion */
{
    uint8_t bcd_val = ((dec_val/10*16) + (dec_val%10));         /* Tens in the high nibble, units in the low nibble */
    return bcd_val;                                             /* Return the BCD value */
}


int8_t ds1307rtc_init(I2C_HandleTypeDef* hi2c)                  /* RTC initialization */
{
	i2c_rtc = hi2c;                                             /* Save the handle */
	HAL_StatusTypeDef returnValue;                              /* HAL status */
	/* Check that the RTC answers */
	returnValue = HAL_I2C_IsDeviceReady(i2c_rtc, DS1307_ADDRESS, MAX_RETRY, DS1307_TIMEOUT_MS);
	if(returnValue != HAL_OK)                                   /* No answer */
	{
		return DS1307_ERR;                                      /* Device not found */
	}
	return DS1307_OK;                                           /* Device ready */
}


int8_t ds1307rtc_get_date_time(DS1307_DateTimeTypeDef* hdt)     /* Read date and time */
{
	HAL_StatusTypeDef returnValue;                              /* HAL status */
	uint8_t in_buff[DATA_TRANSFER_SIZE];                        /* Received registers */

	/*

	//
	//ALTERNATIVE 1
	//
	//USING Master Receive and Transmit functions
																  //DS1307_SECONDS is the first register to be read
	returnValue = HAL_I2C_Master_Transmit(i2c_rtc, DS1307_ADDRESS, DS1307_SECONDS, ADDRESS_SIZE, HAL_MAX_DELAY);
	if(returnValue != HAL_OK)
	{
		return DS1307_IC2_ERR;
	}

	returnValue = HAL_I2C_Master_Receive(i2c_rtc, DS1307_ADDRESS, in_buff, DATA_TRANSFER_SIZE, HAL_MAX_DELAY);
	if(returnValue != HAL_OK)
	{
		return DS1307_IC2_ERR;
	}

	*/

	//
	//ALTERNATIVE 2
	//
	//USING Mem_Read function


														 //DS1307_SECONDS is the first register to be read
	/* Read 7 registers starting from seconds */
	returnValue = HAL_I2C_Mem_Read(i2c_rtc, DS1307_ADDRESS, DS1307_SECONDS, ADDRESS_SIZE, in_buff, DATA_TRANSFER_SIZE, DS1307_TIMEOUT_MS);
	if(returnValue != HAL_OK)                                   /* Read failed */
	{
		return DS1307_IC2_ERR;                                  /* I2C error */
	}

	hdt->seconds = bcd2Dec(in_buff[0]);                         /* Seconds */
	hdt->minutes = bcd2Dec(in_buff[1]);                         /* Minutes */
	hdt->hours = bcd2Dec(in_buff[2]);                           /* Hours */
	hdt->day = bcd2Dec(in_buff[3]);                             /* Day of the week */
	hdt->date = bcd2Dec(in_buff[4]);                            /* Day of the month */
	hdt->month = bcd2Dec(in_buff[5]);                           /* Month */
	hdt->year = bcd2Dec(in_buff[6]);                            /* Year */

	return DS1307_OK;                                           /* Read completed */
}



int8_t ds1307rtc_set_date_time(const DS1307_DateTimeTypeDef* hdt)  /* Write date and time */
{
	HAL_StatusTypeDef returnValue;                              /* HAL status */
	uint8_t out_buff[DATA_TRANSFER_SIZE+ADDRESS_SIZE];          /* Register address followed by 7 values */

	//Putting the address
	out_buff[0] = DS1307_SECONDS;                               /* First register to write */
	//Filling the data
	out_buff[1] = dec2Bcd(hdt->seconds);                        /* Seconds (CH = 0: clock running) */
	out_buff[2] = dec2Bcd(hdt->minutes);                        /* Minutes */
	out_buff[3] = dec2Bcd(hdt->hours);                          /* Hours (24-hour mode) */
	out_buff[4] = dec2Bcd(hdt->day);                            /* Day of the week */
	out_buff[5] = dec2Bcd(hdt->date);                           /* Day of the month */
	out_buff[6] = dec2Bcd(hdt->month);                          /* Month */
	out_buff[7] = dec2Bcd(hdt->year);                           /* Year */

	/*
	//
	//ALTERNATIVE 1
	//
	// USING Master_Transmit function
	returnValue = HAL_I2C_Master_Transmit(i2c_rtc, DS1307_ADDRESS, out_buff, ADDRESS_SIZE+DATA_TRANSFER_SIZE, HAL_MAX_DELAY);
	if(returnValue != HAL_OK)
	{
		return DS1307_IC2_ERR;
	}
	*/

	//
	//ALTERNATIVE 2
	//

	/* Write 7 registers starting from seconds */
	returnValue = HAL_I2C_Mem_Write(i2c_rtc, DS1307_ADDRESS,  DS1307_SECONDS, ADDRESS_SIZE, out_buff+1, DATA_TRANSFER_SIZE, DS1307_TIMEOUT_MS);
	if(returnValue != HAL_OK)                                   /* Write failed */
	{
		return DS1307_IC2_ERR;                                  /* I2C error */
	}

	return DS1307_OK;                                           /* Write completed */
}









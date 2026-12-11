/*
 * ds1307.c
 *
 *  Created on: Nov 24, 2026
 *      Author: Martino Giaquinto
 *
 *  NeuroGrip: driver degli esempi del corso con tre modifiche, marcate "NeuroGrip":
 *   - timeout finito (DS1307_TIMEOUT_MS) al posto di HAL_MAX_DELAY;
 *   - controllo del bit CH (oscillatore fermo) in lettura -> DS1307_NOT_SET;
 *   - maschera dei bit CH e 12/24 ore prima della conversione BCD.
 */


#include "stdint.h"
#include "string.h"

#include "ds1307.h"

#define ADDRESS_SIZE				1
#define DATA_TRANSFER_SIZE			7 //1 Seconds, 2 Minutes, 3 Hours, 4 Day, 5 Date, 6 Month, 7 Year

//DEVICE ADDRESS (From the user guide)
#define DS1307_ADDRESS 				0xD0 //It is 1101000<<1

//LIST OF INTERNAL ADDRESSES (From the user guide)
#define DS1307_SECONDS				0x00
#define DS1307_MINUTES				0x01
#define DS1307_HOURS				0x02
#define DS1307_DAY					0x03
#define DS1307_DATE					0x04
#define DS1307_MONTH				0x05
#define DS1307_YEAR					0x06
#define DS1307_CONTROL				0x07

/* Bits in control register */
#define DS1307_CONTROL_OUT			7
#define DS1307_CONTROL_SQWE			4
#define DS1307_CONTROL_RS1			1
#define DS1307_CONTROL_RS0			0

#define MAX_RETRY					3

/* NeuroGrip: timeout finito al posto di HAL_MAX_DELAY. Una lettura di 7 byte a 100 kHz
 * richiede circa 1 ms; con l'RTC scollegato la funzione termina invece di bloccare il firmware. */
#define DS1307_TIMEOUT_MS			5

/* NeuroGrip: bit di controllo nei registri (datasheet DS1307) */
#define DS1307_CH_BIT				0x80	/* registro 0x00, bit 7: oscillatore fermo (Clock Halt) */
#define DS1307_12H_BIT				0x40	/* registro 0x02, bit 6: modalita' 12 ore               */

static I2C_HandleTypeDef* i2c_rtc = NULL;

/*
* @fn          uint8_t bcd2Dec ( uint8_t val )
* @brief       Convert BCD to Decimal
* @param[in]   val value to convert from BCD to Decimal
* @return      res Converted value
*/
uint8_t bcd2Dec ( uint8_t bcd_val )
{
    uint8_t dec_val = ((bcd_val/16*10) + (bcd_val % 16));
    return dec_val;
}

/*
* @fn           uint8_t dec2Bcd ( uint8_t val )
* @brief        Convert Decimal to BCD
* @param[in]    val value to convert from Decimal to BCD
* @return       res Converted value
*/
uint8_t dec2Bcd ( uint8_t dec_val )
{
    uint8_t bcd_val = ((dec_val/10*16) + (dec_val%10));
    return bcd_val;
}


int8_t ds1307rtc_init(I2C_HandleTypeDef* hi2c)
{
	i2c_rtc = hi2c;
	HAL_StatusTypeDef returnValue;
	returnValue = HAL_I2C_IsDeviceReady(i2c_rtc, DS1307_ADDRESS, MAX_RETRY, DS1307_TIMEOUT_MS);
	if(returnValue != HAL_OK)
	{
		return DS1307_ERR;
	}
	return DS1307_OK;
}


int8_t ds1307rtc_get_date_time(DS1307_DateTimeTypeDef* hdt)
{
	HAL_StatusTypeDef returnValue;
	uint8_t in_buff[DATA_TRANSFER_SIZE];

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
	returnValue = HAL_I2C_Mem_Read(i2c_rtc, DS1307_ADDRESS, DS1307_SECONDS, ADDRESS_SIZE, in_buff, DATA_TRANSFER_SIZE, DS1307_TIMEOUT_MS);
	if(returnValue != HAL_OK)
	{
		return DS1307_IC2_ERR;
	}

	/* NeuroGrip: con il bit CH a 1 l'oscillatore e' fermo (modulo nuovo o batteria scarica):
	 * l'ora non e' valida finche' non viene impostata con ds1307rtc_set_date_time() */
	if (in_buff[0] & DS1307_CH_BIT)
	{
		return DS1307_NOT_SET;
	}

	hdt->seconds = bcd2Dec(in_buff[0] & 0x7F);
	hdt->minutes = bcd2Dec(in_buff[1]);
	hdt->hours = bcd2Dec(in_buff[2] & 0x3F);	/* NeuroGrip: modalita' 24 ore (bit 6 = 0) */
	hdt->day = bcd2Dec(in_buff[3]);
	hdt->date = bcd2Dec(in_buff[4]);
	hdt->month = bcd2Dec(in_buff[5]);
	hdt->year = bcd2Dec(in_buff[6]);

	return DS1307_OK;
}



int8_t ds1307rtc_set_date_time(const DS1307_DateTimeTypeDef* hdt)
{
	HAL_StatusTypeDef returnValue;
	uint8_t out_buff[DATA_TRANSFER_SIZE+ADDRESS_SIZE];

	//Putting the address
	out_buff[0] = DS1307_SECONDS;
	//Filling the data
	out_buff[1] = dec2Bcd(hdt->seconds);
	out_buff[2] = dec2Bcd(hdt->minutes);
	out_buff[3] = dec2Bcd(hdt->hours);
	out_buff[4] = dec2Bcd(hdt->day);
	out_buff[5] = dec2Bcd(hdt->date);
	out_buff[6] = dec2Bcd(hdt->month);
	out_buff[7] = dec2Bcd(hdt->year);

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

	returnValue = HAL_I2C_Mem_Write(i2c_rtc, DS1307_ADDRESS,  DS1307_SECONDS, ADDRESS_SIZE, out_buff+1, DATA_TRANSFER_SIZE, DS1307_TIMEOUT_MS);
	if(returnValue != HAL_OK)
	{
		return DS1307_IC2_ERR;
	}

	return DS1307_OK;
}









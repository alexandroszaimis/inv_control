/*
 * AD2S1210.h
 *
 *  Created on: Sep 7, 2023
 *      Author: gamin
 */

#ifndef INC_ENDAT_H_
#define INC_ENDAT_H_

#include "Ad2s.h"

#define ENDAT_TIMEOUT         	3000
#define ENDAT_TIMEOUT_THRESHOLD 12000

typedef enum
{
	ENDAT_OK                	= 0,
	ENDAT_ENCODER_ERROR	    	= 1,
	ENDAT_TX_ERROR				= 2,
	ENDAT_RX_ERROR				= 3,
	ENDAT_TIMEOUT_REACHED		= 4,
	EVALUATION_ERROR 			= 5,
	CRC_ERROR					= 6,
	FAULT_BIT_SET				= 7

}EnDat_Status_t;

extern void cl_delay(uint32_t del);

EnDat_Status_t EnDat_Init(EnDat *endat, SPI_HandleTypeDef *SPI_Handle);

EnDat_Status_t EnDat_Read(EnDat *endat);

EnDat_Status_t Endat_TransmitReceive(EnDat *endat);

double Calculate_Velocity(EnDat *endat);

EnDat_Status_t Evaluate_Data(EnDat *endat);

EnDat_Status_t Endat_Handle_Errors(EnDat *endat, uint8_t errors);

EnDat_Status_t Endat_Check_CRC(EnDat *endat);

unsigned int MakeCrcPos(
        unsigned int clocks,
        unsigned int error1,
        unsigned int error2,
        unsigned int endat22,
        unsigned long highpos,
        unsigned long lowpos);

#endif /* INC_ENDAT_H_ */

/*
 * ad2s.h
 *
 *  Created on: Nov 18, 2024
 *      Author: dimit
 */

#ifndef INC_AD2S_H_
#define INC_AD2S_H_

#include "inc_encoder.h"

#define AD2S_SAMPLE_HIGH() HAL_GPIO_WritePin(AD2S_SAMPLE_GPIO_Port, AD2S_SAMPLE_Pin, GPIO_PIN_SET);
#define AD2S_SAMPLE_LOW() HAL_GPIO_WritePin(AD2S_SAMPLE_GPIO_Port, AD2S_SAMPLE_Pin, GPIO_PIN_RESET);

#define AD2S_A0_HIGH() HAL_GPIO_WritePin(AD2S_A0_GPIO_Port, AD2S_A0_Pin, GPIO_PIN_SET);
#define AD2S_A0_LOW() HAL_GPIO_WritePin(AD2S_A0_GPIO_Port, AD2S_A0_Pin, GPIO_PIN_RESET);

#define AD2S_A1_HIGH() HAL_GPIO_WritePin(AD2S_A1_GPIO_Port, AD2S_A1_Pin, GPIO_PIN_SET);
#define AD2S_A1_LOW() HAL_GPIO_WritePin(AD2S_A1_GPIO_Port, AD2S_A1_Pin, GPIO_PIN_RESET);

#define AD2S_RES0_HIGH() HAL_GPIO_WritePin(AD2S_RES0_GPIO_Port, AD2S_RES0_Pin, GPIO_PIN_SET);
#define AD2S_RES0_LOW() HAL_GPIO_WritePin(AD2S_RES0_GPIO_Port, AD2S_RES0_Pin, GPIO_PIN_RESET);

#define AD2S_RES1_HIGH() HAL_GPIO_WritePin(AD2S_RES1_GPIO_Port, AD2S_RES1_Pin, GPIO_PIN_SET);
#define AD2S_RES1_LOW() HAL_GPIO_WritePin(AD2S_RES1_GPIO_Port, AD2S_RES1_Pin, GPIO_PIN_RESET);

#define AD2S_FSYNC_HIGH() HAL_GPIO_WritePin(AD2S_WR_FSYNC_GPIO_Port, AD2S_WR_FSYNC_Pin, GPIO_PIN_SET);
#define AD2S_FSYNC_LOW() HAL_GPIO_WritePin(AD2S_WR_FSYNC_GPIO_Port, AD2S_WR_FSYNC_Pin, GPIO_PIN_RESET);

#define AD2S_RESET_HIGH() HAL_GPIO_WritePin(AD2S_RESET_GPIO_Port, AD2S_RESET_Pin, GPIO_PIN_SET);
#define AD2S_RESET_LOW() HAL_GPIO_WritePin(AD2S_RESET_GPIO_Port, AD2S_RESET_Pin, GPIO_PIN_RESET);

#define AD2S_LOT_Read() HAL_GPIO_ReadPin(AD2S_LOT_GPIO_Port, AD2S_LOT_Pin);
#define AD2S_DOS_Read() HAL_GPIO_ReadPin(AD2S_DOS_GPIO_Port, AD2S_DOS_Pin);

#define POSITION1 0x80
#define POSITION2 0x81
#define VELOCITY1 0x82
#define VELOCITY2 0x83
#define LOS_THRESHOLD 0x88
#define DOS_OVERRANGE_THRESHOLD	0x89
#define DOS_MISMATCH_THRESHOLD 0x8A
#define DOS_RESET_MAX_THRESHOLD 0x8B
#define DOS_RESET_MIN_THRESHOLD 0x8C
#define LOT_HIGH_THRESHOLD 0x8D
#define POSIT_LOW_THRESHOLD 0x8E
#define EXCITATION_FREQUENCY 0x91
#define CONTROL 0x92
#define SOFT_RESET 0xF0
#define FAULT 0xFF

#define AD2S_CLOCK_FREQ 8 // Mhz
#define SPI_TIMEOUT 2
#define SPI_TIMEOUT_US 5

typedef enum
{
	CONFIGURATION_FAILURE							= 1 << 9,
	COMMUNICATION_ERROR								= 1 << 8,
	SIN_COS_INPUT_CLIPPED							= 1 << 7,
	SIN_COS_INPUT_BELOW_LOS_THRESHOLD				= 1 << 6,
	SIN_COS_INPUT_EXCEED_DOS_OVERRANGE_THRESHOLD	= 1 << 5,
	SIN_COS_INPUT_EXCEED_DOS_MISMATCH_THRESHOLD		= 1 << 4,
	TRACKING_ERROR_EXCEEDS_LOT_THRESHOLD			= 1 << 3,
	VELOCITY_EXCEEDS_MAX_TRACKING_RATE				= 1 << 2,
	PHASE_ERROR_EXCEEDS_PHASE_LOCK_RANGE			= 1 << 1,
	CONFIG_PARITY_ERROR								= 1 << 0,
	AD2S_OK    										= 0,

}AD2S_Status_t;

typedef struct {

	SPI_HandleTypeDef *SPI_Handle;
	uint8_t TxData[1], RxData[3];

	uint16_t cfg_data;
	uint16_t cfg_error;
	uint16_t error_cnt;

	uint16_t velocity_u16;
	uint16_t position_u16;
	int32_t sign;

	float velocity;
	float velocity_prev;
	float float_velocity_rps;
	uint8_t fault_info;

	uint8_t Lot_error;
	uint8_t Dos_error;
	uint8_t Los_error;

	uint8_t resolution;
	AD2S_Status_t status;


}Ad2s;

typedef enum {
	POSITION_OUTPUT = 0,
	VELOCITY_OUTPUT = 1,
	CONFIGURATION = 2

}Ad2s_mode;

extern Ad2s ad2s;
extern HAL_StatusTypeDef HAL_SPI_Receive_us(SPI_HandleTypeDef *hspi, uint8_t *pData, uint16_t Size, uint32_t Timeout);
extern HAL_StatusTypeDef HAL_SPI_TransmitReceive_us(SPI_HandleTypeDef *hspi, const uint8_t *pTxData, uint8_t *pRxData, uint16_t Size, uint32_t Timeout);

extern void cl_delay(uint32_t del);

AD2S_Status_t AD2S_Init(Ad2s *ad2s, SPI_HandleTypeDef *SPI_Handle, uint8_t resolution);

void AD2S_Resolution(Ad2s *ad2s, uint8_t bits);

void AD2S_Mode(Ad2s_mode mode);

AD2S_Status_t AD2S_Cfg_Write(Ad2s *ad2s, uint8_t reg, uint8_t msg);

AD2S_Status_t AD2S_Cfg_Read(Ad2s *ad2s, uint8_t reg);

AD2S_Status_t AD2S_Read(Ad2s *ad2s, Ad2s_mode mode);

AD2S_Status_t AD2S_Fault_Clear(Ad2s *ad2s);

AD2S_Status_t AD2S_Fault_Detection(Ad2s *ad2s);

#endif /* INC_AD2S_H_ */

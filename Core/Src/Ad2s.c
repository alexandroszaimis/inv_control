/*
 * ad2s.c
 *
 *  Created on: Nov 18, 2024
 *      Author: dimit
 */
#include <Ad2s.h>

AD2S_Status_t AD2S_Init(Ad2s *ad2s, SPI_HandleTypeDef *SPI_Handle, uint8_t resolution) {

	ad2s->status = AD2S_OK;
	ad2s->SPI_Handle = SPI_Handle;
	AD2S_FSYNC_HIGH();
	AD2S_SAMPLE_HIGH();

	AD2S_Resolution(ad2s, resolution);
	AD2S_Mode(POSITION_OUTPUT);

	ad2s->status |= AD2S_Cfg_Write(ad2s, CONTROL, 0x7E);
	//ad2s->status |= AD2S_Cfg_Write(ad2s, DOS_OVERRANGE_THRESHOLD, 0b00000000);
	//ad2s->status |= AD2S_Cfg_Write(ad2s, DOS_MISMATCH_THRESHOLD, 0b01111111);


	AD2S_RESET_LOW();
	HAL_Delay(0);
	AD2S_RESET_HIGH();
	HAL_Delay(0);

	ad2s->status |= AD2S_Cfg_Write(ad2s, LOS_THRESHOLD, 0x30);

	ad2s->status |= AD2S_Cfg_Write(ad2s, EXCITATION_FREQUENCY, (int)(EXC_FREQ * 32768.0 / 8000.0 + 0.5));

	ad2s->status |= AD2S_Fault_Clear(ad2s);

	ad2s->status |= AD2S_Fault_Clear(ad2s);

	ad2s->status |= AD2S_Fault_Clear(ad2s);


	return ad2s->status;
}

void AD2S_Resolution(Ad2s *ad2s, uint8_t bits) {

	ad2s->resolution = bits;

	switch(bits) {

	case 10:
		AD2S_RES0_LOW();
		AD2S_RES1_LOW();
		break;

	case 12:
		AD2S_RES0_LOW();
		AD2S_RES1_HIGH();
		break;

	case 14:
		AD2S_RES0_HIGH();
		AD2S_RES1_LOW();
		break;

	case 16:
		AD2S_RES0_HIGH();
		AD2S_RES1_HIGH();
		break;
	}
}

void AD2S_Mode(Ad2s_mode mode) {

	switch(mode) {

	case POSITION_OUTPUT:
		AD2S_A0_LOW();
		AD2S_A1_LOW();
		break;

	case VELOCITY_OUTPUT:
		AD2S_A0_LOW();
		AD2S_A1_HIGH();
		break;

	case CONFIGURATION:
		AD2S_A0_HIGH();
		AD2S_A1_HIGH();
		break;
	}
}

AD2S_Status_t AD2S_Cfg_Write(Ad2s *ad2s, uint8_t reg, uint8_t msg) {

	AD2S_Mode(CONFIGURATION);

	AD2S_FSYNC_LOW();

	if (HAL_SPI_TransmitReceive(ad2s->SPI_Handle, (uint8_t *)&reg, &ad2s->RxData[0], sizeof(reg), SPI_TIMEOUT) != HAL_OK)
		return COMMUNICATION_ERROR;

	AD2S_FSYNC_HIGH();
	HAL_Delay(1); // isws na min xreiazetai
	AD2S_FSYNC_LOW();

	if (HAL_SPI_TransmitReceive(ad2s->SPI_Handle, (uint8_t *)&msg, &ad2s->RxData[0], sizeof(reg), SPI_TIMEOUT) != HAL_OK)
		return COMMUNICATION_ERROR;

	AD2S_FSYNC_HIGH();

	return ad2s->status;
}

AD2S_Status_t AD2S_Cfg_Read(Ad2s *ad2s, uint8_t reg) {

	AD2S_Mode(CONFIGURATION);
	HAL_Delay(1); // isws na min xreiazetai

	//AD2S_SAMPLE_LOW();
	AD2S_FSYNC_LOW();
	HAL_Delay(0);
	if (HAL_SPI_TransmitReceive(ad2s->SPI_Handle, &reg, &ad2s->RxData[0], sizeof(reg), SPI_TIMEOUT) != HAL_OK)
		return COMMUNICATION_ERROR;

	ad2s->cfg_data = (ad2s->RxData[0] & 0b01111111);
	ad2s->cfg_error = (ad2s->RxData[0] & 0b10000000) >> 7;

	if(ad2s->cfg_error) {
		ad2s->status |= CONFIGURATION_FAILURE;
	}

	AD2S_FSYNC_HIGH();
	HAL_Delay(0);
	//AD2S_SAMPLE_HIGH()

	return ad2s->status;
}

AD2S_Status_t AD2S_Read(Ad2s *ad2s, Ad2s_mode mode) {

	/*Read status register in normal mode*/
	if(mode == POSITION_OUTPUT) {
		AD2S_Mode(POSITION_OUTPUT);

		//AD2S_SAMPLE_LOW();
		AD2S_FSYNC_LOW();

		if (HAL_SPI_Receive(ad2s->SPI_Handle, (uint8_t *)ad2s->RxData, sizeof(ad2s->RxData), SPI_TIMEOUT) != HAL_OK)
			return COMMUNICATION_ERROR;

		ad2s->status |= ad2s->RxData[2];

		ad2s->uint_position = ((ad2s->RxData[0] << 8) | ad2s->RxData[1]);
		ad2s->position = ad2s->uint_position * 6.28318 / 65536.f;

		AD2S_FSYNC_HIGH();
		//AD2S_SAMPLE_HIGH();
	}

	else if(mode == VELOCITY_OUTPUT) {

		AD2S_Mode(VELOCITY_OUTPUT);

		//AD2S_SAMPLE_LOW();
		AD2S_FSYNC_LOW();

		if (HAL_SPI_Receive(ad2s->SPI_Handle, (uint8_t *)ad2s->RxData, sizeof(ad2s->RxData), SPI_TIMEOUT) != HAL_OK)
			return COMMUNICATION_ERROR;

		ad2s->status |= ad2s->RxData[2];

		ad2s->uint_velocity = (ad2s->RxData[0] << 8 | ad2s->RxData[1]);

		if(ad2s->RxData[0] == 255 && ad2s->RxData[1] == 255) {
			ad2s->uint_velocity = 0;
		}

		ad2s->sign = (ad2s->RxData[0] & 0x80) >> 7;
			ad2s->sign = -ad2s->sign *2 + 1;

		/*Convert 2's complement format to rps(rotations per second) according to AD2S datasheet*/
		if(ad2s->resolution == 10){
			ad2s->uint_velocity = ad2s->uint_velocity >> 6  & 0x3ff;
			if(ad2s->sign < 0){
				ad2s->uint_velocity = ~ad2s->uint_velocity & 0x3ff;
				ad2s->uint_velocity = ad2s->uint_velocity & 0x3ff;
			}
			ad2s->float_velocity_rps = ad2s->sign * (ad2s->uint_velocity) * 4.88f;
		}
		else if(ad2s->resolution == 12){
			ad2s->uint_velocity = ad2s->uint_velocity >> 4  & 0xfff;
			if(ad2s->sign < 0){
				ad2s->uint_velocity = ~ad2s->uint_velocity & 0xfff;
				ad2s->uint_velocity = ad2s->uint_velocity & 0xfff;
			}
			ad2s->float_velocity_rps = ad2s->sign * (ad2s->uint_velocity) * 0.488f;
		}
		else if(ad2s->resolution == 14){
			ad2s->uint_velocity = ad2s->uint_velocity >> 2  & 0x3fff;
			if(ad2s->sign < 0){
				ad2s->uint_velocity = ~ad2s->uint_velocity & 0x3fff;
				ad2s->uint_velocity = ad2s->uint_velocity & 0x3fff;
			}
			ad2s->float_velocity_rps = ad2s->sign * (ad2s->uint_velocity) * 0.0610351563f;
		}
		else if(ad2s->resolution == 16){
			if(ad2s->sign < 0){
				ad2s->uint_velocity = ~ad2s->uint_velocity;
			}
			ad2s->float_velocity_rps = ad2s->sign * (ad2s->uint_velocity) * 0.004f;
		}

		if(ad2s->velocity_prev > ad2s->float_velocity_rps + 500 || ad2s->velocity_prev < ad2s->float_velocity_rps - 500){
			ad2s->float_velocity_rps = ad2s->velocity_prev;
		}

		ad2s->velocity_prev = ad2s->float_velocity_rps;

		ad2s->velocity = ad2s->float_velocity_rps * 60 * 8 / 8.192f;

		AD2S_FSYNC_HIGH();
	}

	return ad2s->status;
}

AD2S_Status_t AD2S_Fault_Clear(Ad2s *ad2s) {

	AD2S_SAMPLE_LOW();
	HAL_Delay(0);
	AD2S_SAMPLE_HIGH();

	ad2s->status |= AD2S_Cfg_Read(ad2s, FAULT);

	HAL_Delay(0);
	AD2S_SAMPLE_LOW();
	HAL_Delay(0);
	AD2S_SAMPLE_HIGH();

	return ad2s->status;
}

AD2S_Status_t AD2S_Fault_Detection(Ad2s *ad2s) {

	ad2s->Lot_error = !AD2S_LOT_Read();
	ad2s->Dos_error = !AD2S_DOS_Read();
	ad2s->Los_error = ad2s->Lot_error & ad2s->Dos_error;

	if(ad2s->Lot_error)
			ad2s->status |= TRACKING_ERROR_EXCEEDS_LOT_THRESHOLD;

	if(ad2s->Dos_error)
		ad2s->status |= SIN_COS_INPUT_EXCEED_DOS_OVERRANGE_THRESHOLD |
						SIN_COS_INPUT_EXCEED_DOS_MISMATCH_THRESHOLD;

	if(ad2s->Los_error)
	ad2s->status |= SIN_COS_INPUT_BELOW_LOS_THRESHOLD;

	return ad2s->status;
}

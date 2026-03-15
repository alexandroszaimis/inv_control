/*
 * ad2s.c
 *
 *  Created on: Nov 18, 2024
 *      Author: dimit
 */
#include <Ad2s.h>

Ad2s ad2s;

#define AD2S_DATASHEET_CLK_FREQ    8.192f

#define AD2S_VEL_LSB_SCALE    (AD2S_DATASHEET_CLK_FREQ / AD2S_CLOCK_FREQ)

// ---------------- Helpers ----------------
static inline int16_t ad2s_u16_to_i16(uint16_t x)
{
    return (int16_t)x; // sign-extend when assigned to int16_t
}

static inline float ad2s_velocity_lsb_rps(uint8_t resolution_bits)
{
    // Table values are for CLKIN=8.192 MHz; scale them to your CLKIN.
    // (Using the more exact values where it matters.)
    switch (resolution_bits)
    {
        case 10: return (4.88f) * AD2S_VEL_LSB_SCALE;
        case 12: return (0.48828125f) * AD2S_VEL_LSB_SCALE;     // exact 1000/2048
        case 14: return (0.06103515625f) * AD2S_VEL_LSB_SCALE;  // exact 500/8192
        case 16: return (0.003814697265625f) * AD2S_VEL_LSB_SCALE; // exact 125/32768
        default: return 0.0f;
    }
}

AD2S_Status_t AD2S_Init(Ad2s *ad2s, SPI_HandleTypeDef *SPI_Handle, uint8_t resolution) {

	ad2s->status = AD2S_OK;
	ad2s->SPI_Handle = SPI_Handle;
	AD2S_FSYNC_HIGH();
	AD2S_SAMPLE_HIGH();
	HAL_Delay(1);
	AD2S_Resolution(ad2s, resolution);
	AD2S_Mode(POSITION_OUTPUT);
	HAL_Delay(1);
	ad2s->status |= AD2S_Cfg_Write(ad2s, CONTROL, 0x7E);
	//ad2s->status |= AD2S_Cfg_Write(ad2s, DOS_OVERRANGE_THRESHOLD, 0b00000000);
	//ad2s->status |= AD2S_Cfg_Write(ad2s, DOS_MISMATCH_THRESHOLD, 0b01111111);

	AD2S_RESET_LOW();
	HAL_Delay(1);
	AD2S_RESET_HIGH();
	HAL_Delay(1);

	ad2s->status |= AD2S_Cfg_Write(ad2s, LOS_THRESHOLD, 0x30);

	ad2s->status |= AD2S_Cfg_Write(ad2s, EXCITATION_FREQUENCY, (int)(settings.resolver_exc_freq * 32768.0 / 8000.0 + 0.5));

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
	HAL_Delay(1);
	AD2S_FSYNC_LOW();
	HAL_Delay(1);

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
	HAL_Delay(1);
	if (HAL_SPI_TransmitReceive(ad2s->SPI_Handle, &reg, &ad2s->RxData[0], sizeof(reg), SPI_TIMEOUT) != HAL_OK)
		return COMMUNICATION_ERROR;

	ad2s->cfg_data = (ad2s->RxData[0] & 0b01111111);
	ad2s->cfg_error = (ad2s->RxData[0] & 0b10000000) >> 7;

	if(ad2s->cfg_error) {
		ad2s->status |= CONFIGURATION_FAILURE;
	}

	AD2S_FSYNC_HIGH();
	HAL_Delay(1);
	//AD2S_SAMPLE_HIGH()

	return ad2s->status;
}

AD2S_Status_t AD2S_Read(Ad2s *ad2s, Ad2s_mode mode) {

	/*Read status register in normal mode*/
	if(mode == POSITION_OUTPUT) {
		AD2S_Mode(POSITION_OUTPUT);

		//AD2S_SAMPLE_LOW();
		AD2S_FSYNC_LOW();

		if (HAL_SPI_Receive_us(ad2s->SPI_Handle, (uint8_t *)ad2s->RxData, sizeof(ad2s->RxData), SPI_TIMEOUT_US) != HAL_OK)
			return COMMUNICATION_ERROR;

		ad2s->status |= ad2s->RxData[2];

		ad2s->position_u16 = ((ad2s->RxData[0] << 8) | ad2s->RxData[1]);

		AD2S_FSYNC_HIGH();
		//AD2S_SAMPLE_HIGH();
	}

	else if(mode == VELOCITY_OUTPUT) {

		AD2S_Mode(VELOCITY_OUTPUT);
		AD2S_FSYNC_LOW();

		if (HAL_SPI_Receive_us(ad2s->SPI_Handle,
				(uint8_t *)ad2s->RxData,
				sizeof(ad2s->RxData),
				SPI_TIMEOUT_US) != HAL_OK)
		{
			AD2S_FSYNC_HIGH();
			return COMMUNICATION_ERROR;
		}

		AD2S_FSYNC_HIGH();

		// Status byte
		ad2s->status |= ad2s->RxData[2];

		// Raw 16-bit word from device (includes sign + data)
		uint16_t raw = (uint16_t)((ad2s->RxData[0] << 8) | ad2s->RxData[1]);

		// Some designs treat 0xFFFF as invalid/no tracking
		if (raw == 0xFFFFu)
		{
			raw = 0;
		}

		// Convert to signed (2's complement), then scale to rps
		int16_t vel_counts = ad2s_u16_to_i16(raw);

		const float lsb_rps = ad2s_velocity_lsb_rps(ad2s->resolution);
		ad2s->float_velocity_rps = (float)vel_counts * lsb_rps;

		// Optional: clamp crazy steps (kept your logic, but clearer)
		if ((ad2s->float_velocity_rps > (ad2s->velocity_prev + 500.0f)) ||
				(ad2s->float_velocity_rps < (ad2s->velocity_prev - 500.0f)))
		{
			ad2s->float_velocity_rps = ad2s->velocity_prev;
		}
		ad2s->velocity_prev = ad2s->float_velocity_rps;

		ad2s->velocity = ad2s->float_velocity_rps * M_TWOPI;
	}
	return ad2s->status;
}

AD2S_Status_t AD2S_Fault_Clear(Ad2s *ad2s) {

	AD2S_SAMPLE_LOW();
	cl_delay(1000);
	AD2S_SAMPLE_HIGH();

	ad2s->status |= AD2S_Cfg_Read(ad2s, FAULT);

	cl_delay(1000);
	AD2S_SAMPLE_LOW();
	cl_delay(1000);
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

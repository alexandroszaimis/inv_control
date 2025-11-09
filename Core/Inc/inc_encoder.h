/*
 * inc_encoder.h
 *
 *  Created on: Jul 31, 2025
 *      Author: alexa
 */

#ifndef INC_INC_ENCODER_H_
#define INC_INC_ENCODER_H_

#include "main.h"

typedef struct {

	float *Ts;
	uint32_t encoder_fs;

	uint32_t position_num;
	uint32_t prev_position_num;
	double position;
	double prev_position;
	double tau;
	double velocity;
	double velocity_previous;
	double velocity_tmp;
	uint8_t timer_overflow_flag;

	uint16_t init_flag;
} inc_encoder_t;

extern motor_parameters_t mot_par;

extern inc_encoder_t inc_enc;

float read_inc_encoder(inc_encoder_t *inc_enc);

#endif /* INC_INC_ENCODER_H_ */

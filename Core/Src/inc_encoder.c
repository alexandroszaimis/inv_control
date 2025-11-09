/*
 * inc_encoder.c
 *
 *  Created on: Jul 31, 2025
 *      Author: alexa
 */
#include "inc_encoder.h"

inc_encoder_t inc_enc;

double div_val1;
double div_val2;

int32_t sub1,abssub1;

uint16_t loop_cnt;

uint8_t dir_bit;

double tickc;
float read_inc_encoder(inc_encoder_t *inc_enc)
{
	inc_enc->Ts = foc_out.Ts;
	inc_enc->encoder_fs = 32000;
	inc_enc->tau = 2e-3;

	dir_bit = (TIM23->CR1 & TIM_CR1_DIR) >> TIM_CR1_DIR_Pos;

	inc_enc->position_num = TIM23->CNT;

	inc_enc->position = inc_enc->position_num*2.0*M_PI/inc_enc->encoder_fs;

	if(!inc_enc->timer_overflow_flag){
		inc_enc->velocity_tmp = (2.0f * (inc_enc->position - inc_enc->prev_position)	/* Note: derivative on measurement, therefore minus sign in front of equation! */
				+ (2.0f * inc_enc->tau - *inc_enc->Ts) * inc_enc->velocity_tmp)
	                        				/ (2.0f * inc_enc->tau + *inc_enc->Ts);
	}

	inc_enc->prev_position = inc_enc->position;

	inc_enc->prev_position_num = inc_enc->position_num;

	if(inc_enc->init_flag < 10000){
		inc_enc->init_flag++;
		inc_enc->velocity_tmp = 0;
		return 0;
	}
	if(abs(inc_enc->velocity_tmp) > 20*mot_par.max_rpm)
	{
		tickc = inc_enc->velocity_tmp;
		inc_enc->velocity_tmp = 0;
	}

	return inc_enc->velocity_tmp;
}

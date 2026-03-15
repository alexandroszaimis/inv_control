/*
 * read_sensor.h
 *
 *  Created on: Feb 19, 2026
 *      Author: alex
 */

#ifndef INC_READ_SENSOR_H_
#define INC_READ_SENSOR_H_

#include "FOC.h"

void read_encoder_init();

typedef struct
{
	float theta;
	float wr;
	float err;
	float Kp;
	float Ki;
	float integr;
	float f_pll;
	float ap;
	float zeta;
	float Ts;

}pll_t;

extern dtc_type_t dtc;
extern float theta_enc;
extern pll_t pll;
extern void Input_ramp(ctrl_type_t *ctrl, float request, float slew_rate, float *output, float ts);
extern void modified_DFO(foc_type_t *foc, dtc_type_t *dtc);
extern void CC_Controller_Update(ctrl_type_t *ctrl);
Errors_t read_encoder();
Errors_t calibrate_resolver();
extern uint8_t save_offset_buf_flag;
extern uint8_t load_offset_buf_flag;
extern uint16_t offset_buf[OFFSET_BUF_SIZE];

typedef struct
{
	double position;
	double prev_position;
	uint32_t position_num;
	uint32_t position_num_prev;
	uint32_t position_num_cal;
	float *Ts;
	double tau;
	double position_for_diff;
	double prev_position_for_diff;
	double velocity;
	double velocity_previous;
	double velocity_tmp;
	int32_t velocity_rpm;
	int32_t rotation_flag;
	int8_t rotation_flag_zero;

	uint32_t init_cnt;

}sensor_t;

#endif /* INC_READ_SENSOR_H_ */

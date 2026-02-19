/*
 * read_sensor.c
 *
 *  Created on: Feb 19, 2026
 *      Author: alex
 */
#include "read_sensor.h"

uint8_t encoder_sample_flag;

Errors_t read_encoder(foc_type_t *foc)
{
	switch(settings.sensor)
	{
	case abs_encoder:
		/* Save the time when the rotor angle was sampled 					*
		 * Place above the endat read to account for encoder internal delay */
		foc->t_angle = CLK_CYCLES();

		encoder_sample_flag = 1;//(!encoder_sample_flag) ? 1 : 0;

		if(encoder_sample_flag){
			/* Read motor angle from resolver sensor */
			EnDat_Status_t endat_status = EnDat_Read(&endat);
			if(endat_status != ENDAT_OK){
				return ENCODER_READ_ERROR;
			}
			/* Convert encoder angular velocity to motor's flux velocity*/
			foc->wr = endat.velocity*mot_par.np;

			foc->flux_position = endat.position*mot_par.np;
		}
		else{
			foc->flux_position = endat.position*mot_par.np + foc->wr* *foc->Ts;
		}
		break;

	case resolver:
		break;

	case inc_encoder:
		foc->wr = mot_par.np * read_inc_encoder(&inc_enc);
		break;
	case none:
		break;
	}

	return INVERTER_OK;
}

uint32_t angle_counter;
uint8_t resolver_learn_start = 0;

double phi_step;
int16_t offset_buf[OFFSET_BUF_SIZE];
uint32_t intrv_tick, intrv;
uint32_t Id_settle_tick, Id_settle_time;
uint16_t necnt;
double temp_phi_pu;
uint8_t start_aquisition = 0;

uint8_t rotation = 1;
#define ROTATION_NUM 20
double weight1, weight2;

uint32_t angle_step_interval;
Errors_t resolver_learn(foc_type_t *foc)
{
	Errors_t status = 0;

	control_mode_command = TORQUE_CONTROL;
	necnt++;

	if(ctrl.velocity_request==0) ctrl.velocity_request = 1;

	angle_step_interval = 1e6*60/(ctrl.velocity_request*32768);

	if(resolver_learn_start)
	{
		Id_settle_time = TIME_MS() - Id_settle_tick;
		intrv = TIME_US() - intrv_tick;
		save_offset_buf_flag = 0;
		foc->Id_ref = ctrl.f32_trq_req;

		if(Id_settle_time >= 2000 && start_aquisition <=2)
		{
			Id_settle_tick = TIME_MS();
			start_aquisition++;
			memset(offset_buf, 0, OFFSET_BUF_SIZE*2);
		}
		else if(intrv >= angle_step_interval && start_aquisition >=2){
			uint16_t new_offset = (angle_counter - endat.position_num)%32768;
			weight1 = ((double)rotation - 1.0)/(double)rotation;
			weight2 = 1.0/(double)rotation;
			offset_buf[angle_counter] = ((uint16_t)(weight1*(double)offset_buf[angle_counter] + weight2*(double)new_offset))%32768;
			if(angle_counter < OFFSET_BUF_SIZE)
			{
				angle_counter++;
				temp_phi_pu = (double)angle_counter/(double)OFFSET_BUF_SIZE;
				foc->phi = temp_phi_pu*mot_par.np*M_TWOPI;
			}

			if(angle_counter >= OFFSET_BUF_SIZE && rotation < ROTATION_NUM)
			{
				rotation++;
				angle_counter = 0;
				//temp_phi_pu = 0;
			}
			if((angle_counter >= OFFSET_BUF_SIZE && rotation >=ROTATION_NUM) || !resolver_learn_start)
			{
				resolver_learn_start = 0;
				save_offset_buf_flag = 1;
				angle_counter = 0;
				//foc->phi = 0;
				start_aquisition = 0;
			}
			intrv_tick = TIME_US();
			Id_settle_tick = TIME_MS();
		}
	}
	else
	{
		foc->Id_ref = 0;
		Id_settle_tick = TIME_MS();
	}
	status = FOC_Clarke_Park_transform(foc);
	if(status != INVERTER_OK){
		return status;
	}

	ctrl.Vdq = CC_Controller_Update(&ctrl);
	if(status != INVERTER_OK){
		return status;
	}
	foc->Vd = ctrl.Vdq.Vd;
	foc->Vq = ctrl.Vdq.Vq;

	status = ClarkeParkInverse(foc);
	if(status != INVERTER_OK){
		return status;
	}
	status = SET_CCR_VALUES(foc->V1_out, foc->V2_out, foc->V3_out);
	if(status != INVERTER_OK){
		return status;
	}
	return status;
}

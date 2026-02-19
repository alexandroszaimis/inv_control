/*
 * dtc.h
 *
 *  Created on: Sep 30, 2025
 *      Author: alexa
 */

#ifndef INC_DTC_H_
#define INC_DTC_H_

#include "read_sensor.h"

typedef struct
{
	double psi_a;
	double psi_b;
	float trq_actual;
	float trq_ref;
	float trq_hyst;
	float psi_ref;
	float psi_ref_nonsat;
	float psi_ref_sat;
	float kfw;
	float psi_actual;
	float psi_hyst;
	float psi_angle;
	float psi_angle_6;
	float psi_angle_prv;
	uint16_t sector;
	int8_t dtrq;
	int8_t dpsi;

	uint8_t arr_line;
	uint16_t vector;
	uint8_t prcntg;
	uint16_t sw_table_out[3];

	float V_fb[3];

	float tau;
	float wlpf_tau;
	float lamda;

	float dpsi_a;
	float dpsi_b;

	float psi_error;
	float trq_error;
	float flux_Kp;
	float flux_Ki;
	float flux_Aw;
	float trq_Kp;
	float trq_Ki;
	float trq_Aw;
	float flux_integral;
	float trq_integral;

	float V1_fb,V2_fb,V3_fb;
	float Va_fb, Vb_fb;

	float delta_t;
	float fw_time;
	float psi_min;
	float fw_Ki;

} dtc_type_t;

typedef struct
{
	uint32_t sw_frq;
	float min_switch_time;

	float sw_period;

	uint8_t sw_table_in[3];

	uint8_t sw_table_out[3];
	uint8_t sw_table_out_prv[3];

	uint8_t sw_flag[3];

	uint32_t delta_t[3];
	uint32_t prv_time[3];
	uint32_t last_delta_t[3];

}dtc_lim_fsw_type_t;

extern dtc_type_t dtc;

extern uint32_t dtc_fsw_actual[4];;

extern double dpsi_a, dpsi_b;

extern I_Output FW_Controller_Update(ctrl_type_t *ctrl, float Iq_ref_fw, float Id_nom, float Id_min);

void DTC_LUT_run(foc_type_t *foc);

Errors_t DTC_SVM_run(foc_type_t *foc);

void dtc_init();


#endif /* INC_DTC_H_ */

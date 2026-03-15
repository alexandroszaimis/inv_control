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

void modified_DFO(foc_type_t *foc, dtc_type_t *dtc);

void DTC_LUT_run(foc_type_t *foc);

Errors_t DTC_SVM_run(foc_type_t *foc);

void dtc_init();


#endif /* INC_DTC_H_ */

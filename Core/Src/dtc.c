/*
 * dtc.c
 *
 *  Created on: Sep 30, 2025
 *      Author: alexa
 */
#include "dtc.h"

static const uint8_t choose_line_arr2[2][2] = {{4, 2},
							  	  	  	{3, 1}};
															  // dt | dpsi //xvris v0,v7
static const uint8_t choose_vector_arr2[4][6] = {{2, 3, 4, 5, 6, 1}, // 1  |  1
										  {3, 4, 5, 6, 1, 2}, // 1  | -1
										  	  {6, 1, 2, 3, 4, 5}, // 0  |  1
										  {5, 6, 1, 2, 3, 4}};// 0  | -1


static const uint8_t choose_line_arr[2][3] = {{6, 4, 2},
									   {5, 3, 1}};
														     // dt | dpsi //biblio
static const uint8_t choose_vector_arr[6][6] = {{2, 3, 4, 5, 6, 1}, // 1  |  1
							   	   	   	 {3, 4, 5, 6, 1, 2}, // 1  | -1
										 {7, 0, 7, 0, 7, 0}, // 0  |  1
										 {7, 0, 7, 0, 7, 0}, // 0  | -1
										 {6, 1, 2, 3, 4, 5}, // -1 |  1
										 {5, 6, 1, 2, 3, 4}};// -1 | -1

static const uint8_t switch_state[8][3] = {{0, 0, 0},
						  	  	    {1, 0, 0},
									{1, 1, 0},
									{0, 1, 0},
									{0, 1, 1},
									{0, 0, 1},
									{1, 0, 1},
									{1, 1, 1}};

dtc_type_t dtc;

dtc_lim_fsw_type_t dtc_flim;

uint8_t dtc_mode = 1;

float signed_v1, signed_v2, signed_v3;

uint8_t vcnt = 0;

Moving_avg Tsw_ave;
uint32_t fsw_ave;

uint32_t tsw_temp;

double gm;
float fhp;

double wc;
double K;

double norm;

double b0;
double b1;
double b2;
double a1;
double a2;

double dpsi_a_2;
double dpsi_a_1;
double psi_a_2;
double psi_a_1;

double dpsi_b_2;
double dpsi_b_1;
double psi_b_2;
double psi_b_1;
double psi_a_hp, psi_b_hp;
float adc_res_error;

float dwdt;
float w_tau1, w_tau2;
float max_dwdt;

void dtc_init()
{
	dtc_flim.sw_frq = settings.Fsw*1000;
	dtc_flim.sw_period = 1.0f/(float)dtc_flim.sw_frq * 1e6f;

	dtc_flim.min_switch_time = 0;

	dtc.prcntg = settings.dtclut_trq_hyst_prcnt;

	dtc.psi_ref = mot_par.psi_nom;

	dtc.psi_hyst = settings.dtclut_flux_hyst;

	Tsw_ave.sample_number = 50;

	dtc.tau = 50e-3;
	w_tau1 = 10e-3;
	w_tau2 = 20e-3;

	float max_trq = 10;
	max_dwdt = max_trq/mot_par.J;

	dtc.kfw = 5;

	dtc.wlpf_tau = 10e-3;

	fhp = 0.5;                // e.g., 2.0 Hz

	dtc.lamda = settings.dtc_lamda;

	adc_res_error = (1.0 * 3.3/ADC1_FS)/(0.012f * 0.49809588661f);

	dtc.flux_Kp = settings.dtcsvm_Kp_flux;
	dtc.flux_Ki = settings.dtcsvm_Ki_flux;
	dtc.trq_Kp = settings.dtcsvm_Kp_trq;
	dtc.trq_Ki = settings.dtcsvm_Ki_trq;

}

float psi_sqr;

float w1_nofilt;
float w_prv;

float alpha;

static inline void wr_estimation(foc_type_t *foc, dtc_type_t *dtc)
{
	if((dtc->psi_angle < (M_PI - 0.2f)) && (dtc->psi_angle > (-M_PI + 0.2f))){
		w1_nofilt = (2.0f * (dtc->psi_angle - dtc->psi_angle_prv)	/* Note: derivative on measurement, therefore minus sign in front of equation! */
				+ (2.0f * w_tau1 - *foc->Ts) * w1_nofilt)
	                        				/ (2.0f * w_tau1 + *foc->Ts);
	}
	dtc->psi_angle_prv = dtc->psi_angle;

//	dwdt = (w1_nofilt-w_prv)/foc->Ts;
//
//	if(dwdt > max_dwdt)
//	{
//		w1_nofilt = w_prv + foc->Ts*max_dwdt;
//	}
//
//	if(dwdt < -max_dwdt)
//	{
//		w1_nofilt = w_prv - foc->Ts*max_dwdt;
//	}

	alpha = expf(-*foc->Ts / w_tau2);
	foc->w1 = (1.0f - alpha) * w1_nofilt + alpha * foc->w1;

	w_prv = foc->w1;

	psi_sqr = powf(dtc->psi_actual, 2.0f);
	if(psi_sqr < 0.1)
	{
		psi_sqr = 0.1;
	}
	foc->w2 = mot_par.RR*2.0f*dtc->trq_ref/(psi_sqr*3.0f*mot_par.np);

	foc->wr_est_nolp = foc->w1 - foc->w2;

	foc->wr_est = (1-*foc->Ts/dtc->wlpf_tau)*foc->wr_est_prv + (*foc->Ts/dtc->wlpf_tau)*foc->wr_est_nolp;

	foc->wr_est_prv = foc->wr_est;
}

uint16_t cntpsi;

float wmin = 5;

static inline void HankkinenLuomi_flux_estimator(foc_type_t *foc, dtc_type_t *dtc)
{
	float w = foc->w1;
//	if(w >= 0 && w < wmin) w = wmin;
//	else if(w < 0 && w > -wmin) w = -wmin;

	float signw = (w >= 0) ? 1 : -1;

	dtc->psi_a += *foc->Ts*(dtc->dpsi_a + dtc->dpsi_b*signw*dtc->lamda - fabsf(w)*dtc->lamda*dtc->psi_a);
	dtc->psi_b += *foc->Ts*(dtc->dpsi_b - dtc->dpsi_a*signw*dtc->lamda - fabsf(w)*dtc->lamda*dtc->psi_b);

}

uint8_t flux_integrator;
static inline void modified_DFO(foc_type_t *foc, dtc_type_t *dtc)
{
	/* Scale CCR outputs according to Timer1 ARR */
	dtc->V1_fb = foc->Vdc*((float)TIM1->CCR1 - ((float)(TIM1_Ticks-1)/2.0f))/(float)TIM1_Ticks;
	dtc->V2_fb = foc->Vdc*((float)TIM1->CCR2 - ((float)(TIM1_Ticks-1)/2.0f))/(float)TIM1_Ticks;
	dtc->V3_fb = foc->Vdc*((float)TIM1->CCR3 - ((float)(TIM1_Ticks-1)/2.0f))/(float)TIM1_Ticks;

	if(invstatus.hw_status_type.critical_hw_status != HW_INVERTER_ENABLED)
	{
		dtc->V1_fb = 0;
		dtc->V2_fb = 0;
		dtc->V3_fb = 0;
	}

	/*!!!!!! | V1+V2+V3 != 0 | !!!!!!*/
	/*COMPLETE typos for Clarke transform*/
	CLARKEF(dtc->V1_fb, dtc->V2_fb, dtc->V3_fb, &dtc->Va_fb, &dtc->Vb_fb);
	/*!!!!!! | V1+V2+V3 != 0 | !!!!!!*/

	GET_IMAX(foc);

	/* Clarke-Transform */
	CLARKEF(foc->I1, foc->I2, foc->I3, &foc->Ia, &foc->Ib);
	/*Transform line current to phase current to feed the controller*/
	foc->Ia_ph = foc->Ia/sett_control.D_coeff;
	foc->Ib_ph = foc->Ib/sett_control.D_coeff;

	/*multiply with sqrt(3) for delta connection*/
	dtc->dpsi_a = dtc->Va_fb*sett_control.D_coeff - foc->Ia_ph * mot_par.Rs;
	dtc->dpsi_b = dtc->Vb_fb*sett_control.D_coeff - foc->Ib_ph * mot_par.Rs;

	switch(flux_integrator)
	{
	case 0:
		HankkinenLuomi_flux_estimator(foc, dtc);
		break;
	case 1:
		gm = 2*M_PI*(double)fhp*(double)*foc->Ts;
		dtc->psi_a = dtc->dpsi_a * *foc->Ts + (1.0-gm) * dtc->psi_a;
		dtc->psi_b = dtc->dpsi_b * *foc->Ts + (1.0-gm) * dtc->psi_b;
		break;
	}

	if(invstatus.hw_status_type.critical_hw_status != HW_INVERTER_ENABLED)
	{
		dtc->psi_a = 0;
		dtc->psi_b = 0;
	}
	dtc->psi_a = SATURATE(dtc->psi_a, -10.0f, 10.0f);
	dtc->psi_b = SATURATE(dtc->psi_b, -10.0f, 10.0f);

	dtc->psi_actual = sqrtf(powf(dtc->psi_a, 2.0f) + powf(dtc->psi_b, 2.0f));

	dtc->trq_actual = (3*mot_par.np/2) * (dtc->psi_a*foc->Ib_ph - dtc->psi_b*foc->Ia_ph);

	float temp_psi_a, temp_psi_b;

	temp_psi_a = dtc->psi_a;
	temp_psi_b = dtc->psi_b;

	if(dtc->psi_actual < dtc->psi_ref/10.0f)
	{
		temp_psi_a = 0;
		temp_psi_b = 0;
	}

	dtc->psi_angle = atan2f(temp_psi_b, temp_psi_a);

	dtc->psi_angle_6 = dtc->psi_angle*3.0f/M_PI + 6.5f;

	dtc->sector = ((uint8_t)dtc->psi_angle_6%6);

}

void dtc_field_weakening_control(foc_type_t *foc, dtc_type_t *dtc)
{
	if((dtc->psi_angle < (M_PI - 0.2f)) && (dtc->psi_angle > (-M_PI + 0.2f))){
		foc->w1 = (2.0f * (dtc->psi_angle - dtc->psi_angle_prv)	/* Note: derivative on measurement, therefore minus sign in front of equation! */
				+ (2.0f * dtc->tau - *foc->Ts) * foc->w1)
	                        				/ (2.0f * dtc->tau + *foc->Ts);
	}
	dtc->psi_angle_prv = dtc->psi_angle;

	mot_par.nom_rpm = mot_par.no_load_rpm*foc->Vdc/mot_par.V_base;

	mot_par.w_base = mot_par.nom_rpm * 2.0f*M_PI/60.0f;

	float trq_error;

	if(fabs(foc->w1) > mot_par.w_base/2)
	{
		trq_error = 1.1f*dtc->trq_actual - dtc->trq_ref;
	}
	else
	{
		trq_error = 1;
	}

	dtc->psi_ref_nonsat =  dtc->psi_ref_nonsat + dtc->kfw * *foc->Ts * trq_error;

	/*Saturate Output*/
	dtc->psi_ref_sat = fmin(fmax(dtc->psi_ref_nonsat, mot_par.psi_min - mot_par.psi_nom), 0);

	dtc->psi_ref = dtc->psi_ref_sat + mot_par.psi_nom;
}

static inline void dtc_control(foc_type_t *foc, dtc_type_t *dtc)
{
	if(settings.dtclut_use_prcnt_trq_hyst)
	{
		dtc->trq_hyst = fabs(dtc->trq_ref)*(float)dtc->prcntg/100.0f;
		if(dtc->trq_hyst < settings.dtclut_trq_hyst_min)
		{
			dtc->trq_hyst = settings.dtclut_trq_hyst_min;
		}
		if(dtc->trq_hyst > settings.dtclut_trq_hyst_max)
		{
			dtc->trq_hyst = settings.dtclut_trq_hyst_max;
		}
	}
	else
	{
		dtc->trq_hyst = settings.dtclut_trq_hyst;
	}
	switch(dtc_mode)
	{
	case 1:
		if(foc->wr_control > 20 || (foc->wr_control>=-20 && dtc->trq_ref >= 0))
		{
			if(dtc->trq_ref - dtc->trq_actual > dtc->trq_hyst)
			{
				dtc->dtrq = 1;
			}
			else if(dtc->trq_ref - dtc->trq_actual < -dtc->trq_hyst)
			{
				dtc->dtrq = 0;
			}
		}
		else
		{
			if(dtc->trq_ref - dtc->trq_actual > dtc->trq_hyst)
			{
				dtc->dtrq = 0;
			}
			else if(dtc->trq_ref - dtc->trq_actual < -dtc->trq_hyst)
			{
				dtc->dtrq = -1;
			}
		}
		if(dtc->psi_ref - dtc->psi_actual > dtc->psi_hyst){
			dtc->dpsi = 1;
		}
		else if(dtc->psi_ref - dtc->psi_actual < (-dtc->psi_hyst)){
			dtc->dpsi = 0;
		}

		dtc->arr_line = choose_line_arr[dtc->dpsi][dtc->dtrq+1];

		dtc->vector = choose_vector_arr[dtc->arr_line-1][dtc->sector];
		break;
	case 2:
		if(dtc->trq_ref - dtc->trq_actual > dtc->trq_hyst)
		{
			dtc->dtrq = 1;
		}
		else if(dtc->trq_ref - dtc->trq_actual < -dtc->trq_hyst)
		{
			dtc->dtrq = 0;
		}
		if(dtc->psi_ref - dtc->psi_actual > dtc->psi_hyst){
			dtc->dpsi = 1;
		}
		else if(dtc->psi_ref - dtc->psi_actual < (-dtc->psi_hyst)){
			dtc->dpsi = 0;
		}

		dtc->arr_line = choose_line_arr2[dtc->dpsi][dtc->dtrq];

		dtc->vector = choose_vector_arr2[dtc->arr_line-1][dtc->sector];
		break;
	}
}

static inline void limit_fsw(dtc_lim_fsw_type_t *dtc_flim, uint8_t *sw_table_in, uint8_t *sw_table_out)
{
	Tsw_ave.value = dtc_flim->last_delta_t[0];

	tsw_temp = Moving_Average(&Tsw_ave);
	if(tsw_temp){
		fsw_ave = 1e6/tsw_temp;
	}

	for(int i=0; i<3; i++){

		dtc_flim->sw_table_in[i] = sw_table_in[i];
		dtc_flim->delta_t[i] = TIME_US() - dtc_flim->prv_time[i];

		dtc_flim->sw_flag[i] = 0;

		//if sw_flag == 1 then a switch change is possible.
		//check if the new state is different. if it's not do nothing, otherwise switch

		if((dtc_flim->delta_t[i]+dtc_flim->last_delta_t[i]) > dtc_flim->sw_period && dtc_flim->delta_t[i] > dtc_flim->min_switch_time){
			dtc_flim->sw_flag[i] = 1;
		}

		if(sw_table_in[i] != dtc_flim->sw_table_out_prv[i]){
			if(dtc_flim->sw_flag[i]){
				dtc_flim->sw_table_out[i] = sw_table_in[i];
				dtc_flim->prv_time[i] = TIME_US();
				dtc_flim->last_delta_t[i] = dtc_flim->delta_t[i];
			}
			else{
				dtc_flim->sw_table_out[i] = dtc_flim->sw_table_out_prv[i];
			}
		}
		else{
			dtc_flim->sw_table_out[i] = dtc_flim->sw_table_out_prv[i];
		}

		sw_table_out[i] = dtc_flim->sw_table_out[i];

		dtc_flim->sw_table_out_prv[i] = dtc_flim->sw_table_out[i];
	}
}

static inline float svm_pi(float error, float Kp, float Ki, float Aw, float Ts, float *integral)
{
	float proportional = Kp * error;

	*integral = *integral + (error + Aw) * Ki * Ts;

	if(invstatus.hw_status_type.critical_hw_status != HW_INVERTER_ENABLED)
	{
		*integral = 0;
	}

	return *integral+proportional;
}

CC_Output dtc_vdq;

double pi_Vd, pi_Vq;
double psi_d, psi_q;

static inline void dtc_svm_control(foc_type_t *foc, dtc_type_t *dtc)
{
	dtc->psi_error = dtc->psi_ref - dtc->psi_actual;

	dtc->flux_Aw = ctrl.antiw_d/dtc->flux_Kp;

	pi_Vd = svm_pi(dtc->psi_error, dtc->flux_Kp, dtc->flux_Ki, dtc->flux_Aw, *foc->Ts, &dtc->flux_integral);

	PARKF(dtc->psi_angle, foc->Ia_ph, foc->Ib_ph, &foc->Id, &foc->Iq);
	PARKF(dtc->psi_angle, dtc->psi_a, dtc->psi_b, &psi_d, &psi_q);

	float id_x_rs = (settings.dtcsvm_use_i_x_r) ? foc->Id*mot_par.Rs : 0.0f;
	float dec_d = (settings.dtcsvm_use_dec) ? foc->w1 * psi_q : 0.0f;
	ctrl.Vd_nonsat = pi_Vd + id_x_rs - dec_d;

	dtc->trq_error = dtc->trq_ref - dtc->trq_actual;

	dtc->trq_Aw = ctrl.antiw_q/dtc->trq_Kp;

	pi_Vq = svm_pi(dtc->trq_error, dtc->trq_Kp, dtc->trq_Ki, dtc->trq_Aw, *foc->Ts, &dtc->trq_integral);

	float iq_x_rs = (settings.dtcsvm_use_i_x_r) ? foc->Iq*mot_par.Rs : 0.0f;
	float dec_q = (settings.dtcsvm_use_dec) ? foc->w1 * psi_d : 0.0f;
	ctrl.Vq_nonsat = pi_Vq + iq_x_rs + dec_q;

	dtc_vdq = voltage_sat(&ctrl);

	foc->Vd = dtc_vdq.Vd;
	foc->Vq = dtc_vdq.Vq;
}

static inline void assign_tim_values(uint8_t sw_table[3])
{
	if(sw_table[0])
	{
		TIM1->CCR1 = TIM1->ARR;
		GPIO_WRITE(GPIOE, GPIO_PIN_9, 1);
		GPIO_WRITE(GPIOE, GPIO_PIN_8, 0);
	}
	else
	{
		TIM1->CCR1 = 0;
		GPIO_WRITE(GPIOE, GPIO_PIN_9, 0);
		GPIO_WRITE(GPIOE, GPIO_PIN_8, 1);
	}
	if(sw_table[1])
	{
		TIM1->CCR2 = TIM1->ARR;
		GPIO_WRITE(GPIOE, GPIO_PIN_11, 1);
		GPIO_WRITE(GPIOE, GPIO_PIN_10, 0);
	}
	else
	{
		TIM1->CCR2 = 0;
		GPIO_WRITE(GPIOE, GPIO_PIN_11, 0);
		GPIO_WRITE(GPIOE, GPIO_PIN_10, 1);
	}
	if(sw_table[2])
	{
		TIM1->CCR3 = TIM1->ARR;
		GPIO_WRITE(GPIOE, GPIO_PIN_13, 1);
		GPIO_WRITE(GPIOE, GPIO_PIN_12, 0);
	}
	else
	{
		TIM1->CCR3 = 0;
		GPIO_WRITE(GPIOE, GPIO_PIN_13, 0);
		GPIO_WRITE(GPIOE, GPIO_PIN_12, 1);
	}
}

void DTC_LUT_run(foc_type_t *foc)
{
	wr_estimation(foc, &dtc);

	modified_DFO(foc, &dtc);

//	dtc_field_weakening_control(foc, &dtc);

	if((ctrl.velocity_request == 0 && ctrl.num_trq_req == 0) && fabsf(foc_out.w1 < 2))
	{
		ctrl.Iq_ref_nom = 0;
	}

	foc->Iq_ref = ctrl.Iq_ref_nom;
	dtc.trq_ref = ctrl.Iq_ref_nom;
	dtc_control(foc, &dtc);

	limit_fsw(&dtc_flim, (uint8_t*)switch_state[dtc.vector], dtc.sw_table_out);

//	memcpy(dtc.sw_table_out, (uint8_t*)switch_state[dtc.vector], 3);
	assign_tim_values(dtc.sw_table_out);
}

Errors_t DTC_SVM_run(foc_type_t *foc)
{
	Errors_t status = 0;

	wr_estimation(foc, &dtc);

	modified_DFO(foc, &dtc);

	if((ctrl.velocity_request == 0 && ctrl.num_trq_req == 0) && fabsf(foc_out.w1 < 1))
	{
		ctrl.Iq_ref_nom = 0;
	}

	ctrl.Idq_ref = FW_Controller_Update(&ctrl, ctrl.Iq_ref_nom, mot_par.psi_nom, mot_par.psi_min);

	dtc.psi_ref = ctrl.Idq_ref.Id_ref;
	dtc.trq_ref = ctrl.Iq_ref_nom;
	foc->Iq_ref = dtc.trq_ref;

	dtc_svm_control(foc, &dtc);

	foc_out.phi = dtc.psi_angle;

	ClarkeParkInverse(foc);

	/* Update TIM1 for 3rdHSPWM, output CCR values for PWM duty cycle*/
	status = SET_CCR_VALUES(foc_out.V1_out, foc_out.V2_out, foc_out.V3_out);
	if(status != INVERTER_OK){
		Inverter_Error_Handler(status);
	}

	return status;
}

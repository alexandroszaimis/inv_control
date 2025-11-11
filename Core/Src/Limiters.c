/*
 * Limiters.c
 *
 *  Created on: Apr 6, 2024
 *      Author: alexa
 */
#include "Limiters.h"

Temp_Limiter_Struct igbt_temp_lim;
Temp_Limiter_Struct motor_temp_lim;

extern I_Output Idq_ref_output;

Moving_avg Id_average;
Moving_avg Iq_average;

int32_t Id_average_arr[DQ_ARRAY_SIZE];
int32_t Iq_average_arr[DQ_ARRAY_SIZE];

double Ld_est;
double Lq_est;


float Protection_Limiters(ctrl_type_t *ctrl, Limiters *lim, I2t *I2t, foc_type_t *foc, float igbt_temp, float motor_temp);

void Temp_Limiter_Init(ctrl_type_t *ctrl,  foc_type_t *foc, IGBT_Temp *igbt_temp)
{
	ctrl->foc_out = foc;

	Id_average.sample_number = DQ_ARRAY_SIZE;
	Id_average.array = Id_average_arr;
	Iq_average.sample_number = DQ_ARRAY_SIZE;
	Iq_average.array = Iq_average_arr;

	igbt_temp_lim.derate_threshold = settings.igbt_temp_derate_thres;
	igbt_temp_lim.max_threshold = settings.igbt_temp_max_thres;

	motor_temp_lim.derate_threshold = settings.motor_temp_derate_thres;
	motor_temp_lim.max_threshold = settings.motor_temp_max_thres;

}

void Protection_Limiter_Monitor(Limiters *lim, ctrl_type_t *ctrl)
{
	if(lim->igbt_temp_lim_Imax < settings.Imax_ph-0.1){
		limiter_status.IGBTTemp = ACTIVE;
	}
	else{
		limiter_status.IGBTTemp = INACTIVE;
	}

	if(lim->motor_temp_lim_Imax < settings.Imax_ph-0.1){
		limiter_status.MotorTemp = ACTIVE;
	}
	else{
		limiter_status.MotorTemp = INACTIVE;
	}

	if(lim->I2t_lim_Imax < settings.Imax_ph-0.1){
		limiter_status.I2tLimiter = ACTIVE;
	}
	else{
		limiter_status.I2tLimiter = INACTIVE;
	}

	if(lim->stallLim_Imax < settings.Imax_ph-0.1){
		limiter_status.StallLimiter = ACTIVE;
	}
	else{
		limiter_status.StallLimiter = INACTIVE;
	}
	if((fabsf(ctrl->spd_iq_ref) < fabsf(ctrl->f32_trq_req_ramped)) && control_mode_command == TORQUE_CONTROL){
		limiter_status.SpeedLimiter = ACTIVE;
	}
	else{
		limiter_status.SpeedLimiter = INACTIVE;
	}
	if((lim->power_lim_Imax.I_max < settings.Imax_ph-0.1 && ctrl->Iq_ref_nom > 0.1) || (lim->power_lim_Imax.I_min > -(settings.Imax_ph-0.1) && ctrl->Iq_ref_nom < -0.1)){
		limiter_status.PowerLimiter = ACTIVE;
	}
	else{
		limiter_status.PowerLimiter = INACTIVE;
	}

}

/* Input Imax according to protection limiters*/
Limiter_Set SetLimiters(ctrl_type_t *ctrl, Limiters *lim, Pwr_Lim *pwrlim,  I2t *I2t, float igbt_temp, float motor_temp)
{
	Limiter_Set limit;

	lim->Imax = Protection_Limiters(ctrl, lim, I2t, ctrl->foc_out, igbt_temp, motor_temp);

	ctrl->f32_max_trq = (float)ctrl->num_max_trq/(float)settings.max_trq_num;
	ctrl->f32_min_trq = (float)ctrl->num_min_trq/(float)settings.max_trq_num;

	ctrl->vcu_Imax = ctrl->f32_max_trq*settings.Imax_ph;
	ctrl->vcu_Imin = ctrl->f32_min_trq*settings.Imax_ph;

	float Imax = min(fabs(ctrl->vcu_Imax), lim->Imax);
	float Imin = max(ctrl->vcu_Imin, -lim->Imax);;

	lim->power_lim_Imax = PowerLimiter(pwrlim, ctrl, ctrl->foc_out);

	limit.Imax = min(lim->power_lim_Imax.I_max, Imax);
	limit.Imin = max(lim->power_lim_Imax.I_min, Imin);

	int16_t max_velocity = min(ctrl->vcu_max_velocity, mot_par.max_rpm);
	int16_t min_velocity = max(ctrl->vcu_min_velocity, mot_par.min_rpm);

	limit.max_velocity = max_velocity;
	limit.min_velocity = min_velocity;

	return limit;
}

float Protection_Limiters(ctrl_type_t *ctrl, Limiters *lim, I2t *I2t, foc_type_t *foc, float igbt_temp, float motor_temp){

	lim->igbt_temp_lim_Imax = Temp_Limiter(&igbt_temp_lim, igbt_temp);

	lim->motor_temp_lim_Imax = Temp_Limiter(&motor_temp_lim, motor_temp);

	lim->I2t_lim_Imax = I2t_Limiter(ctrl, foc, I2t);

	lim->stallLim_Imax = StallLimiter(foc);

	Protection_Limiter_Monitor(lim, ctrl);

	float Imax = min(min(min(lim->igbt_temp_lim_Imax, lim->motor_temp_lim_Imax),
									lim->I2t_lim_Imax),
									lim->stallLim_Imax);

	if(Imax > settings.Imax_ph){
		Imax = settings.Imax_ph;
	}
	if(Imax < 0){
		Imax = 0;
	}

	return Imax;
}

float I2t_Limiter(ctrl_type_t *ctrl, foc_type_t *foc, I2t *I2t) {

	/*Calculate total current magnitude*/
	I2t->I_mag = sqrt(powf(ctrl->foc_out->Id_filt, 2.0) + powf(ctrl->foc_out->Iq_filt, 2.0));

	/*Calculate the allowed continuous current threshold*/
	I2t->I_thres = settings.I_o_ph + (settings.Inom_ph - settings.I_o_ph)*abs(foc->motor_rpm)/mot_par.nom_rpm;

	I2t->I2t_max = settings.overload_interval * (settings.Imax_ph*settings.Imax_ph - powf(I2t->I_thres, 2.0));
	I2t->I2t_max_limited = settings.overload_interval * (settings.Imax_ph*settings.Imax_ph - powf(I2t->I_thres, 2.0)) * settings.overload_limiter;

	/*Measure the sampling time*/
	I2t->Ts = TIME_US() - I2t->tick;
	if(I2t->tick > TIME_US()){
		I2t->Ts = 4294967295 - I2t->tick + TIME_US();
	}
	I2t->tick = TIME_US();
	I2t->Tsf = (double)I2t->Ts/1000000.0;

	/*I2t Calculation*/
	I2t->I2t += (I2t->Tsf)*(pow(I2t->I_mag, 2.0) - pow(I2t->I_thres, 2.0));
	I2t->I2t = fmax(I2t->I2t, 0);

	/*Clamp at I_con if I2t_max is exceeded*/
	if(I2t->I2t >= I2t->I2t_max) {
		I2t->time = settings.t_drop;
		return I2t->I_thres;
	}

	/* I = I_max */
	if(I2t->I2t_max_limited > I2t->I2t) {
		I2t->time = 0;
		return settings.Imax_ph;
	}

	/* Use the function f(t) to limit the current*/
	else {
		I2t->time += I2t->Tsf;
		I2t->f_t = settings.Imax_ph - sqrt(I2t->time)*(settings.Imax_ph - I2t->I_thres)/sqrt(settings.t_drop);
		I2t->f_t = fmax(I2t->f_t, I2t->I_thres);
		I2t->f_t = fmin(I2t->f_t, settings.Imax_ph);
		return I2t->f_t;
	}

}

/*Limit the phase current above the derate threshold with the square of the temperature rise above it*/
float Temp_Limiter(Temp_Limiter_Struct *temp, float temperature)
{
	temp->temp = temperature;

	if(temp->temp > temp->derate_threshold){

		if(temp->temp >= temp->max_threshold){
			return 0;
		}
		temp->distance = temp->max_threshold - temp->derate_threshold;
		temp->diff = temp->temp - temp->derate_threshold;

		temp->temp_lim_trq = settings.Imax_ph * powf(((temp->distance - temp->diff)/temp->distance), 2.0);

		return temp->temp_lim_trq;
	}
	else{

		return settings.Imax_ph;
	}
}

/* Limits phase current at very low speeds to avoid uneven phase overheating 	*
 * not observable by temperature sensors of the motors and igbt modules			*/
float StallLimiter(foc_type_t *foc)
{
	foc->fund_freq = fabs(foc->wr_est/(2*M_PI));

	float I_max;

	if(foc->fund_freq >= settings.min_freq){

		return settings.Imax_ph;
	}
	else{
		if(settings.min_freq > 0){
			I_max = (foc->fund_freq/settings.min_freq)*(settings.Imax_ph/2) + (settings.Imax_ph/2);
		}
		else
		{
			I_max = settings.Imax_ph;
		}
	}

	return I_max;
}

/* 1.Transforms torque request to current request to be fed on the speed limiter or the speed controller *
 * 2.Limits the requested torque to stay within the power limits                                         */
I_Lim PowerLimiter(Pwr_Lim *pwrlim, ctrl_type_t *ctrl, foc_type_t *foc){

	I_Lim Iq_lim;

	Errors_t status = Power_Monitoring(pwrlim, ctrl->foc_out);
	if(status != INVERTER_OK){
		Inverter_Error_Handler(status);
	}

	/* If speed != 0 check if requested torque will exceed max/min power *
	 * Limit the requested torque accordingly							 */
	if((ctrl->foc_out->wm > 2) || (ctrl->foc_out->wm < -2)){

		pwrlim->max_trq = fabs(settings.max_power * 1000.0f/ ctrl->foc_out->wm);
		pwrlim->min_trq = -fabs(settings.min_power * 1000.0f/ ctrl->foc_out->wm);

		if(fabsf(ctrl->foc_out->Id_ref) > 0.5){
			pwrlim->Iq_ref_max = pwrlim->max_trq/(3*mot_par.np/2 * (foc->psi + (mot_par.Ld - mot_par.Lq) * ctrl->foc_out->Id_ref));
			pwrlim->Iq_ref_min = pwrlim->min_trq/(3*mot_par.np/2 * (foc->psi + (mot_par.Ld - mot_par.Lq) * ctrl->foc_out->Id_ref));
		}
		else{
			pwrlim->Iq_ref_max = pwrlim->max_trq/(3*mot_par.np/2 * foc->psi);
			pwrlim->Iq_ref_min = pwrlim->min_trq/(3*mot_par.np/2 * foc->psi);
		}
		Iq_lim.I_max = pwrlim->Iq_ref_max;
		Iq_lim.I_min = pwrlim->Iq_ref_min;
	}
	else{
		Iq_lim.I_max = settings.Imax_ph;
		Iq_lim.I_min = -settings.Imax_ph;
	}

	if(Iq_lim.I_max > settings.Imax_ph){
		Iq_lim.I_max = settings.Imax_ph;
	}
	if(Iq_lim.I_min < -settings.Imax_ph){
		Iq_lim.I_min = -settings.Imax_ph;
	}

	return Iq_lim;
}

uint32_t u32_Ts_pwrlim,u32_tick_pwrlim;
float Ts_pwrlim;
Errors_t Power_Monitoring(Pwr_Lim *pwrlim, foc_type_t *foc){

	foc->Id_32t = foc->Id * 10000;
	foc->Iq_32t = foc->Iq * 10000;

	Id_average.value = foc->Id_32t;
	Iq_average.value = foc->Iq_32t;

	foc->Id_filt = (float)Moving_Average(&Id_average) / 10000.0f;
	foc->Iq_filt = (float)Moving_Average(&Iq_average) / 10000.0f;

	if(fabs(foc->Id_filt) < 0.1)
		Ld_est = ((mot_par.Rs * foc->Iq_filt - foc->Vq*foc->Vdc)/foc->wr - foc->psi)/foc->Id_filt;

	if(fabs(foc->Iq_filt) < 0.1)
		Lq_est = (mot_par.Rs * foc->Id_filt - foc->Vd*foc->Vdc)/(foc->wr*foc->Iq_filt);

	foc->Itot_ph = sqrt(powf(foc->Id_filt, 2) + powf(foc->Iq_filt, 2));

	foc->Itot_line = foc->Itot_ph*sett_control.D_coeff;

	if(settings.mode == FOC){

		if(settings.motor_type == PMSM)
		{
			pwrlim->psi_ref = foc_out.Id_ref*mot_par.Ld + mot_par.psi_pm;
			pwrlim->psi_actual = foc_out.Id_filt*mot_par.Ld + mot_par.psi_pm;
			/* torque output according to reference current */
			pwrlim->trq_ref = 3*mot_par.np/2 * (foc->Iq_ref * foc->psi + (mot_par.Ld - mot_par.Lq) * foc->Iq_ref * foc->Id_ref);
			/* torque output according to filtered actual current */
			pwrlim->trq_actual = 3*mot_par.np/2 * (foc->Iq_filt * foc->psi + (mot_par.Ld - mot_par.Lq) * foc->Iq_filt * foc->Id_filt);
		}
		if(settings.motor_type == INDUCTION)
		{
			pwrlim->psi_ref = foc_out.psi;
			float dpsi = (foc_out.Id * mot_par.LM - pwrlim->psi_actual) * mot_par.RR / mot_par.LM;
			u32_Ts_pwrlim = TIME_MS() - u32_tick_pwrlim;
			u32_tick_pwrlim = TIME_MS();
			Ts_pwrlim = (float)u32_Ts_pwrlim / 1000.0f;
			pwrlim->psi_actual += Ts_pwrlim * dpsi;
			pwrlim->trq_ref = 3*mot_par.np/2 * foc->Iq_ref * pwrlim->psi_ref;
			pwrlim->trq_actual = 3*mot_par.np/2 * foc->Iq_filt * pwrlim->psi_actual;
		}
	}
	else{
		pwrlim->trq_ref = dtc.trq_ref;
		pwrlim->trq_actual = dtc.trq_actual;
		pwrlim->psi_ref = dtc.psi_ref;
		pwrlim->psi_actual = dtc.psi_actual;
	}
	/* Power according to reference torque */
	pwrlim->pwr_ref = pwrlim->trq_ref * foc->wm;

	/* Power according to actual torque */
	pwrlim->pwr_actual = pwrlim->trq_actual * foc->wm;

	if(pwrlim->pwr_ref  < (1500*settings.max_power-5)){	//1.5 safety factor
//		return EXCESSIVE_REGEN_REQUESTED;
	}
	if(pwrlim->pwr_actual  < 2000*settings.min_power-5){	//2.0 safety factor
//		return EXCESSIVE_REGEN_DETECTED;
	}

	return INVERTER_OK;
}

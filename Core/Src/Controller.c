#include "Controller.h"

I_Output Idq_ref_output;
CC_Output Vdq_output;
CC_Output Vdq_output_6th;

uint8_t nan_cnt, inf_cnt;

float maxi;

int16_t maxrpm;

float maxar,minar;

float proportionalmin, errormin;

uint8_t errrcnt;

uint16_t imaxcnt;

float arr_buf[1000];

uint16_t arr_cnt;

float imax_hardlimit;

double Vdc_vitual_offset;

float upperlimit, lowerlimit;

motor_parameters_t mot_par;

Errors_t CTRL_Check_Errors(ctrl_type_t *ctrl, foc_type_t *foc);
int16_t SpeedReferenceGenerator(ctrl_type_t *ctrl, float request);
float Spd_Controller_Update(ctrl_type_t *ctrl, float spd_ref, float lim_max, float lim_min);
float VoltageController(ctrl_type_t *ctrl, double Vmetro, double rise_time, double fall_time);
float SpeedHardLimiter(ctrl_type_t *ctrl, float Iq_ref);
void CurrentControl();

void CC_Controller_Init(ctrl_type_t *ctrl, motor_parameters_t *mot_par) {

	ctrl->current_slew_rate = 1000.0*settings.Imax_ph/settings.current_ramp_time;

	/*-------------Controller Gains--------------*/
	ctrl->current_t_rise = settings.cc_trise;
	ctrl->ac = log(9)/ctrl->current_t_rise;

	ctrl->fw_t_rise = settings.fw_trise;
	ctrl->afw = log(9)/ctrl->fw_t_rise;

	ctrl->speed_t_rise = settings.spdc_trise;
	ctrl->as = log(9)/ctrl->speed_t_rise;

	mot_par->J = settings.J;
	mot_par->b = settings.b;
	mot_par->max_rpm = settings.max_rpm;
	mot_par->min_rpm = settings.min_rpm;
	mot_par->nom_rpm = settings.nom_rpm;
	mot_par->psi_nom = settings.psi_nom;
	mot_par->np = settings.np;
	mot_par->Rs = settings.Rs;
	mot_par->I_base = settings.I_base;

	mot_par->Ld = settings.Ld;
	mot_par->Lq = settings.Lq;
	mot_par->psi_pm = settings.psi_nom;

	/*induction*/
	ctrl->al_mcm = log(9)/settings.mcm_trise;
	ctrl->al_scvm = log(9)/settings.scvm_trise;
	mot_par->V_base = settings.v_base;
	mot_par->Z_base = mot_par->V_base/(mot_par->I_base);
	mot_par->no_load_rpm = settings.no_load_rpm;
	mot_par->Rr = settings.Rr;
	mot_par->Lls = settings.Lls;
	mot_par->Llr = settings.Llr;
	mot_par->Lm = settings.Lm;
	mot_par->w_base = settings.no_load_rpm*settings.np*2.0*M_PI/60.0;
	mot_par->beta = mot_par->Lm / (mot_par->Lm + mot_par->Llr);
	mot_par->LM = mot_par->beta * mot_par->Lm;
	mot_par->Ls = mot_par->LM + mot_par->Lls;
	mot_par->Lr = mot_par->LM + mot_par->Llr;
	//		mot_par->LM = 0.3354;
	mot_par->RR = pow(mot_par->beta, 2) * mot_par->Rr;
	//		mot_par->RR = 2.106;
	mot_par->Lsig = settings.Lsig;
	//		mot_par->Lsig = (mot_par->Lls + mot_par->Llr);
	mot_par->psi_nom = settings.psi_nom;

	ctrl->lamda  = settings.foc_lamda;
	ctrl->w_delta =  0.1*mot_par->w_base;

	switch(settings.motor_type)
	{
	case INDUCTION:
		mot_par->psi_nom = (mot_par->V_base/mot_par->w_base)*sqrt((1-pow(mot_par->w_base*mot_par->Lsig/mot_par->Z_base, 2))/(1+2*mot_par->Lsig/mot_par->LM));
		mot_par->psi_min = settings.psi_min;
		mot_par->ksi = (mot_par->Lsig + mot_par->LM)/mot_par->Lsig;
		mot_par->Id_nom = mot_par->psi_nom/(mot_par->LM);
		mot_par->Id_min = mot_par->psi_min/(mot_par->LM);
		mot_par->Ld = mot_par->Lsig;
		mot_par->Lq = mot_par->Lsig;

		ctrl->Kp_d=ctrl->ac*mot_par->Lsig;
		ctrl->Ki_d=pow(ctrl->ac, 2)*mot_par->Lsig;
		ctrl->Kp_q=ctrl->ac*mot_par->Lsig;
		ctrl->Ki_q=pow(ctrl->ac, 2)*mot_par->Lsig;
		ctrl->Ra_d = ctrl->ac * mot_par->Lsig - mot_par->Rs- mot_par->RR;
		ctrl->Ra_q = ctrl->ac * mot_par->Lsig - mot_par->Rs- mot_par->RR;
		break;
	case PMSM:
		ctrl->Kp_d = ctrl->ac * mot_par->Ld;
		ctrl->Ki_d = ctrl->ac*ctrl->ac * mot_par->Ld;
		ctrl->Ra_d = ctrl->ac * mot_par->Ld - mot_par->Rs;
		ctrl->Kp_q = ctrl->ac * mot_par->Lq;
		ctrl->Ki_q = ctrl->ac*ctrl->ac * mot_par->Lq;
		ctrl->Ra_q = ctrl->ac * mot_par->Lq - mot_par->Rs;

//		ctrl_6th.Kp_d = ctrl->Kp_d;
//		ctrl_6th.Ki_d = ctrl->Ki_d;
//		ctrl_6th.Ra_d = ctrl->Ra_d;
//		ctrl_6th.Kp_q = ctrl->Kp_q;
//		ctrl_6th.Ki_q = ctrl->Ki_q;
//		ctrl_6th.Ra_q = ctrl->Ra_q;
		break;
	}
	/*------------------*/
	/* Clear controller variables */
	ctrl->foc_out->psi_d = mot_par->psi_nom;
	ctrl->integrator_d = 0;
	ctrl->integrator_q = 0;
	ctrl->prevError_d  = 0;
	ctrl->prevError_q  = 0;

	ctrl->antiw_d = 0;
	ctrl->antiw_q = 0;

	ctrl->integral_error_d = 0;
	ctrl->integral_error_q = 0;

	/*sample time in s*/
	ctrl->Ts = 1.0/(double)(settings.Fs_trq*1000);
	ctrl->Ts_sp = 1.0/(double)(settings.Fs_speed*1000);

	ctrl->i_spd = 0;
	ctrl->spd_prevError = 0;
	ctrl->i_spd_error = 0;

	ctrl->Vdc_virtual_ramped = 0;

//	ctrl_6th.Ts = ctrl->Ts;
//	ctrl_6th.foc_out->psi_d = ctrl->foc_out->psi_d;
}

float spd_trise, spd_trise_sat;
uint8_t spd_en_flag;
void Spd_Controller_Gain_Calc(ctrl_type_t *ctrl)
{
	mot_par.nom_rpm = mot_par.no_load_rpm*ctrl->foc_out->Vdc/(mot_par.V_base*sett_control.Y_coeff);

	if(mot_par.nom_rpm) spd_trise = settings.spdc_trise*2.0f*fabsf((float)foc_out.motor_rpm)/mot_par.nom_rpm;

	spd_trise = SATURATE(spd_trise, settings.spdc_trise, settings.spdc_trise);

	/*Saturate Output*/
	if(invstatus.hw_status_type.critical_hw_status != HW_INVERTER_ENABLED)
	{
		spd_trise_sat = spd_trise*10;
		spd_en_flag = 0;
	}
	else if(!spd_en_flag)
	{
		if(spd_trise_sat > spd_trise)
		{
			spd_trise_sat -= spd_trise_sat * ctrl->Ts_sp/1.0f; //0.2 -> 200ms rise time for initial id_ref at enabling
		}
		else
		{
			spd_en_flag = 1;
		}
	}
	else
	{
		spd_trise_sat = spd_trise;
	}

	ctrl->speed_t_rise = spd_trise_sat;
	ctrl->as = log(9)/ctrl->speed_t_rise;

	switch(settings.mode)
	{
	case FOC:
		if(ctrl->foc_out->psi_d > 1e-5)
		{
			ctrl->ba = 2* (ctrl->as * mot_par.J-mot_par.b)/(3 * mot_par.np*mot_par.np * ctrl->foc_out->psi_d);
			ctrl->kps = 2 * ctrl->as * mot_par.J/(3 * mot_par.np*mot_par.np * ctrl->foc_out->psi_d);
			ctrl->kis = 2 * ctrl->as*ctrl->as * mot_par.J/(3 * mot_par.np*mot_par.np * ctrl->foc_out->psi_d);
		}
		break;
	default:
		ctrl->ba = (ctrl->as * mot_par.J-mot_par.b)/mot_par.np;
		ctrl->kps = ctrl->as * mot_par.J/mot_par.np;
		ctrl->kis = ctrl->as*ctrl->as * mot_par.J/mot_par.np;
		break;
	}
}

void FW_Controller_Init(ctrl_type_t *ctrl)
{
	ctrl->wbase = mot_par.nom_rpm * 6.283185f * mot_par.np/60.0f;
	ctrl->Id_ref_nonsat = 0;
	ctrl->antiw_dref = 0;
	ctrl->Vd_nonsat = 0;
	ctrl->Vq_nonsat = 0;
	ctrl->foc_out->Vpeak = 0;
}

uint32_t en_tick, en_time;
Errors_t GD_Enable(InvStatus *invstatus, Pwr_Lim *pwrlim, Start_t status)
{
	switch(status){
	case INITIALIZATION:
		invstatus->actual_state = INVERTER_DISABLE;
		break;

	case DONE:
		if((invstatus->vcu_command == INVERTER_ENABLE || invstatus->foc_out->motor_rpm > settings.low_rpm_thres) && invstatus->forced_state == INVERTER_ENABLE){
			invstatus->actual_state = INVERTER_ENABLE;
		}
		else{
			invstatus->actual_state = INVERTER_DISABLE;
		}
		break;
	}


	if(invstatus->actual_state == INVERTER_ENABLE && !invstatus->previous_state){
		invstatus->status = Output_Status(INVERTER_ENABLE);
		if(invstatus->status != INVERTER_OK){
			return invstatus->status;
		}

		invstatus->previous_state = 1;

		cl_delay(200);

		LATCHRESET_HIGH();

		en_tick = TIME_US();
		cl_delay(200);
		en_time = TIME_US() - en_tick;

		LATCHRESET_LOW();
	}
	else if(invstatus->actual_state == INVERTER_DISABLE){
		invstatus->status = Output_Status(INVERTER_DISABLE);
		if(invstatus->status != INVERTER_OK){
			return invstatus->status;
		}
		invstatus->previous_state = 0;
	}
	return INVERTER_OK;
}

float allowed_step;
float slew_rate_per_s;

void Input_ramp(ctrl_type_t *ctrl,
                    float request,
                    float slew_rate,
                    float *output,
					float ts)
{
    // If inverter disabled, force output to zero and return
    if (invstatus.actual_state == INVERTER_DISABLE) {
        *output = 0.0f;
        ctrl->diff = 0.0f;
        ctrl->sign = 0;
        ctrl->additional = 0.0f;
    }
    else
    {
    	// Desired change = request - current
    	ctrl->diff = (float)request - *output;
    	ctrl->sign = (ctrl->diff < 0.0f) ? -1 : 1;

    	// Allowed step this sample
    	allowed_step = ts * slew_rate;

    	// Apply the smaller of (remaining error) and (allowed step)
    	ctrl->additional = fminf(fabsf(ctrl->diff), allowed_step);
    	*output += ctrl->additional * (float)ctrl->sign;
    }
}

Errors_t CTRL_Check_Errors(ctrl_type_t *ctrl, foc_type_t *foc){

	if(foc->motor_rpm > maxrpm){
		maxrpm = foc->motor_rpm;
	}

	if(foc->motor_rpm > (ctrl->limit.max_velocity + POSITIVE_RPM_ERROR_THRESHOLD) || foc->motor_rpm < (ctrl->limit.min_velocity - NEGATIVE_RPM_ERROR_THRESHOLD)){
		return VELOCITY_EXCEEDS_MAXIMUM;
	}

	return INVERTER_OK;
}

int16_t speed_target;
float n_ref;
int16_t num_trq_req;
float I_target;
Errors_t speed_control(ctrl_type_t *ctrl)
{

	Spd_Controller_Gain_Calc(ctrl);

	Errors_t ctrl_status = CTRL_Check_Errors(ctrl, ctrl->foc_out);
	if(ctrl_status != INVERTER_OK){
		return ctrl_status;
	}

	float iq_ref_nom = 0;
	if(control_mode_command == SPEED_CONTROL)
	{
		/* generate speed controller's saturation limits*/
		I_target = ctrl->limit.Imax;
		Input_ramp(ctrl, I_target, ctrl->current_slew_rate, &ctrl->Imax_total, ctrl->Ts_sp);

		I_target = ctrl->limit.Imin;
		Input_ramp(ctrl, I_target, ctrl->current_slew_rate, &ctrl->Imin_total, ctrl->Ts_sp);
		/*----------------------------------------------*/

		speed_target = SpeedReferenceGenerator(ctrl, ctrl->velocity_request);

		Spd_Controller_Update(ctrl, speed_target, ctrl->Imax_total, ctrl->Imin_total);

		iq_ref_nom = ctrl->spd_iq_ref;
	}
	else if(control_mode_command == TORQUE_CONTROL)
	{
		num_trq_req = SATURATE(ctrl->num_trq_req, -((int16_t)settings.max_trq_num), (int16_t)settings.max_trq_num);
		ctrl->f32_trq_req = num_trq_req*settings.Imax_ph/settings.max_trq_num;
		I_target = ctrl->f32_trq_req;

		Input_ramp(ctrl, I_target, ctrl->current_slew_rate, &ctrl->f32_trq_req_ramped, ctrl->Ts_sp);

		n_ref = (I_target >= 0) ? ctrl->limit.max_velocity : ctrl->limit.min_velocity;

		speed_target = SpeedReferenceGenerator(ctrl, n_ref);

		ctrl->Imax_total = ctrl->limit.Imax;
		ctrl->Imin_total = ctrl->limit.Imin;
		Spd_Controller_Update(ctrl, speed_target, ctrl->Imax_total, ctrl->Imin_total);

		iq_ref_nom = (I_target >= 0) ? fminf(ctrl->spd_iq_ref, ctrl->f32_trq_req_ramped) : fmaxf(ctrl->spd_iq_ref, ctrl->f32_trq_req_ramped);

	}

	ctrl->Iq_ref_nom = SpeedHardLimiter(ctrl, iq_ref_nom);

	return INVERTER_OK;
}

Errors_t foc_torque_control(ctrl_type_t *ctrl, mode_t mode)
{
	if(mode != FAULT_MODE)
	{
		Vdc_vitual_offset = 0.05;

		ctrl->Idq_ref  = FW_Controller_Update(ctrl, ctrl->Iq_ref_nom, mot_par.Id_nom, mot_par.Id_min);

		ctrl->foc_out->Id_ref = ctrl->Idq_ref.Id_ref;
		ctrl->foc_out->Iq_ref = ctrl->Idq_ref.Iq_ref;
	}
	else
	{
		ctrl->foc_out->Id_ref = 0;
		ctrl->foc_out->Iq_ref = 0;
	}

	if(maxi < fabs(ctrl->foc_out->Iq_ref)){
		maxi = fabs(ctrl->foc_out->Iq_ref);
	}

	CurrentControl();

	return INVERTER_OK;
}

float speed_ref;
float speed_slew_rate;
int16_t SpeedReferenceGenerator(ctrl_type_t *ctrl, float request)
{
	speed_slew_rate = 1000.0*mot_par.nom_rpm/settings.velocity_ramp_time;

	if(request > mot_par.max_rpm) request = mot_par.max_rpm;
	else if(request < mot_par.min_rpm) request = mot_par.min_rpm;

	float speed_target;
	if((request - speed_ref) > 0) speed_target = min(request, ctrl->foc_out->motor_rpm + settings.spd_ref_offset);
	else if((request - speed_ref) < 0) speed_target = max(request, ctrl->foc_out->motor_rpm - settings.spd_ref_offset);
	else speed_target = request;

	Input_ramp(ctrl, speed_target, speed_slew_rate, &speed_ref, ctrl->Ts_sp);

	return (int16_t)speed_ref;
}

float SpeedHardLimiter(ctrl_type_t *ctrl, float Iq_ref)
{

	if(ctrl->foc_out->motor_rpm > (ctrl->limit.max_velocity + (POSITIVE_RPM_ERROR_THRESHOLD/2)) || ctrl->foc_out->motor_rpm < (ctrl->limit.min_velocity - (NEGATIVE_RPM_ERROR_THRESHOLD/2))){
		Iq_ref = 0;
	}

	return Iq_ref;
}

float Spd_Controller_Update(ctrl_type_t *ctrl, float spd_ref, float lim_max, float lim_min)
{
	if(spd_ref > ctrl->limit.max_velocity){
		spd_ref = ctrl->limit.max_velocity;
	}
	else if(spd_ref < ctrl->limit.min_velocity){
		spd_ref = ctrl->limit.min_velocity;
	}

	if (invstatus.hw_status_type.critical_hw_status != HW_INVERTER_ENABLED)
	{
		spd_ref = 0;
		ctrl->spd_error = 0;
	    ctrl->i_spd_error = 0;
	    ctrl->spd_antiw   = 0;
	    ctrl->i_spd       = 0;
	}

	float w_ref = spd_ref * mot_par.np * 0.104719755f;	//convert RPM to rad/s
	/*Speed Error Calculation*/
	ctrl->spd_error = (w_ref - ctrl->foc_out->wr_control);

	/*Proportional Calculation*/
	ctrl->spd_p = ctrl->kps * ctrl->spd_error;

	/*Integral Calculation*/
	ctrl->i_spd_error = (ctrl->spd_antiw/(ctrl->kps))+ ctrl->spd_error;
	ctrl->i_spd = ctrl->i_spd + 0.5f * ctrl->kis * ctrl->Ts_sp * (ctrl->i_spd_error + ctrl->spd_prevError);	/*Sampling time T is the same for all controllers, so it's only measured in the current controller*/

	/*save previous integral error for integrator*/
	ctrl->spd_prevError = ctrl->i_spd_error;

	/*active reactance ba*/
	ctrl->active_b = ctrl->ba * ctrl->foc_out->wr_control;

	/*Calculate output*/
	ctrl->spd_iq_ref = ctrl->spd_p + ctrl->i_spd - ctrl->active_b;

	/*Saturate Output*/
	ctrl->iq_ref_sign = (ctrl->spd_iq_ref < 0) ? -1.0 : 1.0;								 /*iq_ref_sign: 1 if w_ref > 0, -1 if w_ref < 0*/

	switch(ctrl->iq_ref_sign)
	{
	case 1:
		ctrl->spd_iq_ref = min(lim_max, ctrl->spd_iq_ref);
		break;
	case -1:
		ctrl->spd_iq_ref = max(lim_min, ctrl->spd_iq_ref);
	}

	/* saturated - non_saturated for anti-windup  							 *
	 * note that ctrl->foc_out->Iq_ref is used, output of the fw controller, *
	 * instead of ctrl->Iq_ref_nom, for proper antiwindup 					 */
	ctrl->spd_antiw = ctrl->foc_out->Iq_ref  - (ctrl->spd_p + ctrl->i_spd - ctrl->active_b);

	/*return Iq reference according to the speed controller*/
	return ctrl->spd_iq_ref;
}

float unknowng = 0.001;
float Iq_max, Iq_ref;
uint8_t fw_en_flag;
float fw_start_ma = 0.9;

I_Output FW_Controller_Update(ctrl_type_t *ctrl, float Iq_ref_fw, float Id_nom, float Id_min){

	switch(settings.motor_type){
	case PMSM:
		/*kfw calculation*/
		ctrl->kfw = ctrl->afw/(2*mot_par.Ld*ctrl->foc_out->Vpeak * max(ctrl->wbase, fabs(ctrl->foc_out->w1)));

		/*Calculate ideal Id for maximum torque, due to motor saliency*/
		ctrl->Id_nom = (mot_par.Ld - mot_par.Lq) * mot_par.I_base * fabs(ctrl->foc_out->Iq_ref)/ ctrl->foc_out->psi_d;

		/*Anti-windup value for integrator, via output clamping*/
		if(ctrl->Id_ref_nonsat > ctrl->Id_nom){
			ctrl->Id_ref_nonsat = ctrl->Id_nom;
		}
		else if(ctrl->Id_ref_nonsat < -ctrl->limit.Imax){
			ctrl->Id_ref_nonsat = -ctrl->limit.Imax;
		}

		if(ctrl->kfw > 1.0){
			ctrl->kfw = 1.0;
		}
		else if(ctrl->kfw < -1.0){
			ctrl->kfw = -1.0;
		}
		/*Integrate Voltage*/
		ctrl->v_mag = pow(fw_start_ma*ctrl->foc_out->Vpeak, 2.0) - pow(ctrl->Vd_nonsat, 2.0) - pow(ctrl->Vq_nonsat, 2.0);

		ctrl->Id_ref_nonsat =  ctrl->Id_ref_nonsat + ctrl->kfw * ctrl->Ts * ctrl->v_mag;

		if(isinf(ctrl->Id_ref_nonsat)){
			nan_cnt++;
		}

		/*Saturate Output*/
		ctrl->Id_ref_sat = min(max(ctrl->Id_ref_nonsat, -ctrl->limit.Imax), ctrl->Id_nom);

		Idq_ref_output.Id_ref = ctrl->Id_ref_sat;

		/*Saturate Iq_ref*/
		ctrl->Iq_lim = sqrtf(powf(ctrl->limit.Imax, 2.0f) - powf(ctrl->Id_ref_sat, 2.0f));
		break;
	case INDUCTION:

		if(settings.mode == FOC)
		{
			ctrl->kfw_control = 1.0;
		}
		else if(settings.mode == DTC_SVM)
		{
			ctrl->kfw_control = unknowng;
		}

		ctrl->kfw = ctrl->kfw_control * mot_par.RR/(pow(mot_par.Lsig, 2.0) * ctrl->foc_out->Vpeak * max(ctrl->wbase, fabs(ctrl->foc_out->w1)));

		ctrl->Id_nom = Id_nom;

		/*Anti-windup value for integrator, via output clamping*/
		if(ctrl->Id_ref_nonsat > ctrl->Id_nom){
			ctrl->Id_ref_nonsat = ctrl->Id_nom;
		}
		else if(ctrl->Id_ref_nonsat < Id_min){
			ctrl->Id_ref_nonsat = Id_min;
		}

		if(ctrl->kfw > 1.0){
			ctrl->kfw = 1.0;
		}
		else if(ctrl->kfw < -1.0){
			ctrl->kfw = -1.0;
		}

		/*Integrate Voltage*/
		ctrl->v_mag = pow(fw_start_ma*ctrl->foc_out->Vpeak*settings.ma1max, 2.0) - pow(ctrl->Vd_nonsat, 2.0) - pow(ctrl->Vq_nonsat, 2.0);

		ctrl->Id_ref_nonsat =  ctrl->Id_ref_nonsat + ctrl->kfw * ctrl->Ts * ctrl->v_mag;

		if(isinf(ctrl->Id_ref_nonsat)){
			nan_cnt++;
		}

		/*Saturate Output*/
		if(invstatus.hw_status_type.critical_hw_status != HW_INVERTER_ENABLED)
		{
			ctrl->Id_ref_sat = 0;
			fw_en_flag = 0;
		}
		else if(!fw_en_flag)
		{
			if(ctrl->Id_ref_sat < ctrl->Id_nom)
			{
				ctrl->Id_ref_sat += ctrl->Id_nom * ctrl->Ts/1.0f; //0.2 -> 200ms rise time for initial id_ref at enabling
			}
			else
			{
				fw_en_flag = 1;
			}
		}
		else
		{
			ctrl->Id_ref_sat = min(max(ctrl->Id_ref_nonsat, Id_min), ctrl->Id_nom);
		}

		Idq_ref_output.Id_ref = ctrl->Id_ref_sat;

		Iq_ref = mot_par.ksi * ctrl->Id_ref_sat;

		if(lim.Imax > ctrl->Id_ref_sat) Iq_max = sqrtf(powf(lim.Imax, 2.0f) - powf(ctrl->Id_ref_sat, 2.0f));
		else Iq_max = 0;
		/*Saturate Iq_ref*/
		ctrl->Iq_lim = min(Iq_max, Iq_ref);
		break;
	}

	if(Iq_ref_fw > ctrl->Iq_lim){
		Iq_ref_fw = ctrl->Iq_lim;
	}
	else if(Iq_ref_fw < -ctrl->Iq_lim){
		Iq_ref_fw = -ctrl->Iq_lim;
	}

	Idq_ref_output.Iq_ref = Iq_ref_fw;

	return Idq_ref_output;
}

/* Cutoff frequency for LPF on dψ/dθ */
#define DPSI_LPF_FC_HZ  12000.f

static float lpf_dpsi_d = 0.f;
static float lpf_dpsi_q = 0.f;
static float prv_phi_use = 0.f;

/* Wrap an angle into (-π, π] */
static inline float wrap_angle_f(float a) {
    a = fmodf(a, M_TWOPI);
    if (a >  (float)M_PI) a -= M_TWOPI;
    if (a <= -(float)M_PI) a += M_TWOPI;
    return a;
}

static inline void compute_dpsi_dtheta(float phi_use, float Ts)
{
    /* Actual angle step this sample, wrapped to (-π, π] */
    float dtheta = wrap_angle_f(phi_use - prv_phi_use);

    /* Guard: derivative not meaningful at standstill */
    if (fabsf(dtheta) < 1e-6f) {
        /* Hold last filtered value — do not update */
        prv_phi_use = phi_use;
        return;
    }

    /* LUT indices bracketing the actual angle displacement */
    float base    = phi_use * DELTA_LUT_ANGLE_COUNT / M_TWOPI;
    float steps_f = dtheta  * DELTA_LUT_ANGLE_COUNT / M_TWOPI;

    uint16_t phi_next = (uint16_t)roundf(base + steps_f + DELTA_LUT_ANGLE_COUNT)
                        % DELTA_LUT_ANGLE_COUNT;
    uint16_t phi_prev = (uint16_t)roundf(base - steps_f + DELTA_LUT_ANGLE_COUNT)
                        % DELTA_LUT_ANGLE_COUNT;

    /* Central difference */
    float raw_d = (delta_psi_d_lut[phi_next] - delta_psi_d_lut[phi_prev]) / (2.f * fabsf(dtheta));
    float raw_q = (delta_psi_q_lut[phi_next] - delta_psi_q_lut[phi_prev]) / (2.f * fabsf(dtheta));

    /* First-order IIR low-pass: alpha = Ts / (Ts + 1/(2π·fc)) */
    float alpha = Ts / (Ts + 1.f / (M_TWOPI * DPSI_LPF_FC_HZ));

    lpf_dpsi_d += alpha * (raw_d - lpf_dpsi_d);
    lpf_dpsi_q += alpha * (raw_q - lpf_dpsi_q);

    prv_phi_use = phi_use;
}

uint16_t lut_idx_err;
float k_m = 1.f;
float comp_adv = 1.f;
float prv_psi_d, prv_psi_q;
float phi_use;

float dpsi_dth_d, dpsi_dth_q;
void CC_Controller_Update(ctrl_type_t *ctrl)
{
	Motor_LUT_Lookup(foc_out.Id, foc_out.Iq, &ctrl->Ld, &ctrl->Lq, &mot_par.psi_pm);

	ctrl->Kp_d = ctrl->ac * ctrl->Ld;
	ctrl->Ki_d = ctrl->ac*ctrl->ac * ctrl->Ld;
	ctrl->Ra_d = ctrl->ac * ctrl->Ld - mot_par.Rs;
	ctrl->Kp_q = ctrl->ac * ctrl->Lq;
	ctrl->Ki_q = ctrl->ac*ctrl->ac * ctrl->Lq;
	ctrl->Ra_q = ctrl->ac * ctrl->Lq - mot_par.Rs;

    /*
    * Error signal
    */
    ctrl->error_d = ctrl->foc_out->Id_ref - ctrl->foc_out->Id;
    ctrl->error_q = ctrl->foc_out->Iq_ref - ctrl->foc_out->Iq;
    /*
    * Proportional
    */
    float proportional_d = ctrl->Kp_d * ctrl->error_d;
    float proportional_q = ctrl->Kp_q * ctrl->error_q;

    /*
    * Integral
    */
    ctrl->integral_error_d = (ctrl->antiw_d / (ctrl->Kp_d)) + ctrl->error_d;
    ctrl->integral_error_q = (ctrl->antiw_q / (ctrl->Kp_q)) + ctrl->error_q;

    ctrl->integrator_d = ctrl->integrator_d + 0.5f * ctrl->Ki_d * ctrl->Ts * (ctrl->integral_error_d + ctrl->prevError_d);
    ctrl->integrator_q = ctrl->integrator_q + 0.5f * ctrl->Ki_q * ctrl->Ts * (ctrl->integral_error_q + ctrl->prevError_q);

    ctrl->active_rd = ctrl->Ra_d * ctrl->foc_out->Id;
    ctrl->active_rq = ctrl->Ra_q * ctrl->foc_out->Iq;

    /*
    * Compute output
    */
    phi_use = fmodf(foc_out.phi_in + comp_adv * foc_out.wr * ctrl->Ts, M_TWOPI);
    uint16_t phi_u16 = (uint16_t)roundf(phi_use * DELTA_LUT_ANGLE_COUNT / M_TWOPI);
    if (phi_u16 >= DELTA_LUT_ANGLE_COUNT)
    {
        phi_u16 = DELTA_LUT_ANGLE_COUNT - 1;
        lut_idx_err = phi_u16;
    }

    float Is = sqrtf(foc_out.Id_ref * foc_out.Id_ref + foc_out.Iq_ref * foc_out.Iq_ref);
    float k = (Is - MOTOR_SAT_START_CURR) / (LUT_CURR - MOTOR_SAT_START_CURR);
    if (k < 0) k = 0;

//    ctrl->Ld = mot_par.Ld;
//    ctrl->Lq = mot_par.Lq;

    ctrl->dec_d =  foc_out.wr_control * ctrl->Lq * foc_out.Iq;  /* decoupling */
    ctrl->dec_q =  foc_out.wr_control * ctrl->Ld * foc_out.Id;

    compute_dpsi_dtheta(phi_use, ctrl->Ts);
    dpsi_dth_d = k*lpf_dpsi_d;
    dpsi_dth_q = k*lpf_dpsi_q;

    foc_out.psi_d = mot_par.psi_pm + k_m * k * delta_psi_d_lut[phi_u16];
    foc_out.psi_q = k_m * k * delta_psi_q_lut[phi_u16];

    ctrl->Ed = foc_out.wr_control * foc_out.psi_q - foc_out.wr_control * dpsi_dth_d;
    ctrl->Eq = foc_out.wr_control * foc_out.psi_d + foc_out.wr_control * dpsi_dth_q;

    ctrl->Vd_nonsat = proportional_d + ctrl->integrator_d - ctrl->dec_d + ctrl->active_rd + ctrl->Ed;
    ctrl->Vq_nonsat = proportional_q + ctrl->integrator_q - ctrl->dec_q - ctrl->active_rq + ctrl->Eq;

    ctrl->prevError_d = ctrl->integral_error_d;
    ctrl->prevError_q = ctrl->integral_error_q;
}

void CurrentControl()
{
	CC_Controller_Update(&ctrl);
//	CC_Controller_Update(&ctrl_6th);

    voltage_sat(&ctrl, &ctrl_6th);

}

float vmetro;
float Vnom;


void voltage_sat(ctrl_type_t *ctrl, ctrl_type_t *ctrl_6th)
{
	float Vd = ctrl->Vd_nonsat;// / sett_control.D_coeff;
	float Vq = ctrl->Vq_nonsat;// / sett_control.D_coeff;

	float Vd_6th = ctrl_6th->Vd_nonsat;
	float Vq_6th = ctrl_6th->Vq_nonsat;

	float Vd_total = Vd + Vd_6th;
	float Vq_total = Vq + Vq_6th;

	/* Return controller output */
    ctrl->Vtot = sqrt(Vd_total*Vd_total + Vq_total*Vq_total);

    /*Saturation for star connection should 1/sqrt(3) lower than delta connection sat*/
    /*3rd harmonic will be injected later, so output can be MA1MAX larger*/
    ctrl->foc_out->Vpeak = ctrl->foc_out->Vdc/sett_control.Y_coeff;

    Vnom = ctrl->foc_out->Vpeak;
    ctrl->Vmax = max(ctrl->Vtot, Vnom);

    ctrl->Vd_sat = Vd*Vnom/ctrl->Vmax;
    ctrl->Vq_sat = Vq*Vnom/ctrl->Vmax;
    ctrl_6th->Vd_sat = Vd_6th*Vnom/ctrl->Vmax;
    ctrl_6th->Vq_sat = Vq_6th*Vnom/ctrl->Vmax;

    /*If gate drivers are disabled, set output manually to zero to avoid integrator build-up*/
	if(invstatus.hw_status_type.critical_hw_status != HW_INVERTER_ENABLED){
		ctrl->Vd_nonsat = 0;
		ctrl->Vq_nonsat = 0;
		ctrl->Vd_sat = 0;
		ctrl->Vq_sat = 0;
		ctrl->integrator_d = 0;
		ctrl->integrator_q = 0;
		ctrl->antiw_d = 0;
		ctrl->antiw_q = 0;

		ctrl_6th->Vd_nonsat = 0;
		ctrl_6th->Vq_nonsat = 0;
		ctrl_6th->Vd_sat = 0;
		ctrl_6th->Vq_sat = 0;
		ctrl_6th->integrator_d = 0;
		ctrl_6th->integrator_q = 0;
		ctrl_6th->antiw_d = 0;
		ctrl_6th->antiw_q = 0;

	}

    /* Scale outputs in per unit for correct timer arr conversion */
	foc_out.Vd = ctrl->Vd_sat * settings.ma1max/ ctrl->foc_out->Vpeak;
	foc_out.Vq = ctrl->Vq_sat * settings.ma1max/ ctrl->foc_out->Vpeak;
	foc_out.Vd_6th = ctrl_6th->Vd_sat * settings.ma1max/ ctrl->foc_out->Vpeak;
	foc_out.Vq_6th = ctrl_6th->Vq_sat * settings.ma1max/ ctrl->foc_out->Vpeak;

	ctrl->antiw_d = ctrl->Vd_sat  - ctrl->Vd_nonsat;
	ctrl->antiw_q = ctrl->Vq_sat  - ctrl->Vq_nonsat;

}

float VoltageController(ctrl_type_t *ctrl, double Vmetro, double rise_time, double fall_time)
{

	if(ctrl->Vdc_virtual_ramped <= (Vmetro + Vdc_vitual_offset)){
		ctrl->Vdc_virtual_ramped += ctrl->Ts/(rise_time);
	}

	else if(ctrl->Vdc_virtual_ramped > (Vmetro + Vdc_vitual_offset)){
		ctrl->Vdc_virtual_ramped -= ctrl->Ts/(fall_time);
	}

	if(ctrl->Vdc_virtual_ramped > 1){
		ctrl->Vdc_virtual_ramped = 1;
	}

	return ctrl->Vdc_virtual_ramped;
}

uint8_t flag3;
static inline void calc_lamda_s(ctrl_type_t *ctrl)
{
	mot_par.w_base = mot_par.nom_rpm * mot_par.np*2.0f*M_PI/60.0f;
	ctrl->w_delta =  0.1*mot_par.w_base;
	/*calc lamda_s*/
	ctrl->sign_wr = (ctrl->foc_out->wr_control >= 0) ? 1 : -1;
	if(fabsf(ctrl->foc_out->wr_control) > ctrl->w_delta)
	{
		ctrl->lamda_s = ctrl->sign_wr * ctrl->lamda;
		flag3 = 1;
	}
	else
	{
		ctrl->lamda_s = ctrl->foc_out->wr_control * ctrl->lamda / ctrl->w_delta;
		flag3 = 2;
	}
}
float fval1,fval2,fval3;
uint8_t ednan, w1nan;

static inline void w1_from_BEMF_mcm(ctrl_type_t *ctrl)
{
	/*calc flux*/
	ctrl->dpsi = (ctrl->foc_out->Id_ref * mot_par.LM - ctrl->foc_out->psi_d) * mot_par.RR / mot_par.LM;

	ctrl->foc_out->psi_d += ctrl->Ts * ctrl->dpsi;

	if(ctrl->foc_out->psi_d > 1e-5)
	{
		fval1 = ctrl->foc_out->Iq_ref * mot_par.RR;
		fval2 = ctrl->Ed * ctrl->lamda_s;
		fval3 = ctrl->foc_out->psi_d;
		ctrl->phase_error = ((fval1 - (fval2)) / fval3);
	}

	if(invstatus.hw_status_type.critical_hw_status != HW_INVERTER_ENABLED)
	{
		ctrl->phase_error = 0;
		ctrl->foc_out->psi_d = 0;
	}
	if(isnan(ctrl->Ed) || isinf(ctrl->Ed) || fabs(ctrl->Ed) > 500.0)
	{
		ednan++;
	}
	if(isnan(ctrl->foc_out->w1) || isinf(ctrl->foc_out->w1))
	{
		w1nan++;
	}

	ctrl->foc_out->w1_no_lpf = ctrl->foc_out->wr_control + ctrl->phase_error;
	/*lpf filter for w1*/
	ctrl->foc_out->w1 += ctrl->Ts * ctrl->al_mcm * (ctrl->foc_out->w1_no_lpf - ctrl->foc_out->w1);

	/*intgrate w1 to get theta*/
	ctrl->theta_est += ctrl->Ts * ctrl->foc_out->w1;

	ctrl->theta_est  = fmod(ctrl->theta_est, 2*M_PI);
}

static inline void w1_from_BEMF_scvm(ctrl_type_t *ctrl)
{
	/*calc flux*/
	ctrl->dpsi = (ctrl->foc_out->Id_ref * mot_par.LM - ctrl->foc_out->psi_d) * mot_par.RR / mot_par.LM;

	ctrl->foc_out->psi_d += ctrl->Ts * ctrl->dpsi;

	if(ctrl->foc_out->psi_d > 1e-5)
	{
		fval1 = ctrl->Eq;
		fval2 = ctrl->Ed * ctrl->lamda_s;
		fval3 = ctrl->foc_out->psi_d;
		ctrl->phase_error = ((fval1 - (fval2)) / fval3);
	}

	if(invstatus.hw_status_type.critical_hw_status != HW_INVERTER_ENABLED)
	{
		ctrl->phase_error = 0;
		ctrl->foc_out->psi_d = 0;
	}

	/*lpf filter for w1*/
	ctrl->foc_out->w1 += ctrl->Ts * ctrl->al_scvm * (ctrl->phase_error - ctrl->foc_out->w1);

	/*intgrate w1 to get theta*/
	ctrl->theta_est += ctrl->Ts * ctrl->foc_out->w1;

	ctrl->theta_est  = fmod(ctrl->theta_est, 2*M_PI);
}

float Va_fb, Vb_fb, Vd_fb, Vq_fb, Vd_fb_ph, Vq_fb_ph;
void MCM(ctrl_type_t *ctrl)
{
//	dtc.V1_fb = foc_out.Vdc*((float)TIM1->CCR1 - ((float)(TIM1_Ticks-1)/2.0f))/(float)TIM1_Ticks;
//	dtc.V2_fb = foc_out.Vdc*((float)TIM1->CCR2 - ((float)(TIM1_Ticks-1)/2.0f))/(float)TIM1_Ticks;
//	dtc.V3_fb = foc_out.Vdc*((float)TIM1->CCR3 - ((float)(TIM1_Ticks-1)/2.0f))/(float)TIM1_Ticks;
//
//	CLARKEF(dtc.V1_fb, dtc.V2_fb, dtc.V3_fb, &Va_fb, &Vb_fb);
//	PARKF(foc_out.phi, Va_fb, Vb_fb, &Vd_fb, &Vq_fb);
//	Vd_fb_ph = Vd_fb/M_SQRT3;
//	Vq_fb_ph = Vq_fb/M_SQRT3;
	/*calc ed*/
	ctrl->Ed = (float)ctrl->Vd_sat - (float)mot_par.Rs * ctrl->foc_out->Id_ref + (float)mot_par.Lsig * ctrl->foc_out->w1 * ctrl->foc_out->Iq_ref;

	calc_lamda_s(ctrl);
//	ctrl->lamda_s = 0;

	w1_from_BEMF_mcm(ctrl);
}

void MSCVM(ctrl_type_t *ctrl)
{
	ctrl->Ed = ctrl->Vd_sat - mot_par.Rs * ctrl->foc_out->Id_ref + mot_par.Lsig * ctrl->foc_out->w1 * ctrl->foc_out->Iq_ref;
	ctrl->Eq = ctrl->Vq_sat - mot_par.Rs * ctrl->foc_out->Iq_ref - mot_par.Lsig * ctrl->foc_out->w1 * ctrl->foc_out->Id_ref;

	ctrl->gamma_scvm = ctrl->lamda*mot_par.RR/(ctrl->w_delta*mot_par.Lm);

	calc_lamda_s(ctrl);

	w1_from_BEMF_scvm(ctrl);

	if(foc_out.psi_d > mot_par.psi_min/1.1f)ctrl->foc_out->wr_est_nolp = ctrl->foc_out->w1 - ctrl->foc_out->Iq_ref * mot_par.RR / foc_out.psi_d;
	else ctrl->foc_out->wr_est_nolp = 0;

	ctrl->foc_out->wr_est += ctrl->Ts * ctrl->al_scvm * (ctrl->foc_out->wr_est_nolp - ctrl->foc_out->wr_est);
}

// Binary search function
int f32_binarySearch(float arr[], int left, int right, float target) {
    while (left <= right) {
        int mid = left + (right - left) / 2;

        // Check if target is present at mid
        if (arr[mid-1] <= target && arr[mid+1] >= target){
        	if(arr[mid-1] <= target && arr[mid] >= target)
        		return mid-1;
        	else{
        		return mid;
        	}
        }
        // If target is greater, ignore left half
        if (arr[mid] < target)
            left = mid + 1;
        // If target is smaller, ignore right half
        else
            right = mid - 1;
    }

    // If we reach here, then the element was not present
    return -1;
}

double max(double num1, double num2){
	if(num1 >= num2)
		return num1;
	else
		return num2;
}
double min(double num1, double num2){
	if(num1 <= num2)
		return num1;
	else
		return num2;
}

/*
 * read_sensor.c
 *
 *  Created on: Feb 19, 2026
 *      Author: alex
 */
#include "read_sensor.h"

uint8_t encoder_sample_flag;

sensor_t sensor;

float ph_advancing_coeff_out = 1.5;

double Calculate_Velocity(sensor_t *sens);

uint8_t encoder_sample_div = 1;

uint16_t angle_counter;
uint8_t resolver_learn_start = 0;

uint16_t offset_buf[OFFSET_BUF_SIZE];
uint32_t Id_settle_tick, Id_settle_time;

uint8_t start_aquisition = 0;

uint8_t rotation;

double weight1, weight2;

int8_t angle_step;

uint8_t cal_run_cnt;

uint16_t single_offset;
static int32_t  offset_sum = 0;

pll_t pll;

uint8_t resolver_np;

void read_encoder_init()
{
	*(sensor.Ts) = (float)encoder_sample_div * *(foc_out.Ts);
	sensor.tau = 0.5e-3;

	pll.f_pll = 100.0f;
	pll.ap = 2*M_PI*pll.f_pll;
	pll.zeta = 1.0f;
	pll.Kp = 2.0f*pll.zeta*pll.ap;
	pll.Ki = pll.ap*pll.ap;
	pll.Ts = *foc_out.Ts*settings.encoder_sample_div;

	if(settings.sensor == resolver) resolver_np = settings.resolver_np;
	else resolver_np = 1;
}

static inline float wrap_pm_pi(float x)
{
    x = fmodf(x + (float)M_PI, M_TWOPI);
    if (x < 0.0f) x += M_TWOPI;
    return x - (float)M_PI;
}

float position_pll(float theta_e)
{
	float out = pll.theta;

	float d = wrap_pm_pi(theta_e - pll.theta);
	pll.err = sinf(d);

	pll.integr += pll.Ts*pll.Ki*pll.err;

	pll.wr = pll.integr + pll.Kp*pll.err;

	pll.theta += pll.Ts*pll.wr;

	pll.theta = fmodf(pll.theta, M_TWOPI);
	if (pll.theta < 0.0f) pll.theta += M_TWOPI;

//	float out = pll.theta;

	return out;
}

float theta_kl;
float w_kl;
float a_kl = 0.04f, b_kl = 0.0016f;

float position_kalman(float theta_e)
{
	float out = theta_kl;

	float err = sinf(theta_e-theta_kl);

	theta_kl += err*a_kl+w_kl*pll.Ts;

	theta_kl = fmodf(theta_kl, M_TWOPI);

	w_kl += err*(b_kl/pll.Ts);

	return out;
}

static inline float wrap_pi(float x)
{
    while (x >  M_PI) x -= 2.0f * M_PI;
    while (x < -M_PI) x += 2.0f * M_PI;
    return x;
}

float blend_angle_fw(float theta_enc,
                     float theta_vm,
                     float wr,
                     float wr_noload)
{
    const float FW_GAIN = 1.8f;    // full FW weight at 1.8 * wr_noload (tune)
    float wr_abs = fabsf(wr);

    float wr_start = wr_noload;
    float wr_full  = FW_GAIN * wr_noload;

    // ---- Compute blending factor g ----
    float g;

    if (wr_abs <= wr_start)
        g = 0.0f;
    else if (wr_abs >= wr_full)
        g = 1.0f;
    else
    {
        g = (wr_abs - wr_start) / (wr_full - wr_start);
        // smoothstep
        g = g * g * (3.0f - 2.0f * g);
    }

    // ---- Compute wrapped angle difference ----
    float delta = wrap_pi(theta_vm - theta_enc);

    // ---- Blend ----
    float theta_foc = theta_enc + g * delta;

    return wrap_pi(theta_foc);
}

float theta_e_temp;
float omega_rr;
uint8_t use_pll = 1;
EnDat_Status_t endst;
float theta_enc;
Errors_t read_encoder()
{
	switch(settings.sensor)
	{
	case none:
		break;
	case inc_encoder:
		foc_out.wr = mot_par.np * read_inc_encoder(&inc_enc);

		if(settings.sensored_control) foc_out.wr_control = foc_out.wr;
		else foc_out.wr_control = foc_out.wr_est;

		break;
	default:
		encoder_sample_flag++;
		if(encoder_sample_flag >= settings.encoder_sample_div)
		{
			encoder_sample_flag = 0;
			if(settings.sensor == abs_encoder)
			{
				EnDat_Status_t endat_status = EnDat_Read(&endat);
				endst = endat_status;
				if(endat_status != ENDAT_OK)
					return ENCODER_READ_ERROR;
				sensor.position_num_prev = sensor.position_num;

				if(settings.encoder_max_value > 0xffff)
					sensor.position_num = (float)endat.position_num * (float)OFFSET_BUF_SIZE/(float)settings.encoder_max_value;
				else
					sensor.position_num = ((uint16_t)(endat.position_num*roundf(65536.0f/(float)settings.encoder_max_value)))%OFFSET_BUF_SIZE;

				uint32_t offset_cal_val = settings.use_single_encoder_offset ? single_offset : offset_buf[sensor.position_num % OFFSET_BUF_SIZE];

				sensor.position_num_cal = (sensor.position_num%OFFSET_BUF_SIZE + offset_cal_val)%OFFSET_BUF_SIZE;

				sensor.velocity_previous = sensor.velocity;
				sensor.velocity = Calculate_Velocity(&sensor);
			}
			else if(settings.sensor == resolver)
			{
				AD2S_Status_t st = AD2S_Read(&ad2s, POSITION_OUTPUT);
				if(st != AD2S_OK) return RESOLVER_READ_ERROR;
				st = AD2S_Read(&ad2s, VELOCITY_OUTPUT);
				if(st != AD2S_OK) return RESOLVER_READ_ERROR;
				sensor.position_num = ad2s.position_u16*powf(2.f, 16/settings.resolver_resolution);

				uint32_t offset_cal_val = settings.use_single_encoder_offset ? single_offset : offset_buf[sensor.position_num % OFFSET_BUF_SIZE];
				sensor.position_num_cal = (sensor.position_num%OFFSET_BUF_SIZE + offset_cal_val)%OFFSET_BUF_SIZE;

				sensor.velocity = ad2s.velocity/(float)settings.resolver_np;
			}

			float theta_e = (float)sensor.position_num_cal * mot_par.np * M_TWOPI/(OFFSET_BUF_SIZE*resolver_np);
			if(settings.mode == RESOLVER_CALIBRATION)
				theta_e = (float)sensor.position_num * mot_par.np * M_TWOPI/(OFFSET_BUF_SIZE*resolver_np);

			theta_enc = fmodf(theta_e,M_TWOPI);

			float theta_pll = position_pll(theta_enc);
			foc_out.wr = pll.wr;
			float theta_kl = position_kalman(theta_enc);

			modified_DFO(&foc_out, &dtc);
			float dfo_phi = fmodf(dtc.psi_angle, M_TWOPI);

			if(use_pll == 1)
			{
				sensor.position = theta_pll;
				foc_out.wr = pll.wr;
			}
			else if(use_pll == 2)
			{
				sensor.position = theta_kl;
				foc_out.wr = w_kl;
			}
			else
			{
				sensor.position = theta_enc;
				foc_out.wr = sensor.velocity*mot_par.np;
			}

			float wr_noload = mot_par.nom_rpm*mot_par.np*M_TWOPI/60.f;
//			foc_out.phi = blend_angle_fw(sensor.position, dfo_phi, foc_out.wr, wr_noload);
			foc_out.phi = sensor.position;



			foc_out.wr_control = foc_out.wr;
			foc_out.motor_rpm_actual = foc_out.wr*60.0f/(2.0f*M_PI*mot_par.np);
		}
		else
		{
			foc_out.phi = sensor.position*mot_par.np + foc_out.wr* *foc_out.Ts;
		}
		break;
	}

	foc_out.wm = foc_out.wr_control/mot_par.np;
	foc_out.motor_rpm = foc_out.wm*60.0f/(2.0f*M_PI);

	foc_out.phi_in = fmodf(foc_out.phi, M_TWOPI);// - *foc_out.Ts * foc_out.wr_control;
	/*advance angle according to firmware and sensor delays*/
	foc_out.phi_out = foc_out.phi + ph_advancing_coeff_out * *foc_out.Ts * foc_out.wr_control;

	return INVERTER_OK;
}

// Returns velocity in rad/s.
double Calculate_Velocity(sensor_t *sens)
{
    const int32_t MOD = (int32_t)OFFSET_BUF_SIZE;
    const int32_t HALF = MOD / 2;

    // --- unwrap: detect wrap using delta compared to half-range ---
    int32_t pos  = (int32_t)sens->position_num;
    int32_t ppos = (int32_t)sens->position_num_prev;
    int32_t delta = pos - ppos;

    // If delta is a big negative jump -> we wrapped forward (e.g. 16380 -> 10)
    if (delta < -HALF) {
        sens->rotation_flag++;
    }
    // If delta is a big positive jump -> we wrapped backward (e.g. 10 -> 16380)
    else if (delta > HALF) {
        sens->rotation_flag--;
    }

    // safety clamp like you had
    if (sens->rotation_flag > 200 || sens->rotation_flag < -200) {
        sens->rotation_flag = 0;
        sens->rotation_flag_zero = 1;
    }

    // unwrapped position in counts
    sens->position_for_diff = (int64_t)pos + (int64_t)sens->rotation_flag * (int64_t)MOD;

    // --- filtered derivative (Tustin / bilinear) ---
    // velocity_tmp is in counts/s here
    if (!sens->rotation_flag_zero) {
        const float* Ts = sens->Ts;
        const double tau = sens->tau;

        sens->velocity_tmp =
            ( 2.0 * ((double)(sens->position_for_diff - sens->prev_position_for_diff))
              + (2.0 * tau - *Ts) * sens->velocity_tmp )
            / (2.0 * tau + *Ts);
    }

    sens->rotation_flag_zero = 0;
    sens->prev_position_for_diff = sens->position_for_diff;
    sens->prev_position = sens->position;

    if (sens->init_cnt < 10000u) {
        sens->init_cnt++;
        sens->velocity_tmp = 0.0;
        return 0.0;
    }

    // convert counts/s -> rad/s
    const double counts_to_rad = M_TWOPI / (double)OFFSET_BUF_SIZE;
    return sens->velocity_tmp * counts_to_rad;
}

uint16_t prv_offs_idx, offs_idx;
uint16_t num_of_rotations;
uint16_t mod_ofs;
int32_t newv_s;
int32_t meas;
uint8_t step_tick;
Errors_t calibrate_resolver()
{
	Errors_t status = 0;

	control_mode_command = TORQUE_CONTROL;

	float Id_ref = 0;

	num_of_rotations = 2*ctrl.velocity_request;
	if(num_of_rotations < 2) num_of_rotations = 2;

//	if(invstatus.vcu_command == INVERTER_ENABLE)resolver_learn_start = 1;

	if(resolver_learn_start)
	{
		Id_settle_time = TIME_MS() - Id_settle_tick;
		save_offset_buf_flag = 0;
		Id_ref = ctrl.f32_trq_req;
		cal_run_cnt++;

		if(Id_settle_time >= 1000 && start_aquisition <=2 && foc_out.Id_ref >= 0.99*Id_ref)//align the d axis and wait for it to settle
		{
			Id_settle_tick = TIME_MS();
			start_aquisition++;
			memset(offset_buf, 0, OFFSET_BUF_SIZE*sizeof(uint16_t));
			offset_sum = 0;
			angle_counter = 0;
		}
		else if(cal_run_cnt>=1 && start_aquisition >=2){
			cal_run_cnt = 0;
			if(angle_counter == 0 && step_tick==4)
			{
				if(rotation < num_of_rotations/2)
					angle_step = 1;
				else if(rotation < num_of_rotations)//change rotation direction
					angle_step = -1;
				rotation++;
			}

			// Full uint16_t circle
			const int32_t N = 65536;
			const int32_t H = 32768;

			mod_ofs = 65536*resolver_np/mot_par.np;
			// raw measurement in [0..65535]
			meas = (int32_t)((int32_t)angle_counter - sensor.position_num);
//			int32_t mod = 65536/mot_par.np;
//			meas = meas%mod;

			uint16_t idx = (uint16_t)angle_counter;

			// previous visited neighbor (IMPORTANT)
			uint16_t nbr = (uint16_t)(idx - angle_step);

			if (!rotation) rotation = 1;

			// old values (stored domain 0..65535)
			int32_t oldv = (int32_t)offset_buf[idx];
			int32_t nbrv = (int32_t)offset_buf[nbr];

			// ------------------ unwrap meas using two checks ------------------

			// 1) Keep continuity vs neighbor
			int32_t d = meas - nbrv;
			if (d >  H) meas -= N;
			if (d < -H) meas += N;

			// 2) Keep continuity vs old value at same index
			d = meas - oldv;
			if (d >  H) meas -= N;
			if (d < -H) meas += N;

			// ------------------ running mean update (signed) ------------------
			int32_t step   = (meas - oldv) / (int32_t)rotation;
			newv_s = oldv + step;

//			if(newv_s < 0) newv_s = newv_s + mod_ofs;
//			newv_s = newv_s%mod_ofs;

			// wrap back to full uint16_t domain
			uint16_t newv = (uint16_t)(newv_s);

			offset_buf[idx] = newv;

			// ------------------ single average (linear over stored table) ----
			offset_sum += (int32_t)newv - (int32_t)oldv;
			single_offset = (uint16_t)((offset_sum + (N / 2)) / N);

			// advance
			if(step_tick >= 8)
			{
				step_tick = 0;
				angle_counter += angle_step;
			}
			step_tick++;

//			offset_buf[idx] = (offset_buf[idx] + (new_offset - offset_buf[idx]) / rotation)%OFFSET_BUF_SIZE;

			if(rotation >=num_of_rotations+1)
			{
				resolver_learn_start = 0;
			}
			Id_settle_tick = TIME_MS();
		}
	}
	else
	{
		if(start_aquisition >=2 && foc_out.Id_ref == 0)
		{
			start_aquisition = 0;
			invstatus.vcu_command = INVERTER_DISABLE;
			invstatus.forced_state = INVERTER_DISABLE;
			save_offset_buf_flag = 1;
		}
		Id_ref = 0;
		Id_settle_tick = TIME_MS();
	}

	Input_ramp(&ctrl, Id_ref, 5, &foc_out.Id_ref, *foc_out.Ts);
	foc_out.phi = (mot_par.np*M_TWOPI*(double)angle_counter)/(double)OFFSET_BUF_SIZE;
	foc_out.phi_in = foc_out.phi;
	foc_out.phi_out = foc_out.phi; //+ ph_advancing_coeff_out * *foc_out.Ts * foc_out.wr_control;
	status = FOC_Clarke_Park_transform(&foc_out);
	if(status != INVERTER_OK){
		return status;
	}

	CurrentControl();
	if(status != INVERTER_OK){
		return status;
	}
	foc_out.Vd = ctrl.Vdq.Vd;
	foc_out.Vq = ctrl.Vdq.Vq;

	status = ClarkeParkInverse(&foc_out);
	if(status != INVERTER_OK){
		return status;
	}
	status = SET_CCR_VALUES(foc_out.V1_out, foc_out.V2_out, foc_out.V3_out);
	if(status != INVERTER_OK){
		return status;
	}
	return status;
}

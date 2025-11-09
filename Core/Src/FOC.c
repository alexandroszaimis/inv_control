/*
 * FOC.c
 *
 */

#include "FOC.h"

Start start;

float ph_advancing_coeff_out = 2.5;

uint32_t dtin;

double *Vref;

uint8_t encoder_sample_flag;

Moving_avg Id_averagert;
Moving_avg Iq_averagert;

ma_pow2_u16_t ma1;
ma_pow2_u16_t ma2;
ma_pow2_u16_t ma3;

uint16_t mov_buf1[SAMPLE_NUM];
uint16_t mov_buf2[SAMPLE_NUM];
uint16_t mov_buf3[SAMPLE_NUM];

void cl_delay(uint32_t del)
{
    uint32_t start = CLK_CYCLES();
    while ((uint32_t)(CLK_CYCLES() - start) < del) {
        // wait
    }
}

// Initialize with an externally provided buffer of length N (N must be power of two)
static inline void ma_pow2_init(ma_pow2_u16_t *ma, uint16_t *buffer, uint32_t N);

// Push one new sample; returns the current average
static inline uint16_t ma_pow2_push(ma_pow2_u16_t *ma, uint16_t x);

void Inverter_FOC_Init(foc_type_t *foc)
{
	Id_averagert.sample_number = DQ_ARRAY_SIZE;
	Iq_averagert.sample_number = DQ_ARRAY_SIZE;

	/* Measured Current with ADC */
	foc->I1 = 0;
	foc->I2 = 0;
	foc->I3 = 0;
	foc->Io = 0;

	/* Clarke-Transform */
	foc->Ia = 0;
	foc->Ib = 0;

	/* Park-Transform */
	foc->Id = 0;
	foc->Iq = 0;
	foc->phi = 0;
	/* For Inverse Transforms */
	foc->Vd = 0;
	foc->Vq = 0;
	foc->Va = 0;
	foc->Vb = 0;
	foc->V1 = 0;
	foc->V2 = 0;
	foc->V3 = 0;
	foc->V1_out = TIM1_Ticks/2;
	foc->V2_out = TIM1_Ticks/2;
	foc->V3_out = TIM1_Ticks/2;
	foc->Vout[0] = 0;
	foc->Vout[1] = 0;

	foc->encoder_offset = 2.0658938884735107;

	foc->Ts = &ctrl.Ts;

	ma_pow2_init(&ma1, mov_buf1, SAMPLE_NUM);
	ma_pow2_init(&ma2, mov_buf2, SAMPLE_NUM);
	ma_pow2_init(&ma3, mov_buf3, SAMPLE_NUM);

	for(uint16_t i=0; i<SAMPLE_NUM; i++)
	{
		adc_offset1 = ma_pow2_push(&ma1, ADC1_FS/2.0) - (uint16_t)ADC1_FS/2;
		adc_offset2 = ma_pow2_push(&ma2, ADC1_FS/2.0) - (uint16_t)ADC1_FS/2;
		adc_offset3 = ma_pow2_push(&ma3, ADC1_FS/2.0) - (uint16_t)ADC1_FS/2;
	}
	ma1.filled = 0;
	ma2.filled = 0;
	ma3.filled = 0;
}

Errors_t FOC_Run()
{
	Errors_t status = 0;

	/* Update TIM1 for 3rdHSPWM, output CCR values for PWM duty cycle*/
	status = SET_CCR_VALUES(foc_out.V1_out, foc_out.V2_out, foc_out.V3_out);
	if(status != INVERTER_OK){
		return status;
	}

	/*Transform Current Sense from abc to dq for the controller*/
	status = FOC_Clarke_Park_transform(&foc_out);
	if(status != INVERTER_OK){
		return status;
	}

	/*Call complete motor controller according to simulink model*/
	status = foc_torque_control(&ctrl, control_mode_actual);
	if(status != INVERTER_OK){
		return status;
	}

	/* Called at the sampling frequency Fs */
	status = ClarkeParkInverse(&foc_out);
	if(status != INVERTER_OK){
		return status;
	}

	return status;
}

Errors_t read_encoder(foc_type_t *foc)
{
	switch(settings.sensor)
	{
	case abs_encoder:
		/* Save the time when the rotor angle was sampled 					*
		 * Place above the endat read to account for encoder internal delay */
		foc->t_angle = CLK_CYCLES();

		encoder_sample_flag = (!encoder_sample_flag) ? 1 : 0;

		if(encoder_sample_flag){
			/* Read motor angle from resolver sensor */
			EnDat_Status_t endat_status = EnDat_Read(&endat);
			if(endat_status != ENDAT_OK){
				return ENCODER_READ_ERROR;
			}
			/* Convert encoder angular velocity to motor's flux velocity*/
			foc->wr = -endat.velocity*mot_par.np;

			foc->flux_position = - endat.position*mot_par.np;
		}
		else{
			foc->flux_position = - endat.position*mot_par.np + foc->wr* *foc->Ts;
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

float vabc_mag, vabc_mag2;
/* Clarke-Park Transform for Current Control - Moving to dq-reference frame */
Errors_t FOC_Clarke_Park_transform(foc_type_t *foc)
{

	GET_IMAX(foc);

	foc->Io = (foc->I1 + foc->I2 + foc->I3)/3;

	/* Clarke-Transform */
	CLARKEF(foc->I1, foc->I2, foc->I3, &foc->Ia, &foc->Ib);

	/*Transform line current to phase current to feed the controller*/
	foc->Ia_ph = foc->Ia/sett_control.D_coeff;
	foc->Ib_ph = foc->Ib/sett_control.D_coeff;

	foc->phi_in = foc->phi;

	PARKF(foc->phi_in, foc->Ia_ph, foc->Ib_ph, &foc->Id, &foc->Iq);

	return INVERTER_OK;
}

int32_t valcap = 500;
/* Inverse Transforms that feed SPWM signals : Must run at the switching frequency 8kHz */
Errors_t ClarkeParkInverse(foc_type_t *foc)
{
	/*advance angle according to firmware and sensor delays*/
	foc->dt_out = ph_advancing_coeff_out* *foc_out.Ts;

	foc->dphi_out = (float)foc->dt_out * foc->wr_control;

	foc->phi_out = foc->phi + foc->dphi_out;
	/*-----------------------------------------------------*/

	foc->Vdq_total = sqrt(foc->Vd * foc->Vd + foc->Vq * foc->Vq);

	INVERSE_PARKF(foc->phi_out, &foc->Va, &foc->Vb, foc->Vd, foc->Vq);

	/*Inverse Clarke*/
	INVERSE_CLARKEF(&foc->V1, &foc->V2, &foc->V3, foc->Va, foc->Vb);

	switch(settings.zero_sequence){
	case THIRD_HARMONIC_INJECTION:
		/*Generate third harmonic sinewave*/
		foc->Vzs = settings.ma3 * foc->Vdq_total * sin(3.0*atan2(foc->Va, foc->Vb));
		break;
	case MIN_MAX_INJECTION:
		foc->Vzs = -0.5*(fmax(fmax(foc->V1, foc->V2), foc->V3) + fmin(fmin(foc->V1, foc->V2), foc->V3));
		break;
	case NONE:
		foc->Vzs = 0;
		break;
	}

	/*Inject output waveform with 3rd harmonic and increase fundamental by MA1*/
	foc->V1_inj = foc->V1 + foc->Vzs;
	foc->V2_inj = foc->V2 + foc->Vzs;
	foc->V3_inj = foc->V3 + foc->Vzs;

	/*Transition from volts to numerical for comparison with the carrier, htim1*/
	foc->V1_u16t = foc->V1_inj * 32768.0f + 32768;
	foc->V2_u16t = foc->V2_inj * 32768.0f + 32768;
	foc->V3_u16t = foc->V3_inj * 32768.0f + 32768;

	foc->V1_u16t = SATURATE(foc->V1_u16t, 0, 65535);
	foc->V2_u16t = SATURATE(foc->V2_u16t, 0, 65535);
	foc->V3_u16t = SATURATE(foc->V3_u16t, 0, 65535);

	/* Scale CCR outputs according to Timer1 ARR */
	foc->V1_out = ((float)foc->V1_u16t * (float)TIM1_Ticks - 2.0f)/65535.0f;
	foc->V2_out = ((float)foc->V2_u16t * (float)TIM1_Ticks - 2.0f)/65535.0f;
	foc->V3_out = ((float)foc->V3_u16t * (float)TIM1_Ticks - 2.0f)/65535.0f;

	return INVERTER_OK;
}

//	if(abs((int32_t)32768 - (int32_t)foc->V1_u16t) < valcap)
//	{
//		foc->V1_u16t = 32768;
//	}
//	if(abs((int32_t)32768 - (int32_t)foc->V2_u16t) < valcap)
//	{
//		foc->V2_u16t = 32768;
//	}
//	if(abs((int32_t)32768 - (int32_t)foc->V3_u16t) < valcap)
//	{
//		foc->V3_u16t = 32768;
//	}

float d_phi;
float w_ref;
float phi;

float vq_dumm;
float mul = 1;
Errors_t v_f_control(foc_type_t *foc)
{
	w_ref = ctrl.velocity_request * (float)mot_par.np *2.0*M_PI/60.0;
	d_phi = w_ref * *foc->Ts;
	phi += d_phi;

	phi = fmod(phi, 2*M_PI);

	foc->phi = phi;

	ctrl.Vd_nonsat = 0;
	ctrl.Vq_nonsat = mot_par.V_base*w_ref*60.0/(mul*M_TWOPI*mot_par.no_load_rpm*settings.np);
	CC_Output Vdq_output = voltage_sat(&ctrl);

	foc->Vd = Vdq_output.Vd;
	foc->Vq = Vdq_output.Vq;//v_f_ratio * (float)ctrl.velocity_request/VOLTAGE_NOM;

	ClarkeParkInverse(&foc_out);

	CLARKEF(foc->I1, foc->I2, foc->I3, &foc->Ia, &foc->Ib);

	foc->Ia_ph = foc->Ia/sett_control.D_coeff;
	foc->Ib_ph = foc->Ib/sett_control.D_coeff;

	PARKF(foc->phi, foc->Ia_ph, foc->Ib_ph, &foc->Id, &foc->Iq);

	/* Update TIM1 for 3rdHSPWM, output CCR values for PWM duty cycle*/
	Errors_t status = SET_CCR_VALUES(foc_out.V1_out, foc_out.V2_out, foc_out.V3_out);
	if(status != INVERTER_OK){
		return status;
	}

	return status;
}

float Vmag, Imag, Rs, Rs_av;

Moving_avg Rs_avg;
int32_t Rs_arr[1000];
void measure_Rs()// LOCK ROTOR
{
	Rs_avg.array = Rs_arr;
	Rs_avg.sample_number = 1000;

	Imag = sqrt(pow(foc_out.Ia_ph, 2.0) + pow(foc_out.Ib_ph, 2.0));

	Vmag = sqrt(pow(ctrl.Vd_sat, 2.0) + pow(ctrl.Vq_sat, 2.0));

	if(Imag > 0) Rs = Vmag/Imag;

	Rs_avg.value = Rs*10000.0;
	Rs_av = (float)Moving_Average(&Rs_avg)/10000.0;
}

uint16_t mov_av1;

int32_t I1_array[DQ_ARRAY_SIZE],I2_array[DQ_ARRAY_SIZE];
double I1ave,I2ave,I3ave,I1sum,I2sum,I3sum;

void adc_offset_calibration()
{
	mov_av1 = ma_pow2_push(&ma1, ADC1->JDR3);

	adc_offset1 = (mov_av1 - (uint16_t)(ADC1_FS)/2);
	adc_offset2 = ma_pow2_push(&ma2, ADC1->JDR2) - (uint16_t)(ADC1_FS)/2;
	adc_offset3 = ma_pow2_push(&ma3, ADC1->JDR1) - (uint16_t)(ADC1_FS)/2;

	Id_averagert.value = foc_out.adcval.value1;
	Iq_averagert.value = foc_out.adcval.value2;
	Id_averagert.array = I1_array;
	Iq_averagert.array = I2_array;

	I1ave = (float)Moving_Average(&Id_averagert);
	I2ave = (float)Moving_Average(&Iq_averagert);
}
// Initialize with an externally provided buffer of length N (N must be power of two)
static inline void ma_pow2_init(ma_pow2_u16_t *ma, uint16_t *buffer, uint32_t N)
{
    ma->N = N;
    ma->mask = N - 1u;
    ma->idx = 0;
    ma->sum = 0;
    ma->buf = buffer;
    ma->filled = 0;
    memset(ma->buf, 0, N * sizeof(uint16_t));
}

// Push one new sample; returns the current average
static inline uint16_t ma_pow2_push(ma_pow2_u16_t *ma, uint16_t x)
{
    uint16_t old = ma->buf[ma->idx];
    ma->buf[ma->idx] = x;
    ma->sum += (uint32_t)x - (uint32_t)old;

    ma->idx = (ma->idx + 1u) & ma->mask;

    if (ma->filled < ma->N) ma->filled++;
    // average = sum / N, but since N is power-of-two, use shift:
    // compute shift = log2(N)
    // For speed, precompute shift if you like; here we compute once per call cheaply by using __builtin_ctz
    uint32_t shift = __builtin_ctz(ma->N);
    uint32_t half  = (1u << shift) >> 1; // N/2 = 16384
    return (uint16_t)((ma->sum + half) >> shift);
}

int32_t Moving_Average(Moving_avg *mov_avg){

	int32_t output;
	if((mov_avg->first_loop_flag) == 0)
	{
		mov_avg->array[mov_avg->iterration_index] = mov_avg->value;
		mov_avg->mov += mov_avg->value;
		output  = mov_avg->mov / (mov_avg->iterration_index + 1);
		mov_avg->iterration_index++;
		if(mov_avg->iterration_index == mov_avg->sample_number)
		{
			mov_avg->first_loop_flag = 1;
			mov_avg->iterration_index = 0;
		}
		return output;
	}
	mov_avg->mov -= mov_avg->array[mov_avg->iterration_index];
	mov_avg->array[mov_avg->iterration_index] = mov_avg->value;
	mov_avg->mov += mov_avg->value;
	output  = roundf((float)mov_avg->mov / (float)mov_avg->sample_number);
	mov_avg->iterration_index++;
	if(mov_avg->iterration_index >= mov_avg->sample_number) mov_avg->iterration_index = 0;
	return output;
}

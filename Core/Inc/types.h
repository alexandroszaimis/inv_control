/*
 * types.h
 *
 *  Created on: Jul 29, 2025
 *      Author: alexa
 */

#ifndef INC_TYPES_H_
#define INC_TYPES_H_

#include "stm32h7xx_hal.h"
#include <arm_math.h>
#include "HardCoreDEF.h"

#define CLARKEF(s1, s2, s3, sa, sb)     \
    do {                                \
        *(sa) = (2.0f * (s1) - (s2) - (s3)) / 3.0f; \
        *(sb) = ((s2) - (s3)) / M_SQRT3;  \
    } while (0)

#define INVERSE_CLARKEF(s1, s2, s3, sa, sb)     \
    do {                                \
	*(s1) = sa;							\
	*(s2) = (- (sa) + M_SQRT3 * sb) / 2.0f; \
	*(s3) = (- (sa + M_SQRT3 * sb)) / 2.0f; \
    } while (0)

#define PARKF(phi, sa, sb, sd, sq) do { \
    float _sinphi = sinf(phi); \
    float _cosphi = cosf(phi); \
    *sd = (sa * _cosphi + sb * _sinphi); \
    *sq = (sb * _cosphi - sa * _sinphi); \
} while (0)

#define INVERSE_PARKF(phi, sa, sb, sd, sq) do { \
    float _sinphi = sinf(phi); \
    float _cosphi = cosf(phi); \
    *sa = (sd * _cosphi - sq * _sinphi); \
    *sb = (sq * _cosphi + sd * _sinphi); \
} while (0)

#define GET_IMAX(foc) do { \
    float _I1 = fabsf((foc)->I1); \
    float _I2 = fabsf((foc)->I2); \
    float _I3 = fabsf((foc)->I3); \
    if (_I1 > (foc)->I1max) (foc)->I1max = _I1; \
    if (_I2 > (foc)->I2max) (foc)->I2max = _I2; \
    if (_I3 > (foc)->I3max) (foc)->I3max = _I3; \
    float _imax = (foc)->I1max; \
    if ((foc)->I2max > _imax) _imax = (foc)->I2max; \
    if ((foc)->I3max > _imax) _imax = (foc)->I3max; \
    (foc)->Imax_actual = _imax; \
} while (0)

#define SENSOR_V_PER_AMP 0.012f
#define AMPLIFIER_GAIN	0.49809588661f

#define ADCVAL_TO_AMPERE(adcval) ( (( adcval - (ADC1_FS) / 2.0f ) * (*Vref) / (ADC1_FS)) / (SENSOR_V_PER_AMP * AMPLIFIER_GAIN) )

#define SET_CCR_VALUES(val1, val2, val3)                                  \
({                                                                        \
    Errors_t _ret;                                                        \
    if ((val1) > pwm_tim_handle->Instance->ARR || (val2) > pwm_tim_handle->Instance->ARR || (val3) > pwm_tim_handle->Instance->ARR)\
        _ret = PWM_OVERMODULATION;                                        \
    else {                                                                \
        TIM1->CCR1 = (val1);                                              \
        TIM1->CCR2 = (val2);                                              \
        TIM1->CCR3 = (val3);                                              \
        _ret = INVERTER_OK;                                               \
    }                                                                     \
    _ret;                                                                 \
})

#define SATURATE(x, lo, hi) ((x) < (lo) ? (lo) : ((x) > (hi) ? (hi) : (x)))

#define GET_TICKS(ts_var, tick_var, clk_func)       \
    do {                                               \
        uint32_t __now = (clk_func);                   \
        (ts_var)   = (uint32_t)(__now - (tick_var));   \
        (tick_var) = __now;                            \
    } while (0)

#define GPIO_WRITE(GPIOx, GPIO_Pin, PinState)           \
    do {                                                \
        if ((PinState) != GPIO_PIN_RESET) {             \
            (GPIOx)->BSRR = (GPIO_Pin);                 \
        } else {                                        \
            (GPIOx)->BSRR = (uint32_t)(GPIO_Pin) << 16U; \
        }                                               \
    } while(0)


typedef enum {
	FOC,
	V_F,
	RESOLVER_CALIBRATION,
	DTC_LUT,
	DTC_SVM
}general_mode_t;

enum {
	none,
	resolver,
	abs_encoder,
	inc_encoder
};

enum {
	CMD_SEND_DATA,
	CMD_STOP_DATA,
	CMD_SEND_SETTINGS,
	CMD_RECEIVE_SETTINGS,
	CMD_SAVE_TO_FLASH,
	CMD_RESET_DEFAULTS,
	CMD_OPERATE_INVERTER,
	CMD_DIAG_STATUS,
	CMD_TEMP_DATA,
	CMD_LOG_PAYLOAD,
	CMD_REQUEST_DATA
};

enum {
	NONE,
	THIRD_HARMONIC_INJECTION,
	MIN_MAX_INJECTION
};

typedef struct {

	/*common*/
	double J;
	double b;
	double max_rpm;
	double min_rpm;
	double nom_rpm;
	double no_load_rpm;
	double np;
	double Rs;
	double psi_nom;
	double psi_min;
	double V_base;
	double I_base;
	double w_base;

	/*pmsm*/
	double Ld;
	double Lq;
	double psi_pm;

	/*induction*/
	double RR;
	double LM;
	double LdminusLq;
	double Lsig;
	double Rr;
	double Lls;
	double Llr;
	double Lm;
	double Ls;
	double Lr;
	double Z_base;
	double beta;
	double ksi;
	double Id_nom;
	double Id_min;

} motor_parameters_t;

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

typedef enum
{
	/*Errors*/
	INVERTER_OK,

	OCD_FAULT,
	INVERTED_PHASE_POLARITY,
	HW_FAULT,

	OVERVOLTAGE,
	UNDERVOLTAGE,

	IGBT_OVERTEMP,
	MOTOR_OVERTEMP,

	ADC_ERROR,
	ADC_INIT_ERROR,

	SPI_ERROR,
	ENCODER_READ_ERROR,
	ENDAT_INIT_ERROR,
	RESOLVER_READ_ERROR,
	AD2S_INIT_ERROR,
	VELOCITY_EXCEEDS_MAXIMUM,
	PWM_OVERMODULATION,
	INVERSE_TRANSFORM_TIMEOUT,
	TIMER_INIT_ERROR,
	PWM_START_FAILURE,
	PWM_STOP_FAILURE,
	INVALID_CONTROL_MODE,
	CONFIGURATION_ERROR,
	WHILE1_TIMEOUT,

	CANRX_ERROR,
	CANTX_ERROR,
	COMMUNICATION_TIMEOUT_ERROR,

	SUPPLY_3V3_ERROR,
	SUPPLY_5V0_ERROR,
	SUPPLY_5V6_ERROR,
	SUPPLY_12V0_ERROR,
	VREF_ERROR,
	NO_LV_SUPPLY,
	MCU_OVERTEMP,

	MCU_DISABLE_IMPLAUSIBILITY,
	MCU_ENABLE_IMPLAUSIBILITY,
	GD_DISABLE_IMPLAUSIBILITY,

}Errors_t;

typedef enum
{
	/* Hardware Errors*/
	HW_INVERTER_ENABLED			= 0,
	HW_INVERTER_DISABLED		= 1,
	HW_OCD_A					= 1 << 1,
	HW_OCD_B					= 1 << 2,
	HW_OCD_C					= 1 << 3,
	HW_INV_ERROR				= 1 << 4,
	HW_OVERVOLTAGE				= 1 << 5,
	HW_FAULT_LATCHED			= 1 << 6,
	HW_MCU_DISABLE				= 1 << 7,
	HW_GD_FLT					= 1 << 8,
	HW_GD_RDY_ERROR				= 1 << 9,
	HW_SENSOR_A_DC				= 1 << 10,
	HW_SENSOR_B_DC				= 1 << 11,
	HW_SENSOR_C_DC				= 1 << 12,


}HW_Status_Critical_t;

typedef enum
{
	/* Hardware Auxiliarry Errors*/
	HW_TSAL_OVER60				= 1,
	HW_DISCHARGE_ENABLED		= 1 << 1,
	HW_USB_CONNECTED			= 1 << 2,
	HW_ST_LINK_CONNECTED		= 1 << 3

}HW_Status_aux_t;

typedef enum
{
	NO_ERRORS	        = 0,
	FATAL_ERROR	        = 1,
	CRITICAL_ERROR	    = 2,
	WARNING			    = 3,
	INITIALIZING	    = 4

}ErrorType_t;

typedef enum
{
	ERROR_RESET,
	FATAL_ERROR_EXISTING,
	CRITICAL_ERROR_EXISTING,
	WARNING_EXISTING

}LatchedError_t;

typedef enum
{
	INITIALIZATION   = 0,
	DONE			 = 1
}Start_t;

typedef enum
{
	/* Hardware Errors*/
	INVERTER_ENABLE      = 1,
	INVERTER_DISABLE     = 0

}Status_t;

typedef enum
{
	FAULT_MODE,
	SPEED_CONTROL,
	TORQUE_CONTROL

}mode_t;

typedef enum
{

	INACTIVE   = 0,
	ACTIVE	   = 1

}LimiterStatus_t;

#if (INVERTER == INVERTER_LEFT)

typedef enum
{
	CAN_MSG_VCU			   = 0x102,
	CAN_MSG_TELEMETRY	   = 0x182,
	CAN_MSG_OTHER_INVERTER = 0x55

}CanMessageID;

#else

typedef enum
{
	CAN_MSG_VCU			   = 0x103,
	CAN_MSG_TELEMETRY	   = 0x183,
	CAN_MSG_OTHER_INVERTER = 0x55

}CanMessageID;

#endif

typedef enum
{
	SYNC,
	ASYNC

}sampling_type_t;

typedef struct __attribute__((packed))
{
	uint8_t motor_type;
	uint8_t sensor;
	uint8_t motor_connection;
	sampling_type_t sampling_timing;
	general_mode_t mode;
	uint8_t sensored_control;
	uint16_t Fs_trq;
	uint16_t Fs_speed;
	uint16_t Fsw;
	uint8_t zero_sequence;

	float Imax_ph;
	float Inom_ph;
	float I_o_ph;
	float overload_interval;
	float overload_limiter;
	float t_drop;

	float motor_temp_derate_thres;
	float motor_temp_max_thres;
	float igbt_temp_derate_thres;
	float igbt_temp_max_thres;

	float v_base;
	float I_base;
	int32_t no_load_rpm;
	int32_t nom_rpm;
	int32_t max_rpm;
	int32_t min_rpm;
	float Rs;
	float Rr;
	float Lls;
	float Llr;
	float Lm;
	float Lsig;
	float psi_nom;
	float psi_min;
	float J;
	float b;
	float np;
	float Ld;
	float Lq;

	uint32_t max_trq_num;
	float cc_trise;
	float spdc_trise;
	float mcm_trise;
	float scvm_trise;
	float fw_trise;
	float foc_lamda;

	float current_ramp_time;
	float velocity_ramp_time;
	float spd_ref_offset;
	float low_rpm_thres;
	float min_freq;

	float max_power;
	float min_power;

	float voltage_trise;
	float voltage_tfall;

	float ocd_thres;
	float overvoltage_thres;
	float undervoltage_thres;

	uint32_t encoder_max_value;
	uint8_t use_single_encoder_offset;
	uint8_t encoder_sample_div;

	uint8_t resolver_resolution;
	uint8_t resolver_exc_freq;
	uint8_t resolver_np;

	float ma1max;
	float ma3;

	float mcu_max_temp;

	float dtclut_flux_hyst;
	float dtclut_trq_hyst;
	uint8_t dtclut_trq_hyst_prcnt;
	float dtclut_trq_hyst_max;
	float dtclut_trq_hyst_min;
	uint8_t dtclut_use_prcnt_trq_hyst;
	float dtcsvm_Kp_flux;
	float dtcsvm_Ki_flux;
	float dtcsvm_Kp_trq;
	float dtcsvm_Ki_trq;
	uint8_t dtcsvm_use_i_x_r;
	uint8_t dtcsvm_use_dec;
	float dtc_lamda;
	uint32_t wh1_timeout_thres;
	uint32_t warning_interval;
	uint32_t error_reset_interval;
	uint32_t startup_time;
	uint32_t mcu_reset_interval;

	uint32_t data_logger_ts_div;

	uint8_t log_channels;
	float log_scales[100];
	uint8_t log_slot[MAX_LOG_CHANNELS];
	uint32_t params_init_key;

}settings_t;

typedef struct
{
	sampling_type_t prv_sampling_timing;
	float Y_coeff;
	float D_coeff;

	uint8_t save_to_flash;
	uint8_t reset_flash;

}sett_control_t;

typedef struct
{
	HW_Status_Critical_t critical_hw_status;
	HW_Status_aux_t aux_hw_status;

}HW_Status_Types;

typedef struct {

	volatile uint32_t time;
	volatile uint32_t tick;
	volatile Start_t status;

}Start;

typedef struct {

	uint8_t first_loop_flag;
	uint16_t sample_number;
	int16_t iterration_index;
	int32_t *array;
	int32_t value;
	int32_t mov;

}Moving_avg;

typedef struct{

	uint32_t tick;
	uint32_t value1;
	uint32_t value2;
	uint32_t value3;

}InjectedADCval_t;

typedef struct {
	uint8_t wr_flag_mov;
	uint16_t wr_counter;
	int32_t wr_array[HZ_ARRAY_SIZE];
	int32_t motor_hz_32t;
	int64_t motor_hz_mov;
	int32_t hz_average_32t;

	/* Measured Current using current sensors with ADC buffering */
	float I1, I2, I3, Io;
	float I1max, I2max, I3max,Imax_actual;
	InjectedADCval_t adcval;
	uint32_t I1_offset,I2_offset,I3_offset;

	/* Clarke-Transform */
	float Ia, Ib;
	float Ia_ph, Ib_ph;

	/* Park-Transform */
	float Id_filt,Iq_filt;
	float Id, Iq;
	float Itot_ph;
	float Itot_line;
	int32_t Id_32t, Iq_32t;
	float Id_ref, Iq_ref;
	float Iq_ref_request;
	float fund_freq;
	float *Ts;
	float w1;
	float w2;
	float wr;
	float wm;
	int16_t motor_rpm;
	int16_t motor_rpm_actual;
	double encoder_offset;
	float phi;
	float phi_in;
	float phi_out;
	double cosphi, sinphi;
	double sinphi_in, cosphi_in;

	/* For Inverse Transforms */
	float Vout[2];
	float Vdq[2];
	double Vzs;
	double V1_inj, V2_inj, V3_inj;
	double Vd, Vq, Va, Vb, Va_filt, Vb_filt;
	double Vd_6th, Vq_6th, Va_6th, Vb_6th;
	int32_t V1_u16t, V2_u16t, V3_u16t;
	float Vdc;
	float Vdc_max;
	double Vpeak;
	double V1, V2, V3;
	uint32_t V1_out, V2_out, V3_out;

	volatile uint32_t t_adc;
	float t_prev;

	int32_t d_array[DQ_ARRAY_SIZE], q_array[DQ_ARRAY_SIZE];
	int64_t d_mov, q_mov;
	uint16_t d_counter, q_counter;
	uint8_t d_flag, q_flag;

	double Vdq_total;

	double psi_d;
	double psi_q;
	float w1_no_lpf;

	float wr_est;
	float wr_est_nolp;
	float wr_est_prv;
	int16_t motor_rpm_est;
	float wr_control;
	float w2max;

} foc_type_t;


typedef struct{

	float Id_ref;
	float Iq_ref;

} I_Output;

typedef struct{

	float I_max;
	float I_min;

} I_Lim;

typedef struct{

	double Vd;
	double Vq;

} CC_Output;

typedef struct Pwr_Lim
{
/*Power  Limiter Variables*/
	float Iq_ref_max;
	float Iq_ref_min;
	float max_trq;
	float min_trq;
	float trq_ref;
	float pwr_ref;
	float trq_actual;
	float pwr_actual;
	float psi_ref;
	float psi_actual;

}Pwr_Lim;

typedef struct
{
	int32_t Ts;
	int32_t tick;
	double time;
	double Tsf;
	double I_mag;
	float I_thres;
	float I2t;
	float I2t_max;
	float I2t_max_limited;
	float f_t;

}I2t;

typedef struct
{
	float igbt_temp_lim_Imax;
	float motor_temp_lim_Imax;
	float I2t_lim_Imax;
	I_Lim power_lim_Imax;
	float stallLim_Imax;
	float other_inv_motor_temp_Imax;
	float Imax;

}Limiters;

typedef struct
{
	float temp;
	float derate_threshold;
	float max_threshold;
	float distance;
	float diff;
	float temp_lim_trq;

}Temp_Limiter_Struct;

typedef struct
{
	float Imax;
	float Imin;
	int16_t max_velocity;
	int16_t min_velocity;

}Limiter_Set;

typedef struct
{
	LimiterStatus_t MotorTemp;
	LimiterStatus_t IGBTTemp;
	LimiterStatus_t StallLimiter;
	LimiterStatus_t I2tLimiter;
	LimiterStatus_t PowerLimiter;
	LimiterStatus_t SpeedLimiter;

}LimitersState_t;

typedef struct {

	float vcu_Imax;
	float vcu_Imin;
	int16_t vcu_max_velocity;
	int16_t vcu_min_velocity;
	int16_t num_max_trq;
	int16_t num_min_trq;
	float f32_max_trq;
	float f32_min_trq;
	Limiter_Set limit;
	/*ramp varibles*/
	float diff;
	int16_t num_trq_req_ramped;
	int8_t sign;
	float additional;
	int16_t velocity_request;
	int16_t velocity_req_ramped;
	float ramp_output;
	float request_calc;
	int16_t num_trq_req;
	float f32_trq_req;
	float f32_trq_req_ramped;

	CC_Output Vdq;

	uint8_t flag;

	/*Speed Controller Variables*/
	/*Gains*/
	float speed_t_rise;
	float kps;
	float kis;
	float ba;
	float as;

	int32_t w_ref;

	/*Proportional*/
	float spd_p;
	float spd_error;

	/*Integrator*/
	float i_spd_error;
	float i_spd;
	float spd_prevError;
	float spd_antiw;

	/*Active Reactance*/
	float active_b;

	/*Output*/
	float spd_iq_ref;
//	float I_peak;
	int8_t iq_ref_sign;
	float Iq_ref_nom;
	/*--------------------------*/

	/*Field Weakening Controller*/
	float fw_t_rise;
	double kfw;
	double kfw_control;
	float afw;
	double v_mag;
	float wbase;
	double Id_ref_nonsat;
	float antiw_dref;
	float Id_nom;
	float Id_ref_sat;
	float Iq_lim;
	I_Output Idq_ref;
	/*--------------------------*/

	/* Current Controller gains */
	float current_t_rise;
	float t_rise;
	float ac;
	float Kp_d;
	float Ki_d;
	float Ra_d;
	float dec_d;
	float active_rd;

	float Ld;
	float Lq;

	float Kp_q;
	float Ki_q;
	float Ra_q;
	float dec_q;
	float active_rq;
	float Ed;
	float Eq;

	float error_d;
	float error_q;

	/* Sample time (in seconds) */
	float Ts;
	float Ts_sp;

	/* Controller "memory" */
	float integrator_d;
	float integrator_q;
	float prevError_d;			/* Required for integrator */
	float prevError_q;

	float integrator_d_max;
	int32_t integrator_q_max;

	float antiw_d;
	float antiw_q;

	float integral_error_d;
	float integral_error_q;

	/* Controller output */
	double Vmax;
	double Vtot;
	double Vd_nonsat;
	double Vq_nonsat;
	double Vd_sat;
	double Vq_sat;
	float out_d;
	float out_q;

	foc_type_t 	*foc_out;

	float temp_limited_trq;

	float Imax_total;
	float Imin_total;
	/*---------------------------------*/

	/*Voltage Controller*/
	double Vdc_virtual_ramped;
	int8_t Vq_sign;
	/*------------------*/

	/*induction shit*/
	float lamda;
	float lamda_s;
	float gamma_scvm;
	float psi_nom;
	float w_delta;
	float dpsi;
	int8_t sign_wr;
	float phase_error;
	float theta_est_total;
	float theta_est;
	float al_mcm;
	float al_scvm;

	float current_slew_rate;
	/*--------------*/

} ctrl_type_t;

typedef struct IGBT_Temp
{
	/* IGBT Temperature Variables */
	uint16_t NTC_B;
	uint8_t TEMP_25;
	uint16_t RESISTANCE_25;
	uint16_t resistor;

	float iso_dcdc_vref;
	float ntc_voltage;
	float ntc_voltage_int;
	float ntc_resistance;
	float resistor_ratio;
	float log_resistor;
	float temp;
	float distance;
	float diff;

}IGBT_Temp;

typedef struct Motor_Temp
{
	/*Motor Temperature Variables*/
	uint16_t resistor; /*top and bottom resistors involved in the votlage divider with the ptc*/
	float ptc_voltage;
	int32_t ptc_voltage_int;
	int16_t ptc_resistance; /* the value of the ptc in the desired temperature*/
	float temp;

}Motor_Temp;

typedef struct Supply
{
	/* Supply Sense Variables */
	float supply_3V3;
	float supply_5V0;
	float supply_5V6;
	float supply_12V0;
	float supply_24V0;

	/* Voltage reference */
	float Reference;
	double vref;
	int32_t vrefint;

	/*Vdc sense*/
	float Vdc_adc_voltage;
	float Vdc;
	Errors_t dc_link_status;
	int32_t Vdc_adc;

	float mcu_temp;

	float ambient_temp;
	float ambient_temp_voltage;

	float ambient_humidity;
	float ambient_humidity_voltage;

}Supply;

typedef struct InvStatus
{
	/* Startup variables */
	uint16_t prev_startup_time, startup_time;
	uint8_t startup_ended;

	/* Temp variables*/
	IGBT_Temp *igbt_temp;
	Motor_Temp *motor_temp;

	/* Control status */
	Status_t actual_state;
	Status_t forced_state;
	Status_t vcu_command; //vcu enable/disable command
	uint8_t previous_state;

	foc_type_t 	*foc_out;

	/* Error Handling */
	Errors_t status;
	HW_Status_Types hw_status_type;

	/*can watchdog variables*/
	uint32_t last_msg_time;
	uint32_t last_msg;

	float pip;

}InvStatus;

typedef struct
{
	Errors_t sys_status;
	LatchedError_t latched_error;
	Errors_t last_error;
	ErrorType_t handler_status;

	uint8_t critical_error_flag;
	uint8_t warning_flag;
	uint8_t error_counter;
	uint32_t warning_occurred_tick;
	uint32_t warning_occurred_time;

	uint32_t no_errors_tick;
	uint32_t no_errors_time;

}Inv_Error_Handler;

typedef struct{

	SPI_HandleTypeDef   *SPI_Handle;

	uint8_t TxData[1], RxData[5];

	uint32_t time,tick,max_time;
	uint32_t time3, tick3;
	uint32_t position_num;
	uint32_t data;
	uint32_t data2;
	uint32_t data_all;
	uint16_t TIM15_Ticks;
	uint32_t fault;
	uint32_t start;
	uint32_t revolutions;

	HAL_StatusTypeDef rx_status;
	HAL_StatusTypeDef tx_status;

	uint16_t crc;

	uint8_t n;

	uint8_t while_counter;

	uint8_t calc_crc;
	uint16_t dphi_max;
	uint8_t startup_flag;
	uint8_t evaluation_error_cnt;

} EnDat;

typedef struct {
    uint32_t N;          // window length (power of two)
    uint32_t mask;       // N - 1
    uint32_t idx;        // circular index
    uint32_t sum;        // running sum (use uint64_t if you need >~ 4e9)
    uint32_t *buf;       // ring buffer (samples assumed 0..65535)
    uint32_t filled;
} ma_pow2_u32_t;

typedef struct
{
	float cc_time;
	float cc_ts;
	float sp_time;
	float sp_ts;

}interval_t;

extern settings_t settings;
extern sett_control_t sett_control;

extern EnDat endat;
extern IGBT_Temp  igbt_temp;
extern Motor_Temp motor_temp;
extern Supply     supply;
extern LimitersState_t limiter_status;
extern InvStatus  invstatus;
extern foc_type_t foc_out;
extern Inv_Error_Handler error_handler;
extern Pwr_Lim    pwrlim;
extern I2t i2t;
extern Limiters lim;
extern ctrl_type_t ctrl;
extern ctrl_type_t ctrl_6th;

extern mode_t control_mode_actual;
extern mode_t control_mode_command;
#endif /* INC_TYPES_H_ */

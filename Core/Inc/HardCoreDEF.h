/*
 * HardCoreDEF.h
 *
 *  Created on: Mar 15, 2024
 *      Author: alexa
 */

#ifndef INC_HARDCOREDEF_H_
#define INC_HARDCOREDEF_H_

#include <stdbool.h>
#include <string.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include "stm32h7xx_hal.h"

#define DELTA 0
#define WYE 1

#define PMSM 0
#define INDUCTION 1

#define DEF_MOTOR_TYPE          PMSM
#define DEF_SENSOR				abs_encoder
#define DEF_TIMING				0
#define DEF_MODE     			FOC
#define DEF_SENS_CONTROL        1
#define DEF_ZERO_SEQ            MIN_MAX_INJECTION
#define DEF_FS_TRQ				16				/*for SYNC sampling_type, fsw is fs_trq/2, for ASYNC it is defined in dtc init*/
#define DEF_FSW					8
#define DEF_FS_SPD			    4

#define DEF_MOT_CONNECTION		DELTA				/*sqrt(3), to transform Iline to Iph*/

#define DEF_I_MAX_PH       				20			/*Apeak, PHASE maximum requested current*/
#define DEF_I_NOM_PH					DEF_I_MAX_PH    /*Apeak, PHASE continuous current according to amk datasheet at nominal rpm*/
#define DEF_I_O_PH						DEF_I_MAX_PH    /*Apeak, PHASE continus current threshold at standstill*/
#define DEF_OVERLOAD_INTERVAL			1.24			/*s, maximum time for I_base, used for I2t protection*/
#define DEF_OVERLOAD_LIMITER			0.7 			/*Percentage of I2t_max that the limit of I2t begins */
#define DEF_T_DROP						1.8 			/*s, I2t limiter drop time*/

#define DEF_MOTOR_TEMP_DERATE_THRESHOLD 115				/*°C, temperature at which the inverter starts reducing motor current*/
#define DEF_MOTOR_TEMP_MAX_THRESHOLD	140				/*°C, temperature at which the inverter stops motor operation*/
#define DEF_IGBT_TEMP_DERATE_THRESHOLD	55.0f			/*Degrees Celcius, temperature at which torque derating begins, due to IGBT thermal limitation*/
#define DEF_IGBT_TEMP_MAX_THRESHOLD     80.0f       	/*Degrees Celcius, maximum IGBT temperature, at which the inverter_error_handler wil be called*/

/* ------------ Motor Parameters ------------ */
#define DEF_V_BASE						600
#define DEF_I_BASE						41
#define DEF_NO_LOAD_RPM					18600
#define DEF_NOM_RPM						12000
#define DEF_MAX_RPM						20000
#define DEF_MIN_RPM						-20000
#define DEF_Rs							0.2
#define DEF_Rr 							2.3
#define DEF_Lls							0.0208
#define DEF_Llr							0.0208
#define DEF_Lm							0.3354
#define DEF_Lsig						DEF_Lls+DEF_Llr
#define DEF_PSI_NOM						0.047
#define DEF_PSI_MIN						DEF_PSI_NOM/5.0
#define DEF_J							2.74e-4
#define DEF_B							0
#define DEF_NP							5

#define DEF_LD							500e-6;
#define DEF_LQ							500e-6;
/* ------------ Motor Parameters ------------ */

/* ------------ Controller Parameters ------------ */
/*Control Parameters*/
#define DEF_MAX_TRQ_NUM 				21000			/*numerical, maximum torque value form VCU*/
#define DEF_CC_TRISE					1e-3			/*s, current controller rise time. Also responsible for speed controller and fw controller rise time*/
#define DEF_SPDC_TRISE					20e-3			/*s, speed controller rise time. At least 10 times higher than current controller's rise time*/
#define DEF_MCM_TRISE					60e-3
#define DEF_SCVM_TRISE					60e-3
#define DEF_FW_TRISE					10*DEF_CC_TRISE
#define DEF_FOC_LAMDA					1.5
#define DEF_CURRENT_RAMP_TIME			1.0f 			/*ms, time for the ramp to reach the input when in CURRENT CONTROL MODE*/
#define DEF_VELOCITY_RAMP_TIME			10.0f			/*ms, time for the ramp to reach the input when in SPEED CONTROL MODE*/
#define DEF_SPEED_REF_OFFSET			50				/*rpm, offset of speed limiter reference*/
#define DEF_LOW_RPM_THRESHOLD       	3000			/*rpm, threshold below which inverter (re)enable is possible       *
 	 	 	 	 	 	 	 	 	 	 	 	 	     * enabling at high rpm results in current spike, till the current *
 	 	 	 	 	 	 	 	 	 	 	 	 	     * controllers integrator accumulates the correct value		   	   */
#define DEF_MIN_FREQUENCY				0				/*Hz, below this frequency max phase current is limited by the stallLimiter 	*
 	 	 	 	 	 	 	 	 	 	 	 	 	 * to avoid non uniform heating of phases, that wont be observed by the sensors	*/

#define DEF_MAX_POWER   				45.0f			/*kW, MAX/MIN Power limits*/
#define DEF_MIN_POWER   				-45.0f

//#define MAX_ANG_ACCELARATION		1000			/*rad/s^2, maximum rotor accelaration allowed*/
#define DEF_VOLTAGE_RISE_TIME			0.01				/*s, time to reach maximum voltage*/
#define DEF_VOLTAGE_FALL_TIME			0.01				/*s, time to drop from maximum voltage*/

/*Safety Parameters*/
#define DEF_OCD_THRESHOLD				50.0			/*Apeak, LINE current threshold for software overcurrent detection*/
#define DEF_OVERVOLTAGE_THRESHOLD   	200.0			/*Vdc, maximum allowed voltage before triggering critical error*/
#define DEF_UNDERVOLTAGE_THRESHOLD		50.0			/*Vdc, minimum allowed voltage before triggering non-critical error*/
#define DEF_WARNING_INTERVAL	    	5000			/*ms, max time before force disabling during a warning*/
#define DEF_ERROR_RESET_INTERVAL		5000			/*ms, time the system needs to be without any errors, in order to reset any latched errors*/
#define DEF_STARTUP_TIME				1000			/*ms, forced disabled time*/
#define DEF_MCU_TOTAL_RESET_INTERVAL	10000			/*ms, time after which the mcu resets in case of a fatal error*/


#define DEF_WHILE_TIMEOUT_THRESHOLD		20000			/*us, threshold for while(1) timeour error*/
#define DEF_MCU_MAX_TEMP				120				/*°C, max microcontroller temp*/

#define DEF_FLUX_HYST					0.01
#define DEF_TRQ_HYST					0.5
#define DEF_TRQ_HYST_PRCNT				10
#define DEF_TRQ_HYST_MAX				5
#define DEF_TRQ_HYST_MIN				0.1
#define DEF_USE_PRCNT_TRQ_HYST			1
#define DEF_DTC_KP_FLUX					2000
#define DEF_DTC_KI_FLUX					1000
#define DEF_DTC_KP_TRQ					20
#define DEF_DTC_KI_TRQ					5000
#define DEF_USE_I_TIMES_R				0
#define DEF_USE_DECOUPLING				0
#define DEF_DTC_LAMDA					0.3

#define DEF_DATA_LOGGER_TS_DIV			100
/* ------------ Controller Parameters ------------ */

/* ------------ PWM Parameters ------------ */
#define DEF_MA1MAX      				0.996*2.0/M_SQRT3 // Maximum modulation index for fundamental while injecting 3rd harmonic
#define DEF_MA3         				DEF_MA1MAX/6.0  // Modulation index for 3rd harmonic, MA3 = MA1MAX/6
/* ------------ PWM Parameters ------------ */

/* ------------ Timer Parameters ------------ */
#define TIM_CLK		    			275000000
#define TIM3_PSC					2750
#define TIM8_PSC					2750
#define CLK_CYCLES()				DWT->CYCCNT
#define TIME_US()					TIM24->CNT
#define TIME_MS()					uwTick
/* ------------ Timer Parameters ------------ */

/* ------------ ADC Parameters ------------ */
//#define SMPL_FRQ_ADC1				200000	 			/*Hz, sampling frequency of adc1*/
#define SMPL_FRQ_ADC2				1000				/*Hz, sampling frequency of adc2*/
#define SMPL_FRQ_ADC3				1000				/*Hz, sampling frequency of adc3*/
#define ADC_BUF_LEN2 				3					/*ADC2 Number of regular channels*/
#define ADC_BUF_LEN3 				9					/*ADC3 Number of regular channels*/
#define ADC2_SAMPLE_TIME			1000/SMPL_FRQ_ADC2	/*ms, adc sample time for various measurements*/
#define ADC3_SAMPLE_TIME			1000/SMPL_FRQ_ADC3	/*ms, adc sample time for various measurements*/
#define SAMPLE_NUM					1024
/* ------------ ADC Parameters ------------ */

/* ------------ Moving Average Parameters ------------ */
#define DQ_ARRAY_SIZE 				10
#define VREF_ARRAY_SIZE				1000
#define SUPPLY_ARRAY_SIZE			50
#define VDC_ARRAY_SIZE				10
#define HZ_ARRAY_SIZE 				40
#define IGBT_TEMP_ARRAY_SIZE    	40
#define MOTOR_TEMP_ARRAY_SIZE   	50
#define PTC_ARRAY_SIZE				17
/* ------------ Moving Average Parameters ------------ */

/*-------------Encoder Parameters----------------------*/
#define DEF_ENCODER_MAX_VALUE		   262144			/*Encoder 18 bits, giving this max value*/
#define DEF_USE_SINGLE_ENCODER_OFFSET  1
#define DEF_ENCODER_SAMPLE_DIV		   1

#define ENCODER_ERROR_TRIGGER		5				/*Errors from the evaluate data before entering error_handler*/
#define ENDAT_DATALENGTH			18				/*Number of bits of data*/
#define ENDAT_VERSION				0				/*0 for ENDAT 2.1*/
#define OFFSET_BUF_SIZE 			65536

#define DEF_RESOLVER_NP			1
#define DEF_RESOLVER_EXCITATION 10
#define DEF_RESOLVER_RESOLUTION 16

/*-------------Encoder Parameters----------------------*/
#define POSITIVE_RPM_ERROR_THRESHOLD 2000			/*rpm, Above the max set velocity + threshold -> VELOCITY EXCEEDS MAXIMUM error*/
#define NEGATIVE_RPM_ERROR_THRESHOLD 1000			/*rpm, Below the min set velocity + threshold -> VELOCITY EXCEEDS MAXIMUM error*/

#define MAX_LOG_CHANNELS 16
#endif /* INC_HARDCOREDEF_H_ */

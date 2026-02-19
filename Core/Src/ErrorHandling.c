/*
 * ErrorHandling.c
 *
 *  Created on: Apr 7, 2024
 *      Author: alexa
 */
#include "ErrorHandling.h"

uint8_t fatal_trig;
void DetermineErrorType(Errors_t status)
{
	/* First check if initialization is complete 		  *
	 * After it is complete then start checking for errors*/
	if(start.status == INITIALIZATION){
		error_handler.handler_status = INITIALIZING;
		error_handler.last_error = INVERTER_OK;
	}
	else if(start.status == DONE){
	/* Initialization is completed, in case of error *
	* first check for critical errors 				 */
		if(status == ADC_ERROR
				|| status == ADC_INIT_ERROR
				|| status == PWM_OVERMODULATION
				|| status == INVERSE_TRANSFORM_TIMEOUT
				|| status == TIMER_INIT_ERROR
				|| status == PWM_START_FAILURE
				|| status == PWM_STOP_FAILURE
				|| status == MCU_DISABLE_IMPLAUSIBILITY
				|| status == GD_DISABLE_IMPLAUSIBILITY
				|| status == WHILE1_TIMEOUT
				|| status == CONFIGURATION_ERROR
				|| fatal_trig
		)
		{
			error_handler.sys_status = status;
			error_handler.handler_status = FATAL_ERROR;
		}
		else{
		/* If error is not critical check for other errors */
			if(
					   error_handler.sys_status == OVERVOLTAGE
					|| error_handler.sys_status == ENCODER_READ_ERROR
					|| error_handler.sys_status == ENDAT_INIT_ERROR
					|| error_handler.sys_status == SPI_ERROR
					|| error_handler.sys_status == VELOCITY_EXCEEDS_MAXIMUM
					|| error_handler.sys_status == VREF_ERROR
					|| error_handler.sys_status == SUPPLY_3V3_ERROR
					|| error_handler.sys_status == SUPPLY_5V0_ERROR
					|| error_handler.sys_status == OCD_FAULT
					)
			{
				error_handler.handler_status = CRITICAL_ERROR;
			}
			else if(
					   error_handler.sys_status == UNDERVOLTAGE
					|| error_handler.sys_status == CANRX_ERROR
					/*|| error_handler.sys_status == CANTX_ERROR*/	// reminder oti uparxei alla den kanei tipota
					|| error_handler.sys_status == COMMUNICATION_TIMEOUT_ERROR
					|| error_handler.sys_status == HW_FAULT
					|| error_handler.sys_status == IGBT_OVERTEMP
					|| error_handler.sys_status == MOTOR_OVERTEMP
					|| error_handler.sys_status == INVALID_CONTROL_MODE
					|| error_handler.sys_status == MCU_OVERTEMP
					|| error_handler.sys_status == NO_LV_SUPPLY
					)
			{
				error_handler.handler_status = WARNING;
			}
			else{
				error_handler.handler_status = NO_ERRORS;
			}
		}
	}
}

void ResetCANmsg()
{
	/* Reset can messages affecting wheel torque in case of any error */
	invstatus.vcu_command = INVERTER_DISABLE;
	ctrl.velocity_request = 0;

}

void EnterErrorState()
{
	switch(error_handler.handler_status){

	case FATAL_ERROR:
		ResetCANmsg();
		error_handler.latched_error = FATAL_ERROR_EXISTING;
		Error_Handler();
		break;

	case INITIALIZING:
		ResetCANmsg();
		invstatus.forced_state = INVERTER_DISABLE;
		break;

	case CRITICAL_ERROR:
		ResetCANmsg();
		/*Turn on continuously the mcu error led*/
		HAL_GPIO_WritePin(GPIOD, MCU_OK_IND_Pin, GPIO_PIN_SET);
		if(error_handler.latched_error == ERROR_RESET || error_handler.latched_error == WARNING_EXISTING){
			error_handler.critical_error_flag = 1;
			error_handler.latched_error = CRITICAL_ERROR_EXISTING;
			control_mode_actual = FAULT_MODE;
		}
		break;

	case WARNING:
		ResetCANmsg();
		if(!error_handler.warning_flag){
			error_handler.warning_flag = 1;
			error_handler.warning_occurred_tick = TIME_MS();
			error_handler.latched_error = WARNING_EXISTING;
			control_mode_actual = FAULT_MODE;
		}
		break;
	case NO_ERRORS:
		break;
	}
}

void HandleCriticalError()
{
	if(error_handler.critical_error_flag){
		invstatus.forced_state = INVERTER_DISABLE;
		error_handler.critical_error_flag = 0;
	}
}

void HandleWarning()
{
	error_handler.warning_occurred_time = TIME_MS() - error_handler.warning_occurred_tick;

	if((error_handler.warning_occurred_time > settings.warning_interval || foc_out.motor_rpm < 0.5*mot_par.nom_rpm) && error_handler.warning_flag){
		invstatus.forced_state = INVERTER_DISABLE;
		error_handler.warning_flag = 0;
	}

}

void HandleErrors()
{
	HandleCriticalError();

	HandleWarning();
}
void ResetErrors()
{
	/*Hold the time since the last time an error existed*/
	if(error_handler.handler_status != NO_ERRORS){
		error_handler.no_errors_tick = TIME_MS();
	}

	error_handler.no_errors_time = TIME_MS() - error_handler.no_errors_tick;

	/*If there are no errors for ERROR_ELAPSED_TIME, reset any latched errors*/
	if(error_handler.no_errors_time > settings.error_reset_interval){
		error_handler.latched_error = ERROR_RESET;
		control_mode_actual = control_mode_command;
	}

	/* If the latched errors have been reset an the vehicle is in a safe to activate speed, *
	 * return to a functional state                                                         */
	if(error_handler.latched_error == ERROR_RESET && error_handler.handler_status == NO_ERRORS
			&& foc_out.motor_rpm < settings.low_rpm_thres){
		invstatus.forced_state = INVERTER_ENABLE;

		/* Turn off the mcu error led*/
		HAL_GPIO_WritePin(GPIOD, MCU_OK_IND_Pin, GPIO_PIN_RESET);
	}
}

void Inverter_Error_Handler(Errors_t status)
{
	/* Latch a not OK value for at least one while loop and timer1 interrupt                 *
	 * by requiring to call the handler at least 100 times before going again in an ok state */
	if(status != INVERTER_OK){
		error_handler.sys_status = status;
		error_handler.last_error = status;
		error_handler.error_counter = 0;
	}
	else{
		error_handler.error_counter++;
		if(error_handler.error_counter > 100){
			error_handler.sys_status = status;
		}
	}

	/*---------------------------------------------------------------------------------------*/

	/* According to the error code set the error handler to one of the three possible states */
	DetermineErrorType(status);

	/* Enter the error handling according to the selected state*/
	EnterErrorState();

	/* Handle the selected error*/
	HandleErrors();

	/* Reset error handler if no errors occur for the defined interval*/
	ResetErrors();

}


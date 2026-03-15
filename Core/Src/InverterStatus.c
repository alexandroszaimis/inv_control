
/* Inverter Status: ErrorHandling, Shutdown and more */

#include <InverterStatus.h>

uint8_t sense_flag;
uint32_t time_st;
uint32_t tick_st;
uint8_t tick_set_flag;
uint16_t fault_cnt;
uint16_t vcu_can_maxtime;

uint8_t enable_bypass;

void InverterInit(InvStatus *invstatus, foc_type_t *foc)
{
	invstatus->foc_out = foc;

	DISABLE_GD();
	invstatus->startup_ended = 0;

	invstatus->prev_startup_time = HAL_GetTick();

	invstatus->startup_ended = 1;

	/*Sets watchdog external IC to its faster response*/
	WCTDG_SET0_LOW();

}

/* Complete Inverter status */
void InverterStatus(InvStatus *invstatus, Supply *supply, foc_type_t *foc, IGBT_Temp *igbt_temp, Motor_Temp *motor_temp, Start *start, Pwr_Lim *pwrlim)
{

	invstatus->hw_status_type = Hardware_Read_Status();
	if(invstatus->hw_status_type.critical_hw_status != HW_INVERTER_ENABLED && invstatus->hw_status_type.critical_hw_status != HW_INVERTER_DISABLED){
		invstatus->status = HW_FAULT;
		Inverter_Error_Handler(invstatus->status);
	}

	/*Read LV Supply feedback via ADCs*/
	invstatus->status = Supply_sense(supply, &vref_avg);
	if(invstatus->status != INVERTER_OK){
		Inverter_Error_Handler(invstatus->status);
	}

	invstatus->status = MCU_Implausibilty_Check(invstatus);
	if(invstatus->status != INVERTER_OK){
		Inverter_Error_Handler(invstatus->status);
	}

	invstatus->status = Vdc_sense(supply, foc, &Vdc_average);
	if(invstatus->status != INVERTER_OK){
		Inverter_Error_Handler(invstatus->status);
	}

	invstatus->status = MCUStatus();
	if(invstatus->status != INVERTER_OK){
		Inverter_Error_Handler(invstatus->status);
	}

	/*If last message from VCU exceeds CAN_TIMEOUT(in ms), enter safe state*/
	invstatus->status = Comm_Watchdog(invstatus);
	if(invstatus->status != INVERTER_OK){
		Inverter_Error_Handler(invstatus->status);
	}

	/*Read Temperatures*/
	invstatus->status = IGBT_Temp_sense(supply, igbt_temp);
	if(invstatus->status != INVERTER_OK){
		Inverter_Error_Handler(invstatus->status);
	}
	invstatus->status = Motor_Temp_sense(supply, motor_temp);
	if(invstatus->status != INVERTER_OK){
		Inverter_Error_Handler(invstatus->status);
	}
	invstatus->status = MCU_Temp_sense(supply);
	if(invstatus->status != INVERTER_OK){
		Inverter_Error_Handler(invstatus->status);
	}
	/*-----------------*/

	EnclosureFansControl(supply, igbt_temp, enable_bypass);

}

HW_Status_Types Hardware_Read_Status()
{
	HW_Status_Types hw_statustypes;

	hw_statustypes.critical_hw_status = (
			(!LL_GPIO_IsInputPinSet(OCD_A_GPIO_Port, OCD_A_Pin)) 								<< 1
			| (!LL_GPIO_IsInputPinSet(OCD_B_GPIO_Port, OCD_B_Pin)) 								<< 2
			| (!LL_GPIO_IsInputPinSet(OCD_C_GPIO_Port, OCD_C_Pin)) 								<< 3
			| (!LL_GPIO_IsInputPinSet(INV_OK_GPIO_Port, INV_OK_Pin)) 							<< 4
			| (!LL_GPIO_IsInputPinSet(OVL_DC_Link_GPIO_Port, OVL_DC_Link_Pin)) 					<< 5
			| (!LL_GPIO_IsInputPinSet(Q_INV_OK_GPIO_Port, Q_INV_OK_Pin)) 						<< 6
			| (!LL_GPIO_IsInputPinSet(MCU_ENABLE_Readback_GPIO_Port, MCU_ENABLE_Readback_Pin)) 	<< 7
			| (!LL_GPIO_IsInputPinSet(GD_FLT_GPIO_Port, GD_FLT_Pin)) 							<< 8
			| (!LL_GPIO_IsInputPinSet(GD_RDY_GPIO_Port, GD_RDY_Pin)) 							<< 9
			| (!LL_GPIO_IsInputPinSet(CurrSenseA_DGTL_GPIO_Port, CurrSenseA_DGTL_Pin)) 			<< 10
			| (!LL_GPIO_IsInputPinSet(CurrSenseB_DGTL_GPIO_Port, CurrSenseB_DGTL_Pin)) 			<< 11
			| (!LL_GPIO_IsInputPinSet(CurrSenseC_DGTL_GPIO_Port, CurrSenseC_DGTL_Pin)) 			<< 12
			);

	hw_statustypes.aux_hw_status = (
			(!LL_GPIO_IsInputPinSet(HW_OVER60_DGTL_GPIO_Port, HW_OVER60_DGTL_Pin))
			| (!LL_GPIO_IsInputPinSet(AirSupply_GPIO_Port, AirSupply_Pin)) 						<< 1
			| (LL_GPIO_IsInputPinSet(VbusSense_DGTL_GPIO_Port, VbusSense_DGTL_Pin)) 			<< 2
			| (LL_GPIO_IsInputPinSet(U5VSense_DGTL_GPIO_Port, U5VSense_DGTL_Pin)) 				<< 3
			);

	if(hw_statustypes.critical_hw_status == (HW_INV_ERROR | HW_FAULT_LATCHED | HW_MCU_DISABLE)){
		/*If and only if the above 3 errors are true, the inverter is ok, but disabled via the mcu.
		  At this point, enabling the mcu will enable the inverter.*/
		hw_statustypes.critical_hw_status = HW_INVERTER_DISABLED;
	}
	return hw_statustypes;
}

/*Compare software intention vs real state of the MCU_OK Pin read back by other gpio pins, the pin that signals enable of the gate drivers*/
Errors_t MCU_Implausibilty_Check(InvStatus *invstatus){
	if(invstatus->actual_state == INVERTER_DISABLE && LL_GPIO_IsInputPinSet(MCU_ENABLE_Readback_GPIO_Port, MCU_ENABLE_Readback_Pin)){
		return MCU_DISABLE_IMPLAUSIBILITY;
	}
	if(invstatus->actual_state == INVERTER_ENABLE && !LL_GPIO_IsInputPinSet(MCU_ENABLE_Readback_GPIO_Port, MCU_ENABLE_Readback_Pin)){
		return MCU_ENABLE_IMPLAUSIBILITY;
	}
	if(invstatus->actual_state == INVERTER_DISABLE && invstatus->hw_status_type.critical_hw_status == HW_INVERTER_ENABLED){
		return GD_DISABLE_IMPLAUSIBILITY;
	}

	return INVERTER_OK;
}

Errors_t OCD(foc_type_t *foc)
{
	if(fabsf(foc->I1) > settings.ocd_thres || fabsf(foc->I2) > settings.ocd_thres || fabsf(foc->I3) > settings.ocd_thres){
		return OCD_FAULT;
	}

	return INVERTER_OK;
}
uint32_t max_time;
Errors_t Comm_Watchdog(InvStatus *invstatus){

	invstatus->last_msg_time = HAL_GetTick() - invstatus->last_msg;

	if(invstatus->last_msg_time > max_time) max_time = invstatus->last_msg_time;
	if(invstatus->last_msg_time > CAN_TIMEOUT && !usb_send_data_batch_flag){
		if(invstatus->vcu_command == INVERTER_ENABLE)
		{
			vcu_can_maxtime = invstatus->last_msg_time;
			return COMMUNICATION_TIMEOUT_ERROR;
		}
		HAL_GPIO_WritePin(CAN1_IND_GPIO_Port, CAN1_IND_Pin, 0);
	}

	return INVERTER_OK;
}

Errors_t Output_Status(Status_t status){
	if(status == INVERTER_ENABLE){
		ENABLE_GD();

//		if(HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1) != HAL_OK){
//			return HAL_ERROR;
//		}
//		if(HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_1) != HAL_OK){
//			return HAL_ERROR;
//		}
//
//		if(HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2) != HAL_OK){
//			return HAL_ERROR;
//		}
//		if(HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_2) != HAL_OK){
//			return HAL_ERROR;
//		}
//
//		if(HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3) != HAL_OK){
//			return HAL_ERROR;
//		}
//		if(HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_3) != HAL_OK){
//			return HAL_ERROR;
//		}

		return INVERTER_OK;
	}
	else{
		DISABLE_GD();

//		if(HAL_TIM_PWM_Stop(&htim1, TIM_CHANNEL_1) != HAL_OK){
//			return HAL_ERROR;
//		}
//		if(HAL_TIMEx_PWMN_Stop(&htim1, TIM_CHANNEL_1) != HAL_OK){
//			return HAL_ERROR;
//		}
//
//		if(HAL_TIM_PWM_Stop(&htim1, TIM_CHANNEL_2) != HAL_OK){
//			return HAL_ERROR;
//		}
//		if(HAL_TIMEx_PWMN_Stop(&htim1, TIM_CHANNEL_2) != HAL_OK){
//			return HAL_ERROR;
//		}
//
//		if(HAL_TIM_PWM_Stop(&htim1, TIM_CHANNEL_3) != HAL_OK){
//			return HAL_ERROR;
//		}
//		if(HAL_TIMEx_PWMN_Stop(&htim1, TIM_CHANNEL_3) != HAL_OK){
//			return HAL_ERROR;
//		}
//
//		/* Reset all pwm pins*/
//		RESET_PWM_A();
//		RESET_PWM_B();
//		RESET_PWM_C();
//		RESET_PWM_AN();
//		RESET_PWM_BN();
//		RESET_PWM_CN();

		return INVERTER_OK;
	}
}

uint8_t st_floop = 0;
uint32_t nntick;
void Startup(){

	if(!st_floop)
	{
		st_floop++;
		start.tick = TIME_MS();
	}
	nntick = TIME_MS();
	start.time = TIME_MS() - start.tick;

	if((start.time < settings.startup_time
		|| ma1.filled != ma1.N ||  ma2.filled != ma2.N ||  ma3.filled != ma3.N)
		&& start.status != DONE)
	{
		start.status = INITIALIZATION;
	}
	else if(start.status != DONE){
		error_handler.last_error = INVERTER_OK;
		start.status = DONE;
		foc_out.I1max = 0;
		foc_out.I2max = 0;
		foc_out.I3max = 0;
		foc_out.Vdc_max = 0;
	}
}

/* Takes all Inverter peripherals and checks whether an ErrorCode has occurred */
Errors_t MCUStatus()
{
	if(hadc1.ErrorCode != HAL_ADC_ERROR_NONE){
		return ADC_ERROR;
	}

	if(hspi1.ErrorCode != HAL_SPI_ERROR_NONE){
		return SPI_ERROR;
	}

	return INVERTER_OK;
}

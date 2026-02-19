/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    fdcan.c
  * @brief   This file provides code for the configuration
  *          of the FDCAN instances.
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2025 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "fdcan.h"

/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

FDCAN_HandleTypeDef hfdcan1;

/* FDCAN1 init function */
void MX_FDCAN1_Init(void)
{

  /* USER CODE BEGIN FDCAN1_Init 0 */

  /* USER CODE END FDCAN1_Init 0 */

  /* USER CODE BEGIN FDCAN1_Init 1 */

  /* USER CODE END FDCAN1_Init 1 */
  hfdcan1.Instance = FDCAN1;
  hfdcan1.Init.FrameFormat = FDCAN_FRAME_FD_BRS;
  hfdcan1.Init.Mode = FDCAN_MODE_NORMAL;
  hfdcan1.Init.AutoRetransmission = ENABLE;
  hfdcan1.Init.TransmitPause = DISABLE;
  hfdcan1.Init.ProtocolException = ENABLE;
  hfdcan1.Init.NominalPrescaler = 1;
  hfdcan1.Init.NominalSyncJumpWidth = 2;
  hfdcan1.Init.NominalTimeSeg1 = 117;
  hfdcan1.Init.NominalTimeSeg2 = 1;
  hfdcan1.Init.DataPrescaler = 1;
  hfdcan1.Init.DataSyncJumpWidth = 14;
  hfdcan1.Init.DataTimeSeg1 = 15;
  hfdcan1.Init.DataTimeSeg2 = 14;
  hfdcan1.Init.MessageRAMOffset = 0;
  hfdcan1.Init.StdFiltersNbr = 1;
  hfdcan1.Init.ExtFiltersNbr = 0;
  hfdcan1.Init.RxFifo0ElmtsNbr = 1;
  hfdcan1.Init.RxFifo0ElmtSize = FDCAN_DATA_BYTES_64;
  hfdcan1.Init.RxFifo1ElmtsNbr = 0;
  hfdcan1.Init.RxFifo1ElmtSize = FDCAN_DATA_BYTES_64;
  hfdcan1.Init.RxBuffersNbr = 0;
  hfdcan1.Init.RxBufferSize = FDCAN_DATA_BYTES_64;
  hfdcan1.Init.TxEventsNbr = 0;
  hfdcan1.Init.TxBuffersNbr = 0;
  hfdcan1.Init.TxFifoQueueElmtsNbr = 32;
  hfdcan1.Init.TxFifoQueueMode = FDCAN_TX_FIFO_OPERATION;
  hfdcan1.Init.TxElmtSize = FDCAN_DATA_BYTES_64;
  if (HAL_FDCAN_Init(&hfdcan1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN FDCAN1_Init 2 */

  /* USER CODE END FDCAN1_Init 2 */

}

void HAL_FDCAN_MspInit(FDCAN_HandleTypeDef* fdcanHandle)
{

  GPIO_InitTypeDef GPIO_InitStruct = {0};
  if(fdcanHandle->Instance==FDCAN1)
  {
  /* USER CODE BEGIN FDCAN1_MspInit 0 */

  /* USER CODE END FDCAN1_MspInit 0 */
    LL_RCC_SetFDCANClockSource(LL_RCC_FDCAN_CLKSOURCE_PLL2Q);

    /* FDCAN1 clock enable */
    __HAL_RCC_FDCAN_CLK_ENABLE();

    __HAL_RCC_GPIOD_CLK_ENABLE();
    /**FDCAN1 GPIO Configuration
    PD0     ------> FDCAN1_RX
    PD1     ------> FDCAN1_TX
    */
    GPIO_InitStruct.Pin = GPIO_PIN_0|GPIO_PIN_1;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    GPIO_InitStruct.Alternate = GPIO_AF9_FDCAN1;
    HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);

    /* FDCAN1 interrupt Init */
    HAL_NVIC_SetPriority(FDCAN1_IT0_IRQn, 5, 0);
    HAL_NVIC_EnableIRQ(FDCAN1_IT0_IRQn);
  /* USER CODE BEGIN FDCAN1_MspInit 1 */

  /* USER CODE END FDCAN1_MspInit 1 */
  }
}

void HAL_FDCAN_MspDeInit(FDCAN_HandleTypeDef* fdcanHandle)
{

  if(fdcanHandle->Instance==FDCAN1)
  {
  /* USER CODE BEGIN FDCAN1_MspDeInit 0 */

  /* USER CODE END FDCAN1_MspDeInit 0 */
    /* Peripheral clock disable */
    __HAL_RCC_FDCAN_CLK_DISABLE();

    /**FDCAN1 GPIO Configuration
    PD0     ------> FDCAN1_RX
    PD1     ------> FDCAN1_TX
    */
    HAL_GPIO_DeInit(GPIOD, GPIO_PIN_0|GPIO_PIN_1);

    /* FDCAN1 interrupt Deinit */
    HAL_NVIC_DisableIRQ(FDCAN1_IT0_IRQn);
  /* USER CODE BEGIN FDCAN1_MspDeInit 1 */

  /* USER CODE END FDCAN1_MspDeInit 1 */
  }
}

/* USER CODE BEGIN 1 */

FDCAN_ErrorCountersTypeDef can;
FDCAN_ProtocolStatusTypeDef can_status;
/*FDCA2 variables*/
FDCAN_FilterTypeDef sFilterConfig;
FDCAN_RxHeaderTypeDef   RxHeader;
FDCAN_TxHeaderTypeDef   TxHeader;
uint8_t RxData[16];
uint8_t TxData[64];
uint8_t can_flag;
uint16_t can_cnt;
CAN_Error can_state;
uint8_t canmsg_cnt;

float gaytc_left, gaytc_right;

void Inv_CAN_Tx(){
	switch(canmsg_cnt){
	case 0:
		TxData[0] = invstatus.hw_status_type.critical_hw_status >> 8;
		TxData[1] = invstatus.hw_status_type.critical_hw_status;
		TxData[2] = error_handler.last_error;
		TxData[3] = can_state;
		TxData[4] = (int32_t)(foc_out.Id_ref*100.0f) >> 8;
		TxData[5] = (int32_t)(foc_out.Id_ref*100.0f);
		TxData[6] = (int32_t)(foc_out.Iq_ref*100.0f) >> 8;
		TxData[7] = (int32_t)(foc_out.Iq_ref*100.0f);
		TxData[8] = (int32_t)(foc_out.Id_filt*100.0f) >> 8;
		TxData[9] = (int32_t)(foc_out.Id_filt*100.0f);
		TxData[10] = (int32_t)(foc_out.Iq_filt*100.0f) >> 8;
		TxData[11] = (int32_t)(foc_out.Iq_filt*100.0f);
		TxData[12] = (int32_t)(foc_out.Iq_ref_request*100.0f) >> 8;
		TxData[13] = (int32_t)(foc_out.Iq_ref_request*100.0f);
		TxData[14] = (int32_t)(pwrlim.trq_ref*100.0f) >> 8;
		TxData[15] = (int32_t)(pwrlim.trq_ref*100.0f);
		TxData[16] = (int32_t)(pwrlim.pwr_ref)/10 >> 8;
		TxData[17] = (int32_t)(pwrlim.pwr_ref)/10;
		TxData[18] = (int32_t)(pwrlim.pwr_actual)/10 >> 8;
		TxData[19] = (int32_t)(pwrlim.pwr_actual)/10;
		TxData[20] = (int32_t)(foc_out.Vdc_max*50.0f) >> 8;
		TxData[21] = (int32_t)(foc_out.Vdc_max*50.0f);
		TxData[22] = (int32_t)(foc_out.I1max*100.0f) >> 8;
		TxData[23] = (int32_t)(foc_out.I1max*100.0f);
		TxData[24] = (int32_t)(foc_out.I2max*100.0f) >> 8;
		TxData[25] = (int32_t)(foc_out.I2max*100.0f);
		TxData[26] = (int32_t)(foc_out.I3max*100.0f) >> 8;
		TxData[27] = (int32_t)(foc_out.I3max*100.0f);
		TxData[28] = (uint8_t)(limiter_status.SpeedLimiter << 5 | limiter_status.PowerLimiter << 4 | limiter_status.StallLimiter << 3 | limiter_status.I2tLimiter << 2 | limiter_status.MotorTemp << 1 | limiter_status.IGBTTemp);
		TxData[29] = (uint8_t)(supply.ambient_temp * 100.0) >> 8;
		TxData[30] = (uint8_t)(supply.ambient_temp * 100.0);
		TxData[31] = (uint8_t)(supply.ambient_humidity * 100.0) >> 8;
		TxData[32] = (uint8_t)(supply.ambient_humidity * 100.0);
		TxHeader.Identifier = CAN_MSG_TELEMETRY;
		TxHeader.DataLength = FDCAN_DLC_BYTES_48;
		break;
	case 1:
		TxData[0]  = error_handler.sys_status;
		TxData[1]  = error_handler.handler_status;
		TxData[2]  = error_handler.latched_error;
		TxData[3]  = invstatus.actual_state;
		TxData[4]  = control_mode_actual;
		TxData[5]  = ctrl.num_max_trq >> 8;
		TxData[6]  = ctrl.num_max_trq;
		TxData[7]  = ctrl.vcu_max_velocity >> 8;
		TxData[8]  = ctrl.vcu_max_velocity;
		TxData[9]  = (int32_t)(foc_out.Vdc*50.0f) >> 8;
		TxData[10] = (int32_t)(foc_out.Vdc*50.0f);
		TxData[11] = (int32_t)(motor_temp.temp*100.0) >> 8;
		TxData[12] = (int32_t)(motor_temp.temp*100.0);
		TxData[13] = (int32_t)(igbt_temp.temp*100.0) >> 8;
		TxData[14] = (int32_t)(igbt_temp.temp*100.0);
		TxData[15] = invstatus.hw_status_type.aux_hw_status;
		TxData[16] = foc_out.motor_rpm >> 8;
		TxData[17] = foc_out.motor_rpm;
		TxData[18] = (int32_t)(pwrlim.trq_actual*100.0f) >> 8;
		TxData[19] = (int32_t)(pwrlim.trq_actual*100.0f);
		TxData[20] = (int32_t)(ctrl.Imax_total*100.0f) >> 8;
		TxData[21] = (int32_t)(ctrl.Imax_total*100.0f);
		TxData[22] = (int32_t)(ctrl.Imin_total*100.0f) >> 8;
		TxData[23] = (int32_t)(ctrl.Imin_total*100.0f);
		TxData[24] = (int32_t)(ctrl.limit.max_velocity >> 8);
		TxData[25] = (int32_t)(ctrl.limit.max_velocity);
		TxData[26] = (int32_t)(ctrl.limit.min_velocity >> 8);
		TxData[27] = (int32_t)(ctrl.limit.min_velocity);
		TxHeader.Identifier = CAN_MSG_VCU;
		TxHeader.DataLength = FDCAN_DLC_BYTES_32;
		break;
	case 2:
		TxData[0] = (uint8_t)(motor_temp.temp*100.0);
		TxData[1] = ((uint8_t)(motor_temp.temp*100.0)) >> 8;
		TxData[2] = (uint8_t)(lim.motor_temp_lim_Imax*100.0);
		TxData[3] = (uint8_t)(lim.motor_temp_lim_Imax*100.0) >> 8;
		TxHeader.Identifier = CAN_MSG_OTHER_INVERTER;
		TxHeader.DataLength = FDCAN_DLC_BYTES_4;
		canmsg_cnt = 255;
		break;

	}
	if(HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &TxHeader, TxData) == HAL_OK){
		HAL_GPIO_TogglePin(GPIOB, CAN1_IND_Pin);
	}
	else {
		if(error_handler.handler_status != FATAL_ERROR){
			Inverter_Error_Handler(CANTX_ERROR);
		}
	}
	canmsg_cnt++;
}

void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs){

	if (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &RxHeader, RxData) != HAL_OK){
		Inverter_Error_Handler(CANRX_ERROR);
	}

	if(RxHeader.Identifier == 0x10){
		invstatus.last_msg = TIME_MS();

		ctrl.num_max_trq      = (RxData[1] | (RxData[2] << 8));
		ctrl.num_min_trq      = (RxData[3] | (RxData[4] << 8));
		ctrl.vcu_max_velocity = (RxData[7] | (RxData[8] << 8));
		ctrl.vcu_min_velocity = (RxData[9] | (RxData[10] << 8));

	}

	if(RxHeader.Identifier == 0x8){
		invstatus.last_msg = TIME_MS();

		control_mode_command = RxData[0];
		if(control_mode_command == SPEED_CONTROL)
		{
			invstatus.vcu_command = RxData[1];
			ctrl.num_max_trq      = (RxData[2] | (RxData[3] << 8));
			ctrl.num_min_trq      = (RxData[4] | (RxData[5] << 8));
			ctrl.velocity_request = (RxData[6] | (RxData[7] << 8));
		}
		if(control_mode_command == TORQUE_CONTROL)
		{
			invstatus.vcu_command = RxData[0];
			ctrl.vcu_max_velocity      = (RxData[2] | (RxData[3] << 8));
			ctrl.vcu_min_velocity      = (RxData[4] | (RxData[5] << 8));
			ctrl.num_trq_req = (RxData[6] | (RxData[7] << 8));
		}

	}

}

CAN_Error CAN_BusOFF_Reset(){
	HAL_FDCAN_GetErrorCounters(&hfdcan1,&can);

	HAL_FDCAN_GetProtocolStatus(&hfdcan1,&can_status);

	if(can_status.BusOff == 1){
		// Clear the Bus Off state (TEC and REC will be reset)
		can_cnt++;
		FDCAN1->CCCR &= ~FDCAN_CCCR_INIT_Msk; // Clear INIT bit to 0 to exit Initialization mode
	}
	return can_status.BusOff;
}


/* USER CODE END 1 */

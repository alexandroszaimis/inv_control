/*
 * AD2S1210.c
 *
 *  Created on: Sep 8, 2023
 *      Author: gamin
 */

#include "EnDat.h"

int16_t entxcnt, enrxcnt;

uint16_t init_flag;

uint8_t read_flag,cnt2;

uint32_t timecrc, tickcrc;

static HAL_StatusTypeDef ENDAT_WaitOnFlagUntilTimeout(SPI_HandleTypeDef *hspi, uint32_t Flag, FlagStatus Status,
                                                    uint32_t Timeout, uint32_t Tickstart)
{
  /* Wait until flag is set */
  while ((__HAL_SPI_GET_FLAG(hspi, Flag) ? SET : RESET) == Status)
  {
    /* Check for the Timeout */
    if ((((TIM5->CNT - Tickstart) >=  Timeout) && (Timeout != HAL_MAX_DELAY)) || (Timeout == 0U))
    {
      return HAL_TIMEOUT;
    }
  }
  return HAL_OK;
}

static void ENDAT_CloseTransfer(SPI_HandleTypeDef *hspi)
{
  uint32_t itflag = hspi->Instance->SR;

  __HAL_SPI_CLEAR_EOTFLAG(hspi);
  __HAL_SPI_CLEAR_TXTFFLAG(hspi);

  /* Disable SPI peripheral */
  __HAL_SPI_DISABLE(hspi);

  /* Disable ITs */
  __HAL_SPI_DISABLE_IT(hspi, (SPI_IT_EOT | SPI_IT_TXP | SPI_IT_RXP | SPI_IT_DXP | SPI_IT_UDR | SPI_IT_OVR | \
                              SPI_IT_FRE | SPI_IT_MODF));

  /* Disable Tx DMA Request */
  CLEAR_BIT(hspi->Instance->CFG1, SPI_CFG1_TXDMAEN | SPI_CFG1_RXDMAEN);

  /* Report UnderRun error for non RX Only communication */
  if (hspi->State != HAL_SPI_STATE_BUSY_RX)
  {
    if ((itflag & SPI_FLAG_UDR) != 0UL)
    {
      SET_BIT(hspi->ErrorCode, HAL_SPI_ERROR_UDR);
      __HAL_SPI_CLEAR_UDRFLAG(hspi);
    }
  }

  /* Report OverRun error for non TX Only communication */
  if (hspi->State != HAL_SPI_STATE_BUSY_TX)
  {
    if ((itflag & SPI_FLAG_OVR) != 0UL)
    {
      SET_BIT(hspi->ErrorCode, HAL_SPI_ERROR_OVR);
      __HAL_SPI_CLEAR_OVRFLAG(hspi);
    }

#if (USE_SPI_CRC != 0UL)
    /* Check if CRC error occurred */
    if (hspi->Init.CRCCalculation == SPI_CRCCALCULATION_ENABLE)
    {
      if ((itflag & SPI_FLAG_CRCERR) != 0UL)
      {
        SET_BIT(hspi->ErrorCode, HAL_SPI_ERROR_CRC);
        __HAL_SPI_CLEAR_CRCERRFLAG(hspi);
      }
    }
#endif /* USE_SPI_CRC */
  }

  /* SPI Mode Fault error interrupt occurred -------------------------------*/
  if ((itflag & SPI_FLAG_MODF) != 0UL)
  {
    SET_BIT(hspi->ErrorCode, HAL_SPI_ERROR_MODF);
    __HAL_SPI_CLEAR_MODFFLAG(hspi);
  }

  /* SPI Frame error interrupt occurred ------------------------------------*/
  if ((itflag & SPI_FLAG_FRE) != 0UL)
  {
    SET_BIT(hspi->ErrorCode, HAL_SPI_ERROR_FRE);
    __HAL_SPI_CLEAR_FREFLAG(hspi);
  }

  hspi->TxXferCount = (uint16_t)0UL;
  hspi->RxXferCount = (uint16_t)0UL;
}

//#if defined(__GNUC__)
//__attribute__((optimize("O0")))
//#endif
HAL_StatusTypeDef ENDAT_Transmit(SPI_HandleTypeDef *hspi, const uint8_t *pData, uint16_t Size, uint32_t Timeout)
{
#if defined (__GNUC__)
  __IO uint16_t *ptxdr_16bits = (__IO uint16_t *)(&(hspi->Instance->TXDR));
#endif /* __GNUC__ */

  uint32_t tickstart;
  HAL_StatusTypeDef errorcode = HAL_OK;

  /*Set DataDirection pin*/
  GPIOD->BSRR |= (0<<22);
  GPIOD->BSRR |= (1<<6);

  /* Check Direction parameter */
  assert_param(IS_SPI_DIRECTION_2LINES_OR_1LINE_2LINES_TXONLY(hspi->Init.Direction));

  /* Lock the process */
  __HAL_LOCK(hspi);

  /* Init tickstart for timeout management*/
  tickstart = TIM5->CNT;

  if (hspi->State != HAL_SPI_STATE_READY)
  {
    errorcode = HAL_BUSY;
    __HAL_UNLOCK(hspi);
    return errorcode;
  }

  if ((pData == NULL) || (Size == 0UL))
  {
    errorcode = HAL_ERROR;
    __HAL_UNLOCK(hspi);
    return errorcode;
  }

  /* Set the transaction information */
  hspi->State       = HAL_SPI_STATE_BUSY_TX;
  hspi->ErrorCode   = HAL_SPI_ERROR_NONE;
  hspi->pTxBuffPtr  = (const uint8_t *)pData;
  hspi->TxXferSize  = Size;
  hspi->TxXferCount = Size;

  /*Init field not used in handle to zero */
  hspi->pRxBuffPtr  = NULL;
  hspi->RxXferSize  = (uint16_t) 0UL;
  hspi->RxXferCount = (uint16_t) 0UL;
  hspi->TxISR       = NULL;
  hspi->RxISR       = NULL;

  /* Configure communication direction : 1Line */
  if (hspi->Init.Direction == SPI_DIRECTION_1LINE)
  {
    SPI_1LINE_TX(hspi);
  }
  else
  {
    SPI_2LINES_TX(hspi);
  }

  /* Set the number of data at current transfer */
  MODIFY_REG(hspi->Instance->CR2, SPI_CR2_TSIZE, Size);

  /* Enable SPI peripheral */
  __HAL_SPI_ENABLE(hspi);

  if (hspi->Init.Mode == SPI_MODE_MASTER)
  {
    /* Master transfer start */
    SET_BIT(hspi->Instance->CR1, SPI_CR1_CSTART);
  }

  /* Transmit data in 32 Bit mode */
  if (hspi->Init.DataSize > SPI_DATASIZE_16BIT)
  {
    /* Transmit data in 32 Bit mode */
    while (hspi->TxXferCount > 0UL)
    {
      /* Wait until TXP flag is set to send data */
      if (__HAL_SPI_GET_FLAG(hspi, SPI_FLAG_TXP))
      {
        *((__IO uint32_t *)&hspi->Instance->TXDR) = *((const uint32_t *)hspi->pTxBuffPtr);
        hspi->pTxBuffPtr += sizeof(uint32_t);
        hspi->TxXferCount--;
      }
      else
      {
        /* Timeout management */
        if ((((TIM5->CNT - tickstart) >=  Timeout) && (Timeout != HAL_MAX_DELAY)) || (Timeout == 0U))
        {
          /* Call standard close procedure with error check */
        	ENDAT_CloseTransfer(hspi);

          /* Unlock the process */
          __HAL_UNLOCK(hspi);

          SET_BIT(hspi->ErrorCode, HAL_SPI_ERROR_TIMEOUT);
          hspi->State = HAL_SPI_STATE_READY;
          return HAL_TIMEOUT;
        }
      }
    }
  }
  /* Transmit data in 16 Bit mode */
  else if (hspi->Init.DataSize > SPI_DATASIZE_8BIT)
  {
    /* Transmit data in 16 Bit mode */
    while (hspi->TxXferCount > 0UL)
    {
      /* Wait until TXP flag is set to send data */
      if (__HAL_SPI_GET_FLAG(hspi, SPI_FLAG_TXP))
      {
        if ((hspi->TxXferCount > 1UL) && (hspi->Init.FifoThreshold > SPI_FIFO_THRESHOLD_01DATA))
        {
          *((__IO uint32_t *)&hspi->Instance->TXDR) = *((const uint32_t *)hspi->pTxBuffPtr);
          hspi->pTxBuffPtr += sizeof(uint32_t);
          hspi->TxXferCount -= (uint16_t)2UL;
        }
        else
        {
#if defined (__GNUC__)
          *ptxdr_16bits = *((const uint16_t *)hspi->pTxBuffPtr);
#else
          *((__IO uint16_t *)&hspi->Instance->TXDR) = *((const uint16_t *)hspi->pTxBuffPtr);
#endif /* __GNUC__ */
          hspi->pTxBuffPtr += sizeof(uint16_t);
          hspi->TxXferCount--;
        }
      }
      else
      {
        /* Timeout management */
        if ((((TIM5->CNT - tickstart) >=  Timeout) && (Timeout != HAL_MAX_DELAY)) || (Timeout == 0U))
        {
          /* Call standard close procedure with error check */
        	ENDAT_CloseTransfer(hspi);

          /* Unlock the process */
          __HAL_UNLOCK(hspi);

          SET_BIT(hspi->ErrorCode, HAL_SPI_ERROR_TIMEOUT);
          hspi->State = HAL_SPI_STATE_READY;
          return HAL_TIMEOUT;
        }
      }
    }
  }
  /* Transmit data in 8 Bit mode */
  else
  {
    while (hspi->TxXferCount > 0UL)
    {
      /* Wait until TXP flag is set to send data */
      if (__HAL_SPI_GET_FLAG(hspi, SPI_FLAG_TXP))
      {
        if ((hspi->TxXferCount > 3UL) && (hspi->Init.FifoThreshold > SPI_FIFO_THRESHOLD_03DATA))
        {
          *((__IO uint32_t *)&hspi->Instance->TXDR) = *((const uint32_t *)hspi->pTxBuffPtr);
          hspi->pTxBuffPtr += sizeof(uint32_t);
          hspi->TxXferCount -= (uint16_t)4UL;
        }
        else if ((hspi->TxXferCount > 1UL) && (hspi->Init.FifoThreshold > SPI_FIFO_THRESHOLD_01DATA))
        {
#if defined (__GNUC__)
          *ptxdr_16bits = *((const uint16_t *)hspi->pTxBuffPtr);
#else
          *((__IO uint16_t *)&hspi->Instance->TXDR) = *((const uint16_t *)hspi->pTxBuffPtr);
#endif /* __GNUC__ */
          hspi->pTxBuffPtr += sizeof(uint16_t);
          hspi->TxXferCount -= (uint16_t)2UL;
        }
        else
        {
          *((__IO uint8_t *)&hspi->Instance->TXDR) = *((const uint8_t *)hspi->pTxBuffPtr);
          hspi->pTxBuffPtr += sizeof(uint8_t);
          hspi->TxXferCount--;
        }
      }
      else
      {
        /* Timeout management */
        if ((((TIM5->CNT - tickstart) >=  Timeout) && (Timeout != HAL_MAX_DELAY)) || (Timeout == 0U))
        {
          /* Call standard close procedure with error check */
        	ENDAT_CloseTransfer(hspi);

          /* Unlock the process */
          __HAL_UNLOCK(hspi);

          SET_BIT(hspi->ErrorCode, HAL_SPI_ERROR_TIMEOUT);
          hspi->State = HAL_SPI_STATE_READY;
          return HAL_TIMEOUT;
        }
      }
    }
  }
  TIM15->CNT = endat.TIM15_Ticks/2;
  TIM15->CCR1 = endat.TIM15_Ticks/2;
  /* Wait for Tx (and CRC) data to be sent */
  if (ENDAT_WaitOnFlagUntilTimeout(hspi, SPI_FLAG_EOT, RESET, Timeout, tickstart) != HAL_OK)
  {
    SET_BIT(hspi->ErrorCode, HAL_SPI_ERROR_FLAG);
  }

  /* Call standard close procedure with error check */
  ENDAT_CloseTransfer(hspi);

  /*After transfer is completed reset DataDirection pin*/
  GPIOD->BSRR |= (0<<6);
  GPIOD->BSRR |= (1<<22);

  /* Unlock the process */
  __HAL_UNLOCK(hspi);

  hspi->State = HAL_SPI_STATE_READY;

  if (hspi->ErrorCode != HAL_SPI_ERROR_NONE)
  {
    return HAL_ERROR;
  }
  return errorcode;
}

EnDat_Status_t EnDat_Init(EnDat *endat, SPI_HandleTypeDef *SPI_Handle){

	endat->SPI_Handle = SPI_Handle;
	endat->TIM15_Ticks = 70;
	endat->TxData[0] = (uint8_t)0b11100000;
	endat->n = 1;
	*(endat->Ts) = *(foc_out.Ts);
//	*(endat->Ts) = 2.0 * *(foc_out.Ts);
	endat->tau = 0.5e-3;
	return ENDAT_OK;
}
uint32_t vara;
EnDat_Status_t EnDat_Read(EnDat *endat){

	endat->tick3 = CLK_CYCLES();

	if(Endat_TransmitReceive(endat) != ENDAT_OK){
		endat->txrx_error_cnt++;
	}
	else{
		endat->txrx_error_cnt = 0;
	}

	endat->crc = (endat->data_all >> 18) & 0x1f;

	tickcrc = TIME_US();
	if(Endat_Check_CRC(endat) != ENDAT_OK){
		endat->crc_error_cnt++;
	}
	else{
		endat->crc_error_cnt = 0;
	}
	timecrc = TIME_US() - tickcrc;

	endat->position_num = ((-(((endat->data >> 2) & 0x3ffff) >> 3))-32768)%32768; // >> 2 to make it 16 bit


	endat->position_num_comp = ((endat->position_num + offset_buf[endat->position_num]))%32768;

	endat->prev_position = endat->position;

	endat->position = (float)endat->position_num_comp * 2*M_PI/(ENCODER_MAX_VALUE/8);

	endat->velocity_previous = endat->velocity;

	endat->total_errors = endat->txrx_error_cnt + endat->crc_error_cnt;

	if(!endat->total_errors){
		endat->velocity = Calculate_Velocity(endat);
	}
	else{
		if(Endat_Handle_Errors(endat, endat->total_errors) != ENDAT_OK){
			return ENDAT_ENCODER_ERROR;
		}
	}

	endat->time3 = CLK_CYCLES() - endat->tick3;

	return ENDAT_OK;
}

double Calculate_Velocity(EnDat *endat){

	if(endat->position < (endat->prev_position - 2.0)){
		endat->rotation_flag++;
	}
	else if(endat->position > (endat->prev_position + 2.0)){
		endat->rotation_flag--;
	}

	if(endat->rotation_flag > 200 || endat->rotation_flag < -200){
		endat->rotation_flag = 0;
		endat->rotation_flag_zero = 1;
	}

	endat->position_for_diff = endat->position + endat->rotation_flag * 6.2831853;

	if(!endat->rotation_flag_zero){
		endat->velocity_tmp = (2.0f * (endat->position_for_diff - endat->prev_position_for_diff)	/* Note: derivative on measurement, therefore minus sign in front of equation! */
				+ (2.0f * endat->tau - *endat->Ts) * endat->velocity_tmp)
	                        				/ (2.0f * endat->tau + *endat->Ts);
	}

	endat->rotation_flag_zero = 0;

	endat->prev_position_for_diff = endat->position_for_diff;

	if(init_flag < 10000){
		init_flag++;
		endat->velocity_tmp = 0;
		return 0;
	}
	if(init_flag == 10000 && endat->velocity_tmp > 1){
		read_flag++;
	}

	return endat->velocity_tmp;
}

EnDat_Status_t Endat_TransmitReceive(EnDat *endat){

	endat->tick = CLK_CYCLES();
	endat->tx_status = ENDAT_Transmit(endat->SPI_Handle, endat->TxData, sizeof(endat->TxData), ENDAT_TIMEOUT);
	if(endat->tx_status != HAL_OK){
		entxcnt++;
		return ENDAT_TX_ERROR;
	}

	endat->rx_status = HAL_SPI_Receive(endat->SPI_Handle, endat->RxData, sizeof(endat->RxData), 2);
	//endat->rx_status = HAL_SPI_Receive_IT(endat->SPI_Handle, endat->RxData, sizeof(endat->RxData));
	if(endat->rx_status != HAL_OK){
		enrxcnt++;
		return ENDAT_RX_ERROR;
	}
	TIM15->CCR1 = endat->TIM15_Ticks - 1;

	endat->time = CLK_CYCLES() - endat->tick;

	if(endat->time > ENDAT_TIMEOUT_THRESHOLD){
		return ENDAT_TIMEOUT_REACHED;
	}
	if(endat->max_time < endat->time){
		endat->max_time = endat->time;
	}

	endat->data = endat->RxData[3] << 24 | endat->RxData[2] << 16 | endat->RxData[1] << 8 | endat->RxData[0];

	while(endat->n){
		endat->while_counter++;
		if(!(endat->data & 1)){
			endat->data = endat->data >> 1;
		}
		else{
			endat->n = 0;
		}

		if(endat->while_counter > 8){
			endat->n = 0;
		}
	}
	endat->n = 1;
	endat->while_counter = 0;

	endat->data_all = ((endat->data >> 2) & 0x7fffff);

	endat->start = endat->data & 1;
	endat->fault = (endat->data >> 1) & 1;

	if(endat->fault){
		return FAULT_BIT_SET;
	}

	return ENDAT_OK;
}

EnDat_Status_t Endat_Handle_Errors(EnDat *endat, uint8_t errors){

	if(errors > 0 && errors < ENCODER_ERROR_TRIGGER){
		endat->position = endat->prev_position + endat->velocity_previous * *endat->Ts;
	}
	else if(errors > ENCODER_ERROR_TRIGGER){
		return ENDAT_ENCODER_ERROR;
	}

	return ENDAT_OK;
}

EnDat_Status_t Endat_Check_CRC(EnDat *endat){

	endat->calc_crc = MakeCrcPos(ENDAT_DATALENGTH, endat->fault, 0, ENDAT_VERSION, 0, endat->data_all);

	if(endat->calc_crc != endat->crc){
		return CRC_ERROR;
	}
	return ENDAT_OK;
}

unsigned int MakeCrcPos(
        unsigned int clocks,
        unsigned int error1,
        unsigned int error2,
        unsigned int endat22,
        unsigned long highpos,
        unsigned long lowpos)
{
    unsigned int ff[5]; // Zustand der 5 Flip-Flops
    unsigned int code[66]; // Datenbit-Array
    unsigned int ex; // Hilfsvariable
    unsigned int crc = 0; // ermittelter CRC-Code
    signed int i; // Laufvariable für Schleifen

    for(i = 0; i < 5; i++) // alle Flip-Flops auf 1 setzen
        ff[i] = 1;
    if (endat22) // alarm-Bits ins code-Array einlesen
    {
        code[0] = error1;
        code[1] = error2;
    }
    else
        code[1] = error1;
    for(i = 2; i < 34; i++) // lowpos-Bits ins code-Array einlesen
    {
        code[i] = (lowpos & 0x00000001L) ? 1 : 0;
        lowpos >>= 1;
    }
    for(i = 34; i < 66; i++) // highpos-Bits ins code-Array einlesen
    {
        code[i] = (highpos & 0x00000001L) ? 1 : 0;
        highpos >>= 1;
    }
    for(i = (endat22 ? 0 : 1); i <= (clocks+1); i++)
    { // CRC berechnen, analog zur
        ex = ff[4] ^ code[i]; // beschriebenen Generator-Hardware
        ff[4] = ff[3];
        ff[3] = ff[2] ^ ex;
        ff[2] = ff[1];
        ff[1] = ff[0] ^ ex;
        ff[0] = ex;
    }
    for(i = 4; i >= 0; i--) // CRC in Variable ablegen
    {
        ff[i] = ff[i] ? 0 : 1; // Bits invertieren
        crc |= ff[i] << (4 - i);
    }
    return crc;
}

uint16_t end_rx;

//void HAL_SPI_RxCpltCallback(SPI_HandleTypeDef * hspi)
//{
//	TIM15->CCR1 = endat.TIM15_Ticks - 1;
//	end_rx++;
//}

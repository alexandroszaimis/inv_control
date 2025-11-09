/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    usart.h
  * @brief   This file contains all the function prototypes for
  *          the usart.c file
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
/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __USART_H__
#define __USART_H__

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

extern UART_HandleTypeDef huart8;

extern UART_HandleTypeDef huart6;

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

void MX_UART8_Init(void);
void MX_USART6_UART_Init(void);

/* USER CODE BEGIN Prototypes */
typedef enum{

	PRESET_ALL,
	PRESET_ALL_SHORT,
	PRESET_ALL_ALT,
	PRESET_ALL_ALT_SHORT,
	PRESET_GSARO,
	PRESET_GSARO_SHORT,
	PRESET_Iq,
	PRESET_Iq_SHORT,
	PRESET_Idq,
	PRESET_Idq_SHORT,
	PRESET_SUPPLY,
	PRESET_FOURNOS

}usb_msg_preset_t;

extern void rx_data_process(uint8_t* Buf, uint32_t Len);

HAL_StatusTypeDef uartTX(uint16_t tx_time);

HAL_StatusTypeDef uart2usbTX(usb_msg_preset_t preset, uint16_t tx_time);
/* USER CODE END Prototypes */

#ifdef __cplusplus
}
#endif

#endif /* __USART_H__ */


/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.h
  * @brief          : Header for main.c file.
  *                   This file contains the common defines of the application.
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2023 STMicroelectronics.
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
#ifndef __MAIN_H
#define __MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "stm32h7xx_hal.h"

#include "stm32h7xx_ll_rcc.h"
#include "stm32h7xx_ll_crs.h"
#include "stm32h7xx_ll_bus.h"
#include "stm32h7xx_ll_system.h"
#include "stm32h7xx_ll_exti.h"
#include "stm32h7xx_ll_cortex.h"
#include "stm32h7xx_ll_utils.h"
#include "stm32h7xx_ll_pwr.h"
#include "stm32h7xx_ll_dma.h"
#include "stm32h7xx_ll_gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "flash_address.h"

//#include "arm_math.h"
/* USER CODE END Includes */

/* Exported types ------------------------------------------------------------*/
/* USER CODE BEGIN ET */

extern ADC_HandleTypeDef hadc1;

extern ADC_HandleTypeDef hadc2;

extern ADC_HandleTypeDef hadc3;

extern TIM_HandleTypeDef htim23;

extern uint32_t ADC1_FS;

extern TIM_HandleTypeDef *fast_loop_tim_handle;
extern TIM_HandleTypeDef *pwm_tim_handle;

/* USER CODE END ET */

/* Exported constants --------------------------------------------------------*/
/* USER CODE BEGIN EC */
extern uint32_t adc_buf2[ADC_BUF_LEN2];
extern uint32_t adc_buf3[ADC_BUF_LEN3];
extern volatile uint32_t cc_time;
extern volatile uint32_t sp_time;
extern volatile uint32_t fast_loop_ts;
extern volatile uint32_t slow_loop_ts;
extern uint32_t ts_divider;
/* USER CODE END EC */

/* Exported macro ------------------------------------------------------------*/
/* USER CODE BEGIN EM */
extern void Inverter_Error_Handler(Errors_t status);
extern Errors_t SetCCRvalues(uint16_t val1, uint16_t val2, uint16_t val3);
extern InjectedADCval_t GetInjectedADCvalues();

extern void fast_loop(ctrl_type_t *ctrl);

extern void slow_loop(ctrl_type_t *ctrl);

extern void Inv_CAN_Tx();

extern int32_t adc_offset1,adc_offset2,adc_offset3;

/* USER CODE END EM */

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN EFP */
//extern mode_t control_mode_actual;
//
//extern mode_t control_mode_command;
//
//extern ctrl_type_t ctrl;
//
//extern Limiters lim;
/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/
#define U5VSense_DGTL_Pin LL_GPIO_PIN_3
#define U5VSense_DGTL_GPIO_Port GPIOE
#define CurrSenseA_DGTL_Pin LL_GPIO_PIN_0
#define CurrSenseA_DGTL_GPIO_Port GPIOB
#define CurrSenseB_DGTL_Pin LL_GPIO_PIN_1
#define CurrSenseB_DGTL_GPIO_Port GPIOB
#define CurrSenseC_DGTL_Pin LL_GPIO_PIN_2
#define CurrSenseC_DGTL_GPIO_Port GPIOB
#define WTCHDG_SET0_Pin LL_GPIO_PIN_13
#define WTCHDG_SET0_GPIO_Port GPIOF
#define WTCHDG_INPUT_Pin LL_GPIO_PIN_14
#define WTCHDG_INPUT_GPIO_Port GPIOF
#define WTCHDG_MR_Pin LL_GPIO_PIN_15
#define WTCHDG_MR_GPIO_Port GPIOF
#define GD_FLT_Pin LL_GPIO_PIN_0
#define GD_FLT_GPIO_Port GPIOG
#define GD_RDY_Pin LL_GPIO_PIN_1
#define GD_RDY_GPIO_Port GPIOG
#define AirSupply_Pin LL_GPIO_PIN_12
#define AirSupply_GPIO_Port GPIOB
#define EnclosureFans_Pin LL_GPIO_PIN_15
#define EnclosureFans_GPIO_Port GPIOB
#define Q_INV_OK_Pin LL_GPIO_PIN_8
#define Q_INV_OK_GPIO_Port GPIOD
#define MCU_OK_IND_Pin LL_GPIO_PIN_10
#define MCU_OK_IND_GPIO_Port GPIOD
#define HW_OVER60_DGTL_Pin LL_GPIO_PIN_11
#define HW_OVER60_DGTL_GPIO_Port GPIOD
#define OCD_C_Pin LL_GPIO_PIN_14
#define OCD_C_GPIO_Port GPIOD
#define OCD_B_Pin LL_GPIO_PIN_15
#define OCD_B_GPIO_Port GPIOD
#define OCD_A_Pin LL_GPIO_PIN_2
#define OCD_A_GPIO_Port GPIOG
#define OVL_DC_Link_Pin LL_GPIO_PIN_3
#define OVL_DC_Link_GPIO_Port GPIOG
#define INV_OK_Pin LL_GPIO_PIN_4
#define INV_OK_GPIO_Port GPIOG
#define Latch_Reset_Pin LL_GPIO_PIN_5
#define Latch_Reset_GPIO_Port GPIOG
#define MCU_ENABLE_Pin LL_GPIO_PIN_8
#define MCU_ENABLE_GPIO_Port GPIOC
#define MCU_ENABLE_Readback_Pin LL_GPIO_PIN_9
#define MCU_ENABLE_Readback_GPIO_Port GPIOC
#define AD2S_RES0_Pin LL_GPIO_PIN_8
#define AD2S_RES0_GPIO_Port GPIOA
#define AD2S_A0_Pin LL_GPIO_PIN_9
#define AD2S_A0_GPIO_Port GPIOA
#define CAN1_IND_Pin LL_GPIO_PIN_10
#define CAN1_IND_GPIO_Port GPIOA
#define VbusSense_DGTL_Pin LL_GPIO_PIN_11
#define VbusSense_DGTL_GPIO_Port GPIOC
#define AD2S_A1_Pin LL_GPIO_PIN_2
#define AD2S_A1_GPIO_Port GPIOD
#define AD2S_DOS_Pin LL_GPIO_PIN_3
#define AD2S_DOS_GPIO_Port GPIOD
#define AD2S_LOT_Pin LL_GPIO_PIN_4
#define AD2S_LOT_GPIO_Port GPIOD
#define AD2S_RESET_Pin LL_GPIO_PIN_5
#define AD2S_RESET_GPIO_Port GPIOD
#define DATA_DIR_Pin LL_GPIO_PIN_6
#define DATA_DIR_GPIO_Port GPIOD
#define AD2S_RES1_Pin LL_GPIO_PIN_6
#define AD2S_RES1_GPIO_Port GPIOB
#define AD2S_WR_FSYNC_Pin LL_GPIO_PIN_7
#define AD2S_WR_FSYNC_GPIO_Port GPIOB
#define AD2S_SAMPLE_Pin LL_GPIO_PIN_8
#define AD2S_SAMPLE_GPIO_Port GPIOB
#define IO_Select_Pin LL_GPIO_PIN_9
#define IO_Select_GPIO_Port GPIOB

/* USER CODE BEGIN Private defines */
typedef enum
{
	/* CAN Error*/
	CAN_OK			= 0,
	BUS_OFF			= 1,
}CAN_Error;

CAN_Error CAN_BusOFF_Reset();

extern SPI_HandleTypeDef hspi2;

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */

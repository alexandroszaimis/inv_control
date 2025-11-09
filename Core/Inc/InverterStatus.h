/*
 * ShutDown.h
 *
 */

#ifndef INC_INVERTERSTATUS_H_
#define INC_INVERTERSTATUS_H_

#include "Sensing.h"

#define ENABLE_GD() 		    LL_GPIO_SetOutputPin(MCU_ENABLE_GPIO_Port, MCU_ENABLE_Pin);
#define DISABLE_GD() 		    LL_GPIO_ResetOutputPin(MCU_ENABLE_GPIO_Port, MCU_ENABLE_Pin);
#define LATCHRESET_HIGH()		LL_GPIO_SetOutputPin(Latch_Reset_GPIO_Port, Latch_Reset_Pin);
#define LATCHRESET_LOW()		LL_GPIO_ResetOutputPin(Latch_Reset_GPIO_Port, Latch_Reset_Pin);
#define WCTDG_SET0_LOW()		LL_GPIO_ResetOutputPin(WTCHDG_SET0_GPIO_Port, WTCHDG_SET0_Pin);

#define RESET_PWM_A()			LL_GPIO_ResetOutputPin(GPIOE, GPIO_PIN_9);
#define RESET_PWM_AN()			LL_GPIO_ResetOutputPin(GPIOE, GPIO_PIN_8);
#define RESET_PWM_B()			LL_GPIO_ResetOutputPin(GPIOE, GPIO_PIN_11);
#define RESET_PWM_BN()			LL_GPIO_ResetOutputPin(GPIOE, GPIO_PIN_10);
#define RESET_PWM_C()			LL_GPIO_ResetOutputPin(GPIOE, GPIO_PIN_13);
#define RESET_PWM_CN()			LL_GPIO_ResetOutputPin(GPIOE, GPIO_PIN_12);

#define CAN_TIMEOUT             3000

extern TIM_HandleTypeDef htim1;

extern SPI_HandleTypeDef hspi1;

extern FDCAN_HandleTypeDef hfdcan1;

extern uint8_t usb_send_data_batch_flag;

/*----------------------------------------------------*/
void InverterInit(InvStatus *invstatus, foc_type_t *foc);

Errors_t Output_Status(Status_t status);

HW_Status_Types Hardware_Read_Status();

void InverterStatus(InvStatus *invstatus,  Supply *supply, foc_type_t *foc,IGBT_Temp *igbt_temp, Motor_Temp *motor_temp, Start *start, Pwr_Lim *pwrlim);

Errors_t MCU_Implausibilty_Check(InvStatus *invstatus);
Errors_t Phase_Polarity(InvStatus *invstatus, foc_type_t *foc);
Errors_t OCD(foc_type_t *foc);
Errors_t Short_Circuit_Detection(InvStatus *invstatus, foc_type_t *foc);
Errors_t CC_Watchdog(InvStatus * invstatus, foc_type_t *foc);
Errors_t MCUStatus();

Errors_t Comm_Watchdog(InvStatus *invstatus);

void Startup();

#endif /* INC_INVERTERSTATUS_H_ */

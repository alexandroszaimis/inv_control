/*
 * Sensing.h
 *
 *  Created on: Dec 30, 2023
 *      Author: alexa
 */

#ifndef INC_SENSING_H_
#define INC_SENSING_H_

#include "dtc.h"

#define ENABLE_ENC_FANS()		LL_GPIO_SetOutputPin(EnclosureFans_GPIO_Port, EnclosureFans_Pin);
#define DISABLE_ENC_FANS()		LL_GPIO_ResetOutputPin(EnclosureFans_GPIO_Port, EnclosureFans_Pin);

/*mcu manufacturer calibration values from reference manual*/
#define VREFINT_CAL		((uint16_t*)0x1FF1E860)		/*memory address 1FF1 E860 - 1FF1 E861, page 96 h723 datasheet*/
#define TS_CAL1			((uint16_t*)0x1FF1E820)		/*memory address 0x1FF1 E820 -0x1FF1 E821, page 181 h723 datasheet*/
#define TS_CAL2			((uint16_t*)0x1FF1E840)		/*memory address 0x1FF1 E840 - 0x1FF1 E841, page 181 h723 datasheet*/
#define TS_CAL1_TEMP	30.0
#define TS_CAL2_TEMP	130.0

extern uint32_t ADC2_FS;
extern uint32_t ADC3_FS;
extern Moving_avg Vdc_average;
extern Moving_avg vref_avg;
extern Moving_avg mov_avg_3V3;
extern Moving_avg mov_avg_5V0;
extern Moving_avg mov_avg_5V6;
extern Moving_avg mov_avg_12V0;
extern Moving_avg mov_avg_24V0;

void Temp_Init(Supply *supply, IGBT_Temp *igbt_temp, Motor_Temp *motor_temp);

Errors_t IGBT_Temp_sense(Supply *supply, IGBT_Temp *igbt_temp);

int16_t int16_binarySearch(int16_t arr[], int16_t left, int16_t right, int16_t x);

Errors_t Motor_Temp_sense(Supply *supply, Motor_Temp *motor_temp);

Errors_t Supply_sense(Supply *supply, Moving_avg *vref_avg);

Errors_t Vdc_sense(Supply *supply,  foc_type_t *foc, Moving_avg *Vdc_average);

Errors_t MCU_Temp_sense(Supply *supply);

void EnclosureFansControl(Supply *supply, IGBT_Temp *igbt_temp, uint8_t force_enable);

#endif /* INC_SENSING_H_ */

/*
 * Sensing.c
 *
 *  Created on: Dec 30, 2023
 *      Author: alexa
 */
#include "Sensing.h"

uint32_t Vdc_time, Vdc_tick, time_supp, tick_supp, time_igbt_temp, tick_igbt_temp, time_motor_temp, tick_motor_temp;

uint16_t duty_cycle;

Moving_avg Vdc_average;
Moving_avg vref_avg;
Moving_avg mov_avg_3V3;
Moving_avg mov_avg_5V0;
Moving_avg mov_avg_5V6;
Moving_avg mov_avg_24V0;
Moving_avg mov_avg_12V0;
Moving_avg mov_avg_24V0;
Moving_avg mov_avg_ambient_temp;
Moving_avg mov_avg_ambient_humidity;
Moving_avg mov_avg_igbt_temp;
Moving_avg mov_avg_motor_temp;
Moving_avg mov_avg_mcu_temp;

int32_t vref_arr[VREF_ARRAY_SIZE];
int32_t Vdc_arr[VDC_ARRAY_SIZE];
int32_t V3V3_arr[SUPPLY_ARRAY_SIZE], V5V0_arr[SUPPLY_ARRAY_SIZE], V5V6_arr[SUPPLY_ARRAY_SIZE], V12V0_arr[SUPPLY_ARRAY_SIZE], V24V0_arr[SUPPLY_ARRAY_SIZE];
int32_t amb_temp_arr[SUPPLY_ARRAY_SIZE], amb_hum_arr[SUPPLY_ARRAY_SIZE], igbt_temp_arr[IGBT_TEMP_ARRAY_SIZE], motor_temp_arr[MOTOR_TEMP_ARRAY_SIZE], mcu_temp_arr[SUPPLY_ARRAY_SIZE];
/*motor ptc sensor(KTY84-130) resistance values from -10deg to 150deg in 10deg steps*/
int16_t ptc_LUT[PTC_ARRAY_SIZE] = {460, 498, 538, 581, 626, 672, 722, 773, 826, 882, 940, 1000, 1062, 1127, 1194, 1262, 1334};

void Temp_Init(Supply *supply, IGBT_Temp *igbt_temp, Motor_Temp *motor_temp)
{
	/*IGBT Temp sense constants*/
	igbt_temp->NTC_B = 3433;
	igbt_temp->TEMP_25 = 25;
	igbt_temp->RESISTANCE_25 = 5000;
	igbt_temp->resistor = 8400;
	igbt_temp->iso_dcdc_vref = 5.22;

	Vdc_average.sample_number = VDC_ARRAY_SIZE;
	Vdc_average.array = Vdc_arr;
	vref_avg.sample_number = VREF_ARRAY_SIZE;
	vref_avg.array = vref_arr;
	mov_avg_3V3.sample_number = SUPPLY_ARRAY_SIZE;
	mov_avg_3V3.array = V3V3_arr;
	mov_avg_5V0.sample_number = SUPPLY_ARRAY_SIZE;
	mov_avg_5V0.array = V5V0_arr;
	mov_avg_5V6.sample_number = SUPPLY_ARRAY_SIZE;
	mov_avg_5V6.array = V5V6_arr;
	mov_avg_12V0.sample_number = SUPPLY_ARRAY_SIZE;
	mov_avg_12V0.array = V12V0_arr;
	mov_avg_24V0.sample_number = SUPPLY_ARRAY_SIZE;
	mov_avg_24V0.array = V24V0_arr;
	mov_avg_ambient_temp.sample_number = SUPPLY_ARRAY_SIZE;
	mov_avg_ambient_temp.array = amb_temp_arr;
	mov_avg_ambient_humidity.sample_number = SUPPLY_ARRAY_SIZE;
	mov_avg_ambient_humidity.array = amb_hum_arr;
	mov_avg_igbt_temp.sample_number = IGBT_TEMP_ARRAY_SIZE;
	mov_avg_igbt_temp.array = igbt_temp_arr;
	mov_avg_motor_temp.sample_number = MOTOR_TEMP_ARRAY_SIZE;
	mov_avg_motor_temp.array = motor_temp_arr;
	mov_avg_mcu_temp.sample_number = SUPPLY_ARRAY_SIZE;
	mov_avg_mcu_temp.array = mcu_temp_arr;
	/*Motor Temp sense constants*/
	motor_temp->resistor = 1500;

}
/* Runs continuously to monitor IGBT temperature */
Errors_t IGBT_Temp_sense(Supply *supply, IGBT_Temp *igbt_temp)
{
	time_igbt_temp = TIME_US() - tick_igbt_temp;
	if(time_igbt_temp > (ADC3_SAMPLE_TIME*1e3)){

		mov_avg_igbt_temp.value = adc_buf3[0];

		igbt_temp->ntc_voltage_int = Moving_Average(&mov_avg_igbt_temp);

		igbt_temp->ntc_voltage = (igbt_temp->ntc_voltage_int - ADC3_FS/2)*2.0*supply->vref/ADC3_FS;

		igbt_temp->ntc_resistance = igbt_temp->ntc_voltage * igbt_temp->resistor / (igbt_temp->iso_dcdc_vref - igbt_temp->ntc_voltage);
		igbt_temp->resistor_ratio = (float)igbt_temp->ntc_resistance / igbt_temp->RESISTANCE_25;
		igbt_temp->log_resistor = log(igbt_temp->resistor_ratio);

		igbt_temp->temp  = ((igbt_temp->TEMP_25 + 273.15) * igbt_temp->NTC_B) / (float)(igbt_temp->NTC_B + (igbt_temp->TEMP_25 + 273.15)*igbt_temp->log_resistor);
		igbt_temp->temp -= 273.15;

		if(igbt_temp->temp > settings.igbt_temp_max_thres){
			return IGBT_OVERTEMP;
		}
		tick_igbt_temp = TIME_US();
	}
	return INVERTER_OK;
}

Errors_t Motor_Temp_sense(Supply *supply, Motor_Temp *motor_temp)
{
	time_motor_temp = TIME_US() - tick_motor_temp;
	if(time_motor_temp > (ADC3_SAMPLE_TIME*1e3)){
		mov_avg_motor_temp.value = adc_buf3[1];

		uint16_t res_range;
		uint16_t high_res;
		uint16_t low_res;
		int16_t low_temp;
		float prcnt;

		motor_temp->ptc_voltage_int = Moving_Average(&mov_avg_motor_temp);
		motor_temp->ptc_voltage = -(motor_temp->ptc_voltage_int - ADC3_FS/2.0f)*2.0f*supply->vref/ADC3_FS;

		motor_temp->ptc_resistance = motor_temp->ptc_voltage * 2.0 * motor_temp->resistor/(supply->supply_3V3 - motor_temp->ptc_voltage);

		if(motor_temp->ptc_resistance > ptc_LUT[PTC_ARRAY_SIZE - 1]){
			motor_temp->temp = 150;
		}

		if(motor_temp->ptc_resistance < ptc_LUT[0]){
			motor_temp->temp = -10;
		}
		else{
			int8_t LUT_position = int16_binarySearch(ptc_LUT, 0, PTC_ARRAY_SIZE-1, motor_temp->ptc_resistance);

			low_res = ptc_LUT[LUT_position];
			high_res = ptc_LUT[LUT_position + 1];
			low_temp = (LUT_position - 1)*10;

			res_range = high_res - low_res;
			prcnt = (float)(motor_temp->ptc_resistance - low_res)/(float)res_range;
			motor_temp->temp = fabs(10.0f * prcnt + low_temp);
		}
		tick_motor_temp = TIME_US();
	}

	if(motor_temp->temp > settings.motor_temp_max_thres){
		return MOTOR_OVERTEMP;
	}

	return INVERTER_OK;
}
float vref_f32;
/* Runs continuously to monitor Low voltage levels */
Errors_t Supply_sense(Supply *supply, Moving_avg *vref_avg)
{
	time_supp = TIME_US() - tick_supp;

	if(time_supp > (ADC3_SAMPLE_TIME*1e3)){
		/* LV Supply Voltage Sensing*/

			vref_avg->value = adc_buf3[3];
			supply->vrefint = Moving_Average(vref_avg);
			uint16_t vref_cal = *VREFINT_CAL;
			supply->vref = 3.3 * (double)ADC3_FS/4096.0 * (double)vref_cal/(double)supply->vrefint;
			vref_f32 = supply->vref;

			mov_avg_3V3.value = adc_buf2[2];
			supply->supply_3V3 = (float)Moving_Average(&mov_avg_3V3)*2*supply->vref/ADC2_FS;

			mov_avg_5V0.value = adc_buf2[1];
			supply->supply_5V0 = (float)Moving_Average(&mov_avg_5V0)*2.92683f*supply->vref/ADC2_FS;

			mov_avg_5V6.value = adc_buf3[4];
			supply->supply_5V6 = (float)Moving_Average(&mov_avg_5V6)*2.92683f*supply->vref/ADC3_FS;

			mov_avg_12V0.value = adc_buf3[5];
			supply->supply_12V0 = (float)Moving_Average(&mov_avg_12V0)*8.3488372*supply->vref/ADC3_FS;

			mov_avg_24V0.value = adc_buf3[6];
			supply->supply_24V0 = (float)Moving_Average(&mov_avg_24V0)*13.3966942*supply->vref/ADC3_FS;

			mov_avg_ambient_temp.value = adc_buf3[7];
			supply->ambient_temp_voltage = (float)Moving_Average(&mov_avg_ambient_temp)*supply->vref/ADC3_FS;
			supply->ambient_temp = -60.625 + 206.25 * supply->ambient_temp_voltage/supply->supply_3V3;

			mov_avg_ambient_humidity.value = adc_buf3[8];
			supply->ambient_humidity_voltage = (float)Moving_Average(&mov_avg_ambient_humidity)*supply->vref/ADC3_FS;
			supply->ambient_humidity = -12.5 + 125 * supply->ambient_humidity_voltage/supply->supply_3V3;

			/*in case no humidity sensor is placed*/
			if(supply->ambient_temp < 0){
				supply->ambient_temp = 0;
				supply->ambient_humidity = 0;
			}

			if(supply->supply_24V0 < 15.0){
				return NO_LV_SUPPLY;
			}

			if(supply->vref > 3.4 || supply->vref < 3.1){
				return VREF_ERROR;
			}
			if(supply->supply_3V3 > 3.5 || supply->supply_3V3 < 2.9){
				return SUPPLY_3V3_ERROR;
			}
			if(supply->supply_5V0 > 5.4 || supply->supply_5V0 < 4.5){
				return SUPPLY_5V0_ERROR;
			}
			if(supply->supply_5V6 > 8.0 || supply->supply_5V6 < 4.5){
				return SUPPLY_5V6_ERROR;
			}
			if(supply->supply_12V0 > 13.0 || supply->supply_12V0 < 10.0){
				return SUPPLY_12V0_ERROR;
			}

		tick_supp = TIME_US();
	}
	return INVERTER_OK;
}

Errors_t Vdc_sense(Supply *supply,  foc_type_t *foc, Moving_avg *Vdc_average)
{
	Vdc_time = TIME_US() - Vdc_tick;
	if(TIME_US() < Vdc_tick){
		Vdc_time = 4294967296 - Vdc_tick + TIME_US();
	}

	if(Vdc_time > (ADC2_SAMPLE_TIME*1e3)){
		Vdc_tick = TIME_US();
		/* LV Supply Voltage Sensing*/
		Vdc_average->value = adc_buf2[0];
		supply->Vdc_adc = Moving_Average(Vdc_average);

		supply->Vdc_adc_voltage = (supply->Vdc_adc - ADC2_FS/2.0f)*2.0f*supply->vref/ADC2_FS - 0.00146;

		supply->Vdc = supply->Vdc_adc_voltage/0.0029479505595f;

		foc->Vdc = supply->Vdc;

		if(fabs(foc->Vdc) > foc->Vdc_max){
			foc->Vdc_max = fabs(foc->Vdc);
		}

		if(supply->Vdc < settings.undervoltage_thres){
			return UNDERVOLTAGE;
		}
		else if(supply->Vdc > settings.overvoltage_thres){
			return OVERVOLTAGE;
		}
	}
	return INVERTER_OK;
}

Errors_t MCU_Temp_sense(Supply *supply){

	mov_avg_mcu_temp.value = adc_buf3[2];

	uint16_t u16_mcu_temp_avg = (uint16_t)Moving_Average(&mov_avg_mcu_temp);

	uint16_t ts_cal1 = *TS_CAL1;
	uint16_t ts_cal2 = *TS_CAL2;

	if(ts_cal1 - ts_cal2)
		supply->mcu_temp = (TS_CAL2_TEMP - TS_CAL1_TEMP)/(ts_cal2 - ts_cal1) * (u16_mcu_temp_avg/16 - ts_cal1) + 30.0;

	else
		supply->mcu_temp = 0;

	if(supply->mcu_temp > settings.mcu_max_temp){
		return MCU_OVERTEMP;
	}

	return INVERTER_OK;
}

void EnclosureFansControl(Supply *supply, IGBT_Temp *igbt_temp, uint8_t force_enable){

	if((supply->Vdc > 60 || force_enable) && supply->ambient_humidity < 80){
		ENABLE_ENC_FANS();
	}

	else{
		DISABLE_ENC_FANS();
	}

}

// Function to perform binary search on a sorted array
int16_t int16_binarySearch(int16_t arr[], int16_t left, int16_t right, int16_t x) {
    int mid=0;

    while (left <= right) {

        mid = left + (right - left) / 2;

        // Check if x is present at mid
        if (arr[mid] == x)
            return mid;

        // If x greater, ignore left half
        if (arr[mid] < x)
            left = mid + 1;

        // If x is smaller, ignore right half
        else
            right = mid - 1;
    }

    if(arr[mid] > x){
        return mid-1;
    }
    // if we reach here, then element was not present
    return mid;
}

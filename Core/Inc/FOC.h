/*
 * FOC.h
 *
 */

#ifndef INC_FOC_H_
#define INC_FOC_H_

#include "EnDat.h"

extern double *Vref;
extern float vref_f32;
extern uint8_t mode;
extern float ph_advancing_coeff_out;
extern Start start;

extern void voltage_sat(ctrl_type_t *ctrl, ctrl_type_t *ctrl_6th);

extern motor_parameters_t mot_par;

extern CC_Output Vdq_output;
extern CC_Output Vdq_output_6th;

extern ma_pow2_u32_t ma1;
extern ma_pow2_u32_t ma2;
extern ma_pow2_u32_t ma3;

extern void CurrentControl();

extern void DTC_LUT_run(foc_type_t *foc);

extern Errors_t DTC_SVM_run(foc_type_t *foc);

extern Errors_t speed_control(ctrl_type_t *ctrl);

extern Errors_t foc_torque_control(ctrl_type_t *ctrl, mode_t mode);

extern void Spd_Controller_Gain_Calc(ctrl_type_t *ctrl);

extern Errors_t OCD(foc_type_t *foc);

extern void MCM(ctrl_type_t *ctrl);

extern void MSCVM(ctrl_type_t *ctrl);

void measure_Rs();

void adc_offset_calibration();

Errors_t FOC_Run();



void fast_loop(ctrl_type_t *ctrl);

void slow_loop(ctrl_type_t *ctrl);

/* FOC Functionalities */
void Inverter_FOC_Init(foc_type_t *foc);

Errors_t FOC_Clarke_Park_transform(foc_type_t *foc);

Errors_t ClarkeParkInverse(foc_type_t *foc);

Errors_t v_f_control(foc_type_t *foc);

int32_t Moving_Average(Moving_avg *mov_avg);

void cl_delay(uint32_t del);

#endif /* INC_FOC_H_ */

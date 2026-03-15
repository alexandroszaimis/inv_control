#ifndef CONTROLLER_H
#define CONTROLLER_H

#include "InverterStatus.h"
#include "delta_lut_generated.h"

extern float Ls;
extern float LM;

extern LimitersState_t limiter_status;

extern motor_parameters_t mot_par;

extern void voltage_sat(ctrl_type_t *ctrl, ctrl_type_t *ctrl_6th);

void voltage_sat(ctrl_type_t *ctrl, ctrl_type_t *ctrl_6th);

void CC_Controller_Init(ctrl_type_t *ctrl, motor_parameters_t *mot_par);
void CC_Controller_Update(ctrl_type_t *ctrl);

void FW_Controller_Init(ctrl_type_t *ctrl);
I_Output FW_Controller_Update(ctrl_type_t *ctrl, float Iq_ref_fw, float Id_nom, float Id_min);

void Spd_Controller_Gain_Calc(ctrl_type_t *ctrl);

Errors_t GD_Enable(InvStatus *invstatus, Pwr_Lim *pwrlim, Start_t status);

Errors_t speed_control(ctrl_type_t *ctrl);

Errors_t foc_torque_control(ctrl_type_t *ctrl, mode_t mode);

void MCM(ctrl_type_t *ctrl);

void MSCVM(ctrl_type_t *ctrl);

void cl_delay(uint32_t del);

void Input_ramp(ctrl_type_t *ctrl, float request, float slew_rate, float *output, float ts);

double max(double num1, double num2);

double min(double num1, double num2);

#endif

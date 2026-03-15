/*
 * types.c
 *
 *  Created on: Jul 29, 2025
 *      Author: alex
 */
#include "types.h"

EnDat	   endat;
IGBT_Temp  igbt_temp;
Motor_Temp motor_temp;
Supply     supply;
LimitersState_t limiter_status;
InvStatus  invstatus;
foc_type_t foc_out;
Inv_Error_Handler error_handler;
Pwr_Lim    pwrlim;
ctrl_type_t ctrl;
ctrl_type_t ctrl_6th;
I2t i2t;
Limiters lim;

mode_t control_mode_actual;
mode_t control_mode_command;

settings_t settings;
sett_control_t sett_control;

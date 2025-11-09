/*
 * Limiters.h
 *
 *  Created on: Apr 6, 2024
 *      Author: alexa
 */

#ifndef INC_LIMITERS_H_
#define INC_LIMITERS_H_

#include "Controller.h"

float I2t_Limiter(ctrl_type_t *ctrl, foc_type_t *foc, I2t *I2t);

void Temp_Limiter_Init(ctrl_type_t *ctrl,  foc_type_t *foc, IGBT_Temp *igbt_temp);
float Temp_Limiter(Temp_Limiter_Struct *temp, float temperature);

float StallLimiter(foc_type_t *foc);

Limiter_Set SetLimiters(ctrl_type_t *ctrl, Limiters *lim, Pwr_Lim *pwrlim,  I2t *I2t, float igbt_temp, float motor_temp);

I_Lim PowerLimiter(Pwr_Lim *pwrlim, ctrl_type_t *ctrl, foc_type_t *foc);
Errors_t Power_Monitoring(Pwr_Lim *pwrlim, foc_type_t *foc);

#endif /* INC_LIMITERS_H_ */

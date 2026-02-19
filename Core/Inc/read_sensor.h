/*
 * read_sensor.h
 *
 *  Created on: Feb 19, 2026
 *      Author: alex
 */

#ifndef INC_READ_SENSOR_H_
#define INC_READ_SENSOR_H_

#include "FOC.h"

extern CC_Output CC_Controller_Update(ctrl_type_t *ctrl);
Errors_t read_encoder(foc_type_t *foc);
Errors_t resolver_learn(foc_type_t *foc);
extern uint8_t save_offset_buf_flag;
extern uint8_t load_offset_buf_flag;
extern int16_t offset_buf[OFFSET_BUF_SIZE];


#endif /* INC_READ_SENSOR_H_ */

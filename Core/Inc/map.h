/*
 * MAP.H
 *
 *  Created on: May 21, 2024
 *      Author: alexa
 */

#ifndef INC_MAP_H_
#define INC_MAP_H_

#include "serial.h"

#define MAP_SIZE 617

extern uint8_t apps[MAP_SIZE];

extern uint32_t mseconds[MAP_SIZE];

extern uint16_t motorrpm[MAP_SIZE];

int16_t map_update(uint8_t run_flag, uint8_t total_reps);

#endif /* INC_MAP_H_ */

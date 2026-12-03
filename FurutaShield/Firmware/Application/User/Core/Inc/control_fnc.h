/*
 * control_fnc.h
 *
 *  Created on: 3. 6. 2026
 *      Author: ocuap
 */

#ifndef APPLICATION_USER_CORE_INC_CONTROL_FNC_H_
#define APPLICATION_USER_CORE_INC_CONTROL_FNC_H_

#include "furuta.h"

float sat(float u, float umax, float umin);
float controller(FurutaState x);
void step();
uint32_t Control_GetLastPrintTimeUs(void);

#endif /* APPLICATION_USER_CORE_INC_CONTROL_FNC_H_ */

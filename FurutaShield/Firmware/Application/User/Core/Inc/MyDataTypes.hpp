/*
 * MyDataTyps.hpp
 *
 *  Created on: 10.03.2026
 *      Author: Jörg Fischer
 */

#ifndef USER_CODE_INC_MYDATATYPES_HPP_
#define USER_CODE_INC_MYDATATYPES_HPP_

typedef float f32_t;

typedef struct {
    f32_t theta0;
    f32_t dtheta0;
    f32_t theta1;
    f32_t dtheta1;
} plantState;

#endif /* USER_CODE_INC_MYDATATYPES_HPP_ */

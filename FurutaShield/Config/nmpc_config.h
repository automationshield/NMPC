#pragma once
#include "nmpc_parameters.h"

/* Estimator used for feedback: 1 = EKF, 2 = MHE. */
#ifndef NMPC_ESTIMATOR
#define NMPC_ESTIMATOR 1
#endif
#define DEF_STATE_ESTIMATOR NMPC_ESTIMATOR

/* Must match the four-state NMPC export in Firmware/acados_generated/mpc. */
#define DEF_NMPC_HORIZON 10
#define DEF_NMPC_QP_PROFILE 0 /* full-condensing HPIPM */
#define DEF_NMPC_QP_ITER_MAX 10
#define DEF_NMPC_INTEGRATION_STEPS 4
#define DEF_NMPC_EXACT_HESSIAN 1

/* Default experiment: hold the arm at the reference angle in radians. */
#define DEF_ARM_REFERENCE_FROM_POT 0
#define DEF_ARM_REFERENCE_SEQUENCE 0
#define DEF_ARM_REFERENCE_RAD 0.0f

#define _PRINTOUT _PRINT_DIAGNOSTICS

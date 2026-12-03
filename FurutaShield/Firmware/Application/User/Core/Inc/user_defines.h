/*
 * user_defines.h
 *
 *  Created on: 1. 6. 2026
 *      Author: ocuap
 */

#ifndef USER_DEFINES_H_
#define USER_DEFINES_H_

/* Print levels, do not modify this!! */
#define _PRINT_NONE 0   // no printout
#define _PRINT_LOW 1    // prints reference, outputs and input
#define _PRINT_MEDIUM 2 // prints reference, states and input
#define _PRINT_HIGH 3   // prints reference, states, input and step cpu time
#define _PRINT_IDENT 4
#define _PRINT_TIME                                                                                \
    5 // cpu time of full control step, state estimate, control input, if def ACADOS also preparation
#define _PRINT_DIAGNOSTICS 6  // reference, states, solver status and timing
#define _PRINT_MODEL_REPLAY 7 // every control sample, for model validation

// prints states, input, QP status, iter, cputime and qpOASES output

/* select print level */
#ifndef _PRINTOUT
#define _PRINTOUT _PRINT_MODEL_REPLAY
#endif
#define DEF_DIAGNOSTICS_DECIMATION 5U // 10 Hz output with a 50 Hz control loop

/* ===================== Controller ===================== */
#define ACADOS /* This repository provides the acados NMPC example only. */

/* Dedicated raw free-decay measurement, bypasses control and all observers. */
#ifndef DEF_DIAGNOSTIC_FREE_DECAY
#define DEF_DIAGNOSTIC_FREE_DECAY 0
#endif

/* Arm position reference [rad], shared by NMPC and serial diagnostics. */
#ifndef DEF_ARM_REFERENCE_RAD
#define DEF_ARM_REFERENCE_RAD 0.0f
#endif
#ifndef DEF_ARM_REFERENCE_SEQUENCE
#define DEF_ARM_REFERENCE_SEQUENCE 0
#endif
#ifndef DEF_ARM_REFERENCE_PATTERN
#define DEF_ARM_REFERENCE_PATTERN 0 // 0: Arduino EMPC sequence; 1: bipolar +/-pi/2 rad
#endif
#ifndef DEF_ARM_REFERENCE_FROM_POT
#define DEF_ARM_REFERENCE_FROM_POT 1
#endif
#define DEF_ARM_POT_RANGE_RAD 0.5f
#define DEF_ARM_REFERENCE_SLEW 0.2f // rad/s
/* Preserve swing-up regularization; avoid excessive RTI damping near upright. */
#ifndef DEF_NMPC_SWING_REG_EPSILON
#define DEF_NMPC_SWING_REG_EPSILON 0.1
#endif
#ifndef DEF_NMPC_STAB_REG_EPSILON
#define DEF_NMPC_STAB_REG_EPSILON 0.03
#endif

/* Select the state sent to the controller. Change only this selector. */
#define ESTIMATOR_FD 0
#define ESTIMATOR_EKF 1
#define ESTIMATOR_MHE 2
#ifndef DEF_STATE_ESTIMATOR
#define DEF_STATE_ESTIMATOR ESTIMATOR_EKF
#endif
/* Optional comparison: also compute the other observers. Normally leave at 0. */
#ifndef DEF_ESTIMATOR_COMPARE
#define DEF_ESTIMATOR_COMPARE 0
#endif
#define DEF_MHE_BOOT_BENCHMARK 0
#ifndef DEF_MHE_PHASE_TIMING
#define DEF_MHE_PHASE_TIMING 0
#endif
#ifndef DEF_MHE_COMPACT_OUTPUT
#define DEF_MHE_COMPACT_OUTPUT 0
#endif
#if DEF_MHE_COMPACT_OUTPUT && !DEF_MHE_PHASE_TIMING
#error "Compact MHE output requires MHE phase timing"
#endif
#if DEF_STATE_ESTIMATOR != ESTIMATOR_FD && DEF_STATE_ESTIMATOR != ESTIMATOR_EKF &&                 \
    DEF_STATE_ESTIMATOR != ESTIMATOR_MHE
#error "Invalid DEF_STATE_ESTIMATOR"
#endif
/* MHE remains independent; optional diagnostic EKF never feeds MHE or control. */
#ifndef DEF_MHE_COMPARE_EKF
#define DEF_MHE_COMPARE_EKF 0
#endif
#if DEF_MHE_COMPARE_EKF && DEF_STATE_ESTIMATOR != ESTIMATOR_MHE
#error "Diagnostic EKF with MHE requires MHE as selected controller observer"
#endif
#define DEF_EKF_ENABLED                                                                            \
    (DEF_STATE_ESTIMATOR == ESTIMATOR_EKF ||                                                       \
     (DEF_STATE_ESTIMATOR == ESTIMATOR_FD && DEF_ESTIMATOR_COMPARE) || DEF_MHE_COMPARE_EKF)
#define DEF_MHE_ENABLED (DEF_STATE_ESTIMATOR == ESTIMATOR_MHE || DEF_ESTIMATOR_COMPARE)
#define DEF_MHE_SHADOW (DEF_ESTIMATOR_COMPARE && DEF_STATE_ESTIMATOR != ESTIMATOR_MHE)
/* Based on the measured H753ZI replay max ~3503 us, with margin.
 * Reserve serial output too; skip the shadow solve if the step is already late. */
#define DEF_MHE_BUDGET_US 4200U
#define DEF_MHE_OUTPUT_RESERVE_US 3600U
#ifndef DEF_EKF_ARM_ACCEL_SIGMA
#define DEF_EKF_ARM_ACCEL_SIGMA 2.0f
#endif
#ifndef DEF_EKF_PEND_ACCEL_SIGMA
#define DEF_EKF_PEND_ACCEL_SIGMA 2.0f
#endif
#ifndef DEF_EKF_SWING_ACCEL_SIGMA
#define DEF_EKF_SWING_ACCEL_SIGMA 40.0f
#endif
#ifndef DEF_EKF_ARM_MEAS_SIGMA_RAD
#define DEF_EKF_ARM_MEAS_SIGMA_RAD 0.0004f
#endif
#ifndef DEF_EKF_PEND_MEAS_SIGMA_RAD
#define DEF_EKF_PEND_MEAS_SIGMA_RAD 0.0024f
#endif
/* Independent MHE weights and a weak startup arrival prior. */
#ifndef DEF_MHE_ARM_ACCEL_SIGMA
#define DEF_MHE_ARM_ACCEL_SIGMA 2.0
#endif
#ifndef DEF_MHE_PEND_ACCEL_SIGMA
#define DEF_MHE_PEND_ACCEL_SIGMA 2.0
#endif
#ifndef DEF_MHE_SWING_ACCEL_SIGMA
#define DEF_MHE_SWING_ACCEL_SIGMA 40.0
#endif
#ifndef DEF_MHE_ARM_MEAS_SIGMA_RAD
#define DEF_MHE_ARM_MEAS_SIGMA_RAD 0.0004
#endif
#ifndef DEF_MHE_PEND_MEAS_SIGMA_RAD
#define DEF_MHE_PEND_MEAS_SIGMA_RAD 0.0024
#endif
#define DEF_MHE_INITIAL_ANGLE_SIGMA 1.0
#define DEF_MHE_INITIAL_RATE_SIGMA 10.0

/* Calibrate with the pendulum freely hanging and stationary. */
#define DEF_CALIBRATION_SAMPLES 200U
#define DEF_CALIBRATION_INTERVAL_MS 5U
#define DEF_CALIBRATION_ATTEMPTS 5U
#define DEF_CALIBRATION_MAX_SPAN_RAD 0.010f
#define DEF_CALIBRATION_MAX_DRIFT_RAD 0.003f
/* Subtract only an independently measured sensor bias; never infer it
 * automatically from the controlled upright angle. */
#define DEF_PENDULUM_ZERO_TRIM_RAD 0.0f

/* ===================== Furuta physical constants ===================== */

#define DEF_m2 0.0075      // pendulum mass [kg]
#define DEF_l 0.11         // pendulum length [m]
#define DEF_lg 0.11        // distance from the pivot to the CoG [m]
#define DEF_b 0.069        // friction coefficient []
#define DEF_g 9.81         // gravitational acceleration [ms-2]
#define DEF_Eup 0.00183447 // potential energy at upright position

// ===================== Sampling =====================

#define DEF_TREG 0.02f // Sampling period [s]: 20 ms

// ===================== State dimensions =====================

#define DEF_NX 4
#define DEF_NY 2

// ===================== Swing-up constants =====================

#define DEF_SWING2STAB (M_PI / 10.0f) //
#define DEF_AMAX_SU (3.0f * M_PI / 4.0f)
#define DEF_WMAX_SU 100.0f

#define DEF_k1 15.5 // ksu - swingup constat
#define DEF_k2 9.5  // kcw - swingup constat
#define DEF_k3 8.0  // kvw - swingup constat
#define DEF_k4 3.5  // kem - swingup constat
#define DEF_k5 1.05 // n - swingup constat

#if (defined(LQ) ? 1 : 0) + (defined(MPC) ? 1 : 0) + (defined(ACADOS) ? 1 : 0) != 1
#error "Define exactly one controller type: LQ, MPC, or ACADOS."
#endif

#if !defined(LQ) && !defined(MPC) && !defined(ACADOS)
#error No controller type selected. Please enable one controller type.
#endif

#if defined(MPC) && (!defined(MPC_qproblem) || !defined(MPC_qproblemB))
#error "Define MPC_qproblem or MPC_qproblemB to for linear MPC"
#endif

#endif /* USER_DEFINES_H_ */

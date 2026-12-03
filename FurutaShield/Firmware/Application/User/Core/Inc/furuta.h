/*
 * furuta.h
 *
 *  Created on: 31. 5. 2026
 *      Author: ocuap
 */

#ifndef FURUTA_H
#define FURUTA_H

#include "main.h"
#include <stdint.h>

/* ===================== AS5600 ===================== */

/* Probe both supported 7-bit encoder addresses. */
#define AS5600_ADDR_1 0x36
#define AS5600_ADDR_2 0x40

#define ANGLE_REG_MSB 0x0E
#define ANGLE_REG_LSB 0x0F

/* ===================== Stepper / DRV8825 ===================== */

/* A 200-step motor at 1/32 microstepping takes 6400 STEP pulses per revolution. */
#define MOTOR_FULL_STEPS_PER_REV 200.0f
#define MICROSTEPPING 32.0f
#define STEPS_PER_REV (MOTOR_FULL_STEPS_PER_REV * MICROSTEPPING)

/* Divide by angular speed in rad/s to obtain the step period in microseconds. */
#define MOTOR_CON_US ((2.0f * M_PI * 1000000.0f) / STEPS_PER_REV)

/* STEP pulse period limits in microseconds. */
#define STEP_PERIOD_MIN_US 10.0f
#define STEP_PERIOD_MAX_US 981000.0f

/* Time step for converting the commanded acceleration to angular velocity. */
#define ACTUATOR_TS_MS 20.0f

/* Commands at or above this value stop the motor. */
#define ACTUATOR_STOP_CMD 5000.0f

/* ===================== TIM1 PWM ===================== */

/* Timer counter frequency used to convert pulse periods into ARR ticks. */
#define TIM1_TICK_HZ 1000000.0f

/* ===================== Driver enable ===================== */

/* The DRV8825 enable input is active low. */
#define MOTOR_ENABLE_STATE LOW
#define MOTOR_DISABLE_STATE HIGH

/* ===================== State types ===================== */

typedef struct {
    float theta0; // arm angle [rad]
    float theta1; // pendulum angle [rad]
} FurutaPosition;

typedef struct {
    float theta0;     // arm angle [rad]
    float theta0_dot; // arm angular velocity [rad/s]
    float theta1;     // pendulum angle [rad]
    float theta1_dot; // pendulum angular velocity [rad/s]
} FurutaState;

/* ===================== Global functions ===================== */

void Furuta_Init(void);
uint8_t furutaInitData(void);

void actuatorWrite(float u);
void actuatorStop(void);
void actuatorHold(void); // no STEP pulses; energized driver holds arm stationary
float Furuta_GetMotorSpeedCommand(void);
float Furuta_GetPulseSpeed(void); // speed represented by PWM; not an independent encoder
uint8_t Furuta_IsSensorValid(void);

FurutaPosition sensorRead(void);
uint32_t Furuta_GetSensorReadCycles(void);
FurutaState stateEstimate(float Ts);
FurutaState Furuta_GetRawStateEstimate(void);
FurutaState Furuta_GetEKFStateEstimate(void);
uint32_t Furuta_GetEKFTimeUs(void);
void Furuta_RunMHE(void);
uint32_t Furuta_GetMHETimeUs(void);
uint32_t Furuta_GetMHEMaxTimeUs(void);

void Furuta_OnTimerElapsed(TIM_HandleTypeDef *htim);

uint8_t Furuta_Calibrate(void); // returns 1 only after a stationary valid window
void Furuta_SetSensorOffset(float offset);
float Furuta_GetSensorOffset(void);

uint8_t Furuta_IsSensorFound(void);
uint8_t Furuta_GetSensorAddress(void);

float wrapToPi(float angle);
int sign(float x);

extern volatile int32_t step_count;

#endif /* FURUTA_H_ */

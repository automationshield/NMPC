/*
 * control_fnc.c
 *
 *  Created on: 3. 6. 2026
 *      Author: ocuap
 */
#include "control_fnc.h"
#include "user_defines.h"
#include "arduino_wrapper.h"
#include "tim.h"
#include "i2c.h"
#include "arm_reference.h"
#include "nmpc_qp_config.h"
#include "furuta_mhe.h"

#include <math.h>
#include <stdint.h>
#include <stdbool.h>

#include "furuta_acados.h"

static float xr = DEF_ARM_REFERENCE_RAD;

float R[] = {0.0, 0.4, 0.0, -0.6, 0.0, 0.6, 0.0}; // Reference trajectory for MANUAL 0
int T = 600;                                      // Section length
int i = 0;                                        // Section counter
unsigned long k = 0;                              // Sample index
const int stop = 5000;
bool STOP = 0;

uint32_t t0 = 0;
uint32_t t1 = 0;
uint32_t t2 = 0;
uint32_t ts = 0;
uint32_t tu = 0;
uint32_t tp = 0;
uint32_t te = 0;
static uint32_t previous_step_cycles = 0;
static uint32_t max_step_cycles = 0;
static uint32_t previous_start_cycles = 0;
static uint32_t start_interval_cycles = 0;
static uint32_t last_print_us;
typedef struct {
    double reference_us, sensor_us, observer_us, feedback_us, actuator_us;
    double preparation_us, shadow_us, output_us, total_us;
    uint32_t sample, valid, bytes;
    int cost_mode;
} ControlStepMetrics;
static ControlStepMetrics completed_step;
static uint32_t step_sample, output_frame_bytes;
static double cyclesToUsDouble(uint32_t cycles) {
    return (double)cycles * 1000000.0 / (double)SystemCoreClock;
}
uint32_t Control_GetLastPrintTimeUs(void) {
    return last_print_us;
}

static uint32_t cyclesToUs(uint32_t cycles) {
    return cycles / (SystemCoreClock / 1000000U);
}

//float input_u = 0;

/**
 * @brief  Handles the console printing options
 * @param  None.
 *
 * @note	userDefines.h provides more information on the printing options
 * 		and selection.
 * @retval None
 */
void printout(FurutaState x, float inp) {

#if _PRINTOUT == _PRINT_NONE

    (void)x;

#elif _PRINTOUT == _PRINT_LOW

    Serial_print(xr);
    Serial_print(" ");
    Serial_print(x.theta0);
    Serial_print(" ");
    Serial_print(x.theta1);
    Serial_print(" ");
    Serial_println(inp);

#elif _PRINTOUT == _PRINT_MEDIUM

    Serial_print(xr);
    Serial_print(" ");
    Serial_print(x.theta0);
    Serial_print(" ");
    Serial_print(x.theta0_dot);
    Serial_print(" ");
    Serial_print(x.theta1);
    Serial_print(" ");
    Serial_print(x.theta1_dot);
    Serial_print(" ");
    Serial_println(inp);

#elif _PRINTOUT == _PRINT_HIGH

    Serial_print(xr);
    Serial_print(" ");
    Serial_print(x.theta0);
    Serial_print(" ");
    Serial_print(x.theta0_dot);
    Serial_print(" ");
    Serial_print(x.theta1);
    Serial_print(" ");
    Serial_print(x.theta1_dot);
    Serial_print(" ");
    Serial_print(inp);
    Serial_print(" ");
    Serial_println(t2 - t0);

#elif _PRINTOUT == _PRINT_IDENT

    Serial_print(x.theta0);
    Serial_print(" ");
    Serial_print(x.theta1);
    Serial_print(" ");
    Serial_println(inp);

#elif _PRINTOUT == _PRINT_TIME

    Serial_print(te - t0);
    Serial_print(" ");
    Serial_print(ts - t0);
    Serial_print(" ");
    Serial_print(tu - t1);
    Serial_print(" ");
    Serial_print(tp - t2);
    Serial_println("");

#elif _PRINTOUT == _PRINT_DIAGNOSTICS

    static uint32_t sample = 0;
    if ((sample++ % DEF_DIAGNOSTICS_DECIMATION) != 0U)
        return;

    Serial_print(ArmReference_Get());
    Serial_print(" ");
    Serial_print(x.theta0);
    Serial_print(" ");
    Serial_print(x.theta0_dot);
    Serial_print(" ");
    Serial_print(x.theta1);
    Serial_print(" ");
    Serial_print(x.theta1_dot);
    Serial_print(" ");
    Serial_print(inp);
    Serial_print(" ");
    Serial_printInt(FurutaAcados_GetFeedbackStatus());
    Serial_print(" ");
    Serial_printInt(FurutaAcados_GetPreparationStatus());
    Serial_print(" ");
    Serial_printInt(FurutaAcados_GetCostMode());
    Serial_print(" ");
    Serial_printUInt(cyclesToUs(ts - t0));
    Serial_print(" ");
    Serial_printUInt(cyclesToUs(tu - t1));
    Serial_print(" ");
    Serial_printUInt(cyclesToUs(tp - t2));
    Serial_print(" ");
    Serial_printUInt(cyclesToUs(previous_step_cycles));
    Serial_print(" ");
    Serial_printUInt(cyclesToUs(max_step_cycles));
    Serial_print(" ");
    Serial_printUInt(cyclesToUs(start_interval_cycles));
    Serial_print(" ");
    Serial_printUInt(ArmReference_Raw());
    Serial_print(" ");
    Serial_printInt(ArmReference_Valid());
    Serial_print(" ");
    Serial_print(ArmReference_Target());
    Serial_printStr("\r\n");

#elif _PRINTOUT == _PRINT_MODEL_REPLAY

    Serial_beginFrame();
    static uint32_t replay_sample = 0;
    const FurutaState raw = Furuta_GetRawStateEstimate();
    const FurutaState ekf = Furuta_GetEKFStateEstimate();
    Serial_printUInt(replay_sample++);
    Serial_print(" ");
    Serial_printUInt(cyclesToUs(start_interval_cycles));
    Serial_print(" ");
    Serial_printFloat(raw.theta0, 6);
    Serial_print(" ");
    Serial_printFloat(raw.theta0_dot, 6);
    Serial_print(" ");
    Serial_printFloat(raw.theta1, 6);
    Serial_print(" ");
    Serial_printFloat(raw.theta1_dot, 6);
    Serial_print(" ");
    Serial_printFloat(inp, 6);
    Serial_print(" ");
    Serial_printFloat(ArmReference_Get(), 6);
    Serial_print(" ");
    Serial_printUInt(cyclesToUs(t2 - ts));
    Serial_print(" ");
    Serial_printInt(FurutaAcados_GetFeedbackStatus());
    Serial_print(" ");
    Serial_printInt(FurutaAcados_GetPreparationStatus());
    Serial_print(" ");
    Serial_printUInt(cyclesToUs(previous_step_cycles));
    Serial_print(" ");
    Serial_printFloat(Furuta_GetMotorSpeedCommand(), 6);
    Serial_print(" ");
    Serial_printFloat(Furuta_GetPulseSpeed(), 6);
    Serial_print(" ");
    Serial_printFloat(ekf.theta0, 6);
    Serial_print(" ");
    Serial_printFloat(ekf.theta0_dot, 6);
    Serial_print(" ");
    Serial_printFloat(ekf.theta1, 6);
    Serial_print(" ");
    Serial_printFloat(ekf.theta1_dot, 6);
    Serial_print(" ");
    Serial_printUInt(Furuta_GetEKFTimeUs());
    double mhe_state[4];
    FurutaMHE_GetState(mhe_state);
    for (int j = 0; j < 4; ++j) {
        Serial_print(" ");
        Serial_printFloat((float)mhe_state[j], 6);
    }
    Serial_print(" ");
    Serial_printInt(FurutaMHE_GetStatus());
    Serial_print(" ");
    Serial_printUInt(Furuta_GetMHETimeUs());
    Serial_print(" ");
    Serial_printUInt(Furuta_GetMHEMaxTimeUs());
    Serial_print(" ");
    Serial_printUInt(Serial_droppedFrames());
    Serial_printStr("\r\n");
    const int frame_result = Serial_endFrame();
    output_frame_bytes = frame_result > 0 ? (uint32_t)frame_result : 0;

#elif _PRINTOUT == _PRINT_U

    Serial_println(inp);
#else

#error No printing mode is set.

#endif
}

float safety(float u) {
    u = sat(u, NMPC_INPUT_LIMIT, -NMPC_INPUT_LIMIT);

    if (isnan(u)) {
        u = 0.0f;
        STOP = true;
    }

    return u;
}

float controller(FurutaState x) {
    return FurutaAcados_Feedback(x);
}

float computeInput(FurutaState x) {

    return controller(x);
}

void step(void) {
    t0 = DWT->CYCCNT;
    ControlStepMetrics active_step = {0};
    start_interval_cycles = previous_start_cycles ? t0 - previous_start_cycles : 0U;
    previous_start_cycles = t0;
    ArmReference_Update(FurutaAcados_GetCostMode() == 1);
    xr = ArmReference_Get();
    float input_u = 0;
    const uint32_t estimate_start = DWT->CYCCNT;
    active_step.reference_us = cyclesToUsDouble(estimate_start - t0);
    FurutaState x = stateEstimate(DEF_TREG);
    ts = DWT->CYCCNT;
    active_step.sensor_us = cyclesToUsDouble(Furuta_GetSensorReadCycles());
    active_step.observer_us = cyclesToUsDouble(ts - estimate_start) - active_step.sensor_us;

    if (fabsf(x.theta0) >= NMPC_ARM_LIMIT) {
        actuatorStop();
        Serial_println("arm angle too big");
        delay(20);
        return;
    }

    t1 = DWT->CYCCNT;
    input_u = computeInput(x);
    tu = DWT->CYCCNT;
    active_step.feedback_us = cyclesToUsDouble(tu - t1);

    input_u = safety(input_u);

    actuatorWrite(input_u);

    t2 = DWT->CYCCNT;
    active_step.actuator_us = cyclesToUsDouble(t2 - tu);
    active_step.cost_mode = FurutaAcados_GetCostMode();
    const uint32_t preparation_start = DWT->CYCCNT;
    FurutaAcados_Preparation(x);
    tp = DWT->CYCCNT;
    active_step.preparation_us = cyclesToUsDouble(tp - preparation_start);
    const uint32_t shadow_start = DWT->CYCCNT;
    const uint32_t print_start = DWT->CYCCNT;
    active_step.shadow_us = cyclesToUsDouble(print_start - shadow_start);
    printout(x, input_u);
    te = DWT->CYCCNT;
    last_print_us = cyclesToUs(te - print_start);
    active_step.output_us = cyclesToUsDouble(te - print_start);
    active_step.total_us = cyclesToUsDouble(te - t0);
    active_step.sample = step_sample++;
    active_step.valid = 1;
    active_step.bytes = output_frame_bytes;
    completed_step = active_step;
    previous_step_cycles = te - t0;
    if (previous_step_cycles > max_step_cycles)
        max_step_cycles = previous_step_cycles;
}

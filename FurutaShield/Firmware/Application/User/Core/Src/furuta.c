/*
 * furuta.c
 *
 *  Created on: 31. 5. 2026
 *      Author: ocuap
 */

#include "furuta.h"
#include "user_defines.h"
#include "arduino_wrapper.h"
#include "tim.h"
#include "i2c.h"
#if DEF_EKF_ENABLED
#include "furuta_ekf.h"
#endif
#include "furuta_mhe.h"

#include <math.h>
#include <stdint.h>
#include <stdlib.h>
#include <stdbool.h>

/* Driver and estimator state */

volatile int32_t step_count = 0;

static float sensor_offset = 0.0f;

static int quad = 1;
static int prevquad = 1;
static int turn = 0;
static uint8_t first_angle_read = 1;

static uint8_t as5600_addr = AS5600_ADDR_1;
static uint8_t as5600_found = 0;
static uint8_t last_sensor_read_ok = 0;

static float motor_w = 0.0f;
static float motor_wprev = 0.0f;
static float motor_accel_command = 0.0f;
#if DEF_EKF_ENABLED
static FurutaEKF state_filter;
#endif
static FurutaState raw_state;
static FurutaState ekf_state;
static uint32_t ekf_cycles;
static uint32_t mhe_us, mhe_max_us;

// ====== Energy-based swing-up components ======
float E0 = 0.00183447;
float E;
float usu, uq, udq, ue;

float Ksu, Kq, Kdq, Ke, eta;

float wmax = 100.0;
float amax = (3.0 * M_PI / 4.0);
float mp = 0.0075;
float lp = 0.11;

float Ksu_uart = 0.0f;
float Kq_uart = 0.0f;
float Kdq_uart = 0.0f;
float Ke_uart = 0.0f;
float eta_uart = 0.0f;

uint8_t furuta_data_ready = 0;

/* ===================== Help Functions ===================== */

float sat(float u, float umax, float umin) {
    return (u > umax ? umax : (u < umin ? umin : u));
}

int sign(float x) {
    if (x > 0.0f) {
        return 1;
    }

    if (x < 0.0f) {
        return -1;
    }

    return 0;
}

static int getQuadrant(float angle) {
    if (angle >= 0.0f && angle < M_PI / 2.0f) {
        return 1;
    } else if (angle >= M_PI / 2.0f && angle < M_PI) {
        return 2;
    } else if (angle >= M_PI && angle < 3.0f * M_PI / 2.0f) {
        return 3;
    } else {
        return 4;
    }
}

static void printHexAddress(uint8_t addr) {
    const char hex[] = "0123456789ABCDEF";
    char buf[5];

    buf[0] = '0';
    buf[1] = 'x';
    buf[2] = hex[(addr >> 4) & 0x0F];
    buf[3] = hex[addr & 0x0F];
    buf[4] = '\0';

    Serial_print(buf);
}

static uint8_t detectAS5600(void) {
    if (HAL_I2C_IsDeviceReady(&hi2c1, AS5600_ADDR_1 << 1, 3, 100) == HAL_OK) {
        as5600_addr = AS5600_ADDR_1;
        as5600_found = 1;
        return 1;
    }

    if (HAL_I2C_IsDeviceReady(&hi2c1, AS5600_ADDR_2 << 1, 3, 100) == HAL_OK) {
        as5600_addr = AS5600_ADDR_2;
        as5600_found = 1;
        return 1;
    }

    as5600_found = 0;
    return 0;
}

static uint16_t readAS5600Raw(void) {
    uint8_t angle_raw[2] = {0, 0};
    last_sensor_read_ok = 0;

    HAL_StatusTypeDef status;

    if (!as5600_found) {
        return 0;
    }

    /* Read the complete 12-bit angle in one sequential transaction. Separate
 * reads can combine the old MSB with the new LSB across a 256-count boundary
 * and introduce a spurious 22.5-degree step into the state estimate. */
    status = HAL_I2C_Mem_Read(&hi2c1, as5600_addr << 1, ANGLE_REG_MSB, I2C_MEMADD_SIZE_8BIT,
                              angle_raw, 2, 100);

    if (status != HAL_OK) {
        Serial_print("AS5600 read error, addr = ");
        printHexAddress(as5600_addr);
        Serial_print(" status = ");
        Serial_println((int)status);

        return 0;
    }

    last_sensor_read_ok = 1;
    return ((uint16_t)(angle_raw[0] & 0x0F) << 8) | angle_raw[1];
}

static float readAS5600RawAngleRad(void) {
    uint16_t angle_value = readAS5600Raw();

    return ((float)angle_value) * (2.0f * M_PI / 4096.0f);
}

static float readAS5600Angle(void) {
    float raw_angle = readAS5600RawAngleRad();

    float theta_mod = fmodf(raw_angle - sensor_offset + 2.0f * M_PI, 2.0f * M_PI);

    quad = getQuadrant(theta_mod);

    if (first_angle_read) {
        prevquad = quad;
        first_angle_read = 0;
    } else {
        if (quad == 4 && prevquad == 1) {
            turn -= 1;
        } else if (quad == 1 && prevquad == 4) {
            turn += 1;
        }

        prevquad = quad;
    }

    return ((float)turn * 2.0f * M_PI) + theta_mod;
}

uint8_t Furuta_Calibrate(void) {
    actuatorStop();
    if (!as5600_found) {
        Serial_println("Calibration failed: AS5600 not found");
        return 0;
    }

    Serial_println("Calibration: leave pendulum freely hanging and still");
    for (uint32_t attempt = 0; attempt < DEF_CALIBRATION_ATTEMPTS; ++attempt) {
        const float anchor = readAS5600RawAngleRad();
        if (!last_sensor_read_ok)
            return 0;
        float minimum = 0.0f;
        float maximum = 0.0f;
        double first_half = 0.0;
        double second_half = 0.0;
        for (uint32_t sample = 0; sample < DEF_CALIBRATION_SAMPLES; ++sample) {
            const float raw = sample == 0U ? anchor : readAS5600RawAngleRad();
            if (!last_sensor_read_ok)
                return 0;
            // Average locally unwrapped angles, including across the 0/2pi boundary.
            const float delta = atan2f(sinf(raw - anchor), cosf(raw - anchor));
            if (delta < minimum)
                minimum = delta;
            if (delta > maximum)
                maximum = delta;
            if (sample < DEF_CALIBRATION_SAMPLES / 2U)
                first_half += delta;
            else
                second_half += delta;
            delay(DEF_CALIBRATION_INTERVAL_MS);
        }
        const float first_mean = (float)(first_half / (DEF_CALIBRATION_SAMPLES / 2U));
        const float second_mean =
            (float)(second_half / (DEF_CALIBRATION_SAMPLES - DEF_CALIBRATION_SAMPLES / 2U));
        const float span = maximum - minimum;
        const float drift = fabsf(second_mean - first_mean);
        Serial_printStr("Calibration span/drift [rad] = ");
        Serial_printFloat(span, 5);
        Serial_printStr(" ");
        Serial_printFloat(drift, 5);
        Serial_printStr("\r\n");
        if (span <= DEF_CALIBRATION_MAX_SPAN_RAD && drift <= DEF_CALIBRATION_MAX_DRIFT_RAD) {
            const float mean =
                anchor + (float)((first_half + second_half) / DEF_CALIBRATION_SAMPLES);
            Furuta_SetSensorOffset(mean - (float)M_PI + DEF_PENDULUM_ZERO_TRIM_RAD);
            Serial_printStr("Bottom calibrated as pi. Offset [rad] = ");
            Serial_printFloat(sensor_offset, 6);
            Serial_printStr("\r\n");
            return 1;
        }
        Serial_println("Pendulum moved during calibration, retrying...");
    }
    Serial_println("Calibration failed: no stationary sample window");
    return 0;
}

void Furuta_SetSensorOffset(float offset) {
    sensor_offset = offset;

#if DEF_EKF_ENABLED
    state_filter.initialized = 0;
#endif
#if DEF_MHE_ENABLED
    FurutaMHE_Reset();
#endif

    quad = 1;
    prevquad = 1;
    turn = 0;
    first_angle_read = 1;
}

float Furuta_GetSensorOffset(void) {
    return sensor_offset;
}
/* Sensor status */

uint8_t Furuta_IsSensorFound(void) {
    return as5600_found;
}

uint8_t Furuta_GetSensorAddress(void) {
    return as5600_addr;
}

/* ===================== Init ===================== */

void Furuta_Init(void) {
    /* Disable the motor while configuring the microstep pins. */

    digitalWrite(ENA_PIN_GPIO_Port, ENA_PIN_Pin, MOTOR_DISABLE_STATE);

    digitalWrite(M0_GPIO_Port, M0_Pin, HIGH);
    digitalWrite(M1_GPIO_Port, M1_Pin, HIGH);
    digitalWrite(M2_GPIO_Port, M2_Pin, HIGH);
    /* Initialize the serial port before calling Furuta_Init to see the detected address. */
    if (detectAS5600()) {
        Serial_print("AS5600 found at ");
        printHexAddress(as5600_addr);
        Serial_println("");
    } else {
        Serial_println("AS5600 not found at 0x36 or 0x40");
    }

    /* TIM1 channel 2 drives STEP on PE11. */
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);

    /* Enable the advanced timer's main output. */
    __HAL_TIM_MOE_ENABLE(&htim1);

    /* Count the generated steps in the timer update interrupt. */
    HAL_TIM_Base_Start_IT(&htim1);

    TIM1->CCR2 = 0;
    TIM1->CNT = 0;
}

/* ===================== Actuator ===================== */

static float u_prior = 0.0f;
static float omega_prior = 0.0f;

void actuatorWrite(float u) {
    if (isnan(u)) {
        actuatorStop();
        return;
    }

    if (u >= ACTUATOR_STOP_CMD) {
        actuatorStop();
        return;
    }
    motor_accel_command = u;

    /* Integrate the acceleration command over one control period to obtain arm speed. */
    motor_w = motor_wprev + (ACTUATOR_TS_MS * u / 1000.0f);
    motor_wprev = motor_w;
    /* At zero speed, suppress STEP pulses and retain the current enable state. */
    if (fabsf(motor_w) < 1.0e-6f) {
        motor_w = 0.0f;
        motor_wprev = 0.0f;

        TIM1->CCR2 = 0;

        return;
    }

    digitalWrite(ENA_PIN_GPIO_Port, ENA_PIN_Pin, MOTOR_ENABLE_STATE);

    if (motor_w < 0.0f) {
        digitalWrite(DIR_PIN_GPIO_Port, DIR_PIN_Pin, LOW);
    } else {
        digitalWrite(DIR_PIN_GPIO_Port, DIR_PIN_Pin, HIGH);
    }

    /* Convert angular speed to the interval between consecutive microsteps. */
    float period_us = fabsf(MOTOR_CON_US / motor_w);

    if (period_us < STEP_PERIOD_MIN_US) {
        period_us = STEP_PERIOD_MIN_US;
    } else if (period_us > STEP_PERIOD_MAX_US) {
        period_us = STEP_PERIOD_MAX_US;
    }

    /* Convert microseconds to timer ticks. The counter runs from zero through ARR. */
    uint32_t arr = (uint32_t)((period_us * TIM1_TICK_HZ / 1000000.0f) - 1.0f);

    /* Limit ARR to the timer's 16-bit range. */
    if (arr < 1) {
        arr = 1;
    }

    if (arr > 65535) {
        arr = 65535;
    }

    /* Keep the counter running so slow commands can complete a full pulse period. */
    TIM1->ARR = arr;

    uint32_t ccr = (arr + 1) / 2;
    if (ccr < 1) {
        ccr = 1;
    }

    TIM1->CCR2 = ccr;
}

void actuatorStop(void) {

    motor_w = 0.0f;
    motor_wprev = 0.0f;
    motor_accel_command = 0.0f;

    TIM1->CCR2 = 0;
    TIM1->CNT = 0;

    digitalWrite(ENA_PIN_GPIO_Port, ENA_PIN_Pin, MOTOR_DISABLE_STATE);
}
/* ===================== Sensor read ===================== */
void actuatorHold(void) {
    actuatorStop();
    digitalWrite(ENA_PIN_GPIO_Port, ENA_PIN_Pin, MOTOR_ENABLE_STATE);
}

float Furuta_GetMotorSpeedCommand(void) {
    return motor_w;
}
uint8_t Furuta_IsSensorValid(void) {
    return as5600_found && last_sensor_read_ok;
}

float Furuta_GetPulseSpeed(void) {
    if (TIM1->CCR2 == 0U)
        return 0.0f;
    const float speed =
        (2.0f * (float)M_PI / STEPS_PER_REV) * TIM1_TICK_HZ / ((float)TIM1->ARR + 1.0f);
    return copysignf(speed, motor_w);
}

/* Arm position comes from the step count and pendulum position from the AS5600. */
static uint32_t sensor_read_cycles;
uint32_t Furuta_GetSensorReadCycles(void) {
    return sensor_read_cycles;
}
FurutaPosition sensorRead(void) {
    const uint32_t read_start = DWT->CYCCNT;
    FurutaPosition pos;

    pos.theta0 = (2.0f * M_PI / STEPS_PER_REV) * (float)step_count;

    if (as5600_found) {
        pos.theta1 = readAS5600Angle();
    } else {
        pos.theta1 = 0.0f;
    }

    sensor_read_cycles = DWT->CYCCNT - read_start;
    return pos;
}

/* ===================== State estimate ===================== */

/* Estimate angular velocities from successive samples. Ts is expressed in seconds. */
FurutaState stateEstimate(float Ts) {
    static FurutaPosition prev_pos = {0.0f, 0.0f};
    static uint8_t first_run = 1;

    FurutaPosition pos = sensorRead();

    FurutaState x;

    x.theta0 = pos.theta0;
    x.theta1 = pos.theta1;

    if (first_run || Ts <= 0.0f) {
        x.theta0_dot = 0.0f;
        x.theta1_dot = 0.0f;

        first_run = 0;
    } else {
        x.theta0_dot = (pos.theta0 - prev_pos.theta0) / Ts;
        x.theta1_dot = (pos.theta1 - prev_pos.theta1) / Ts;
    }

    prev_pos = pos;
    raw_state = x;
    ekf_state = x;
    ekf_cycles = 0;
    mhe_us = 0;
#if DEF_EKF_ENABLED
    const uint32_t ekf_start = DWT->CYCCNT;
    const uint8_t measurement_mask = 1U | ((as5600_found && last_sensor_read_ok) ? 2U : 0U);
    const uint8_t ekf_ok = FurutaEKF_Step(&state_filter, pos.theta0, pos.theta1,
                                          motor_accel_command, Ts, measurement_mask);
    if (ekf_ok) {
        ekf_state.theta0 = state_filter.x[0];
        ekf_state.theta0_dot = state_filter.x[1];
        ekf_state.theta1 = state_filter.x[2];
        ekf_state.theta1_dot = state_filter.x[3];
    } else {
        // Keep the raw estimate available if the observer detects invalid numerics.
        state_filter.initialized = 0;
    }
    ekf_cycles = DWT->CYCCNT - ekf_start;
#endif /* DEF_EKF_ENABLED */
#if DEF_MHE_ENABLED
    const uint32_t push_start = DWT->CYCCNT;
    const float seed[4] = {raw_state.theta0, raw_state.theta0_dot, raw_state.theta1,
                           raw_state.theta1_dot};
    FurutaMHE_Push(pos.theta0, pos.theta1, motor_accel_command, seed,
                   as5600_found && last_sensor_read_ok && Ts > 0.0f);
    mhe_us = (DWT->CYCCNT - push_start) / (SystemCoreClock / 1000000U);
#endif
#if DEF_STATE_ESTIMATOR == ESTIMATOR_EKF
    x = ekf_state;
#endif
#if DEF_STATE_ESTIMATOR == ESTIMATOR_MHE
    Furuta_RunMHE();
    if (FurutaMHE_GetStatus() == 0) {
        double estimate[4];
        FurutaMHE_GetState(estimate);
        x.theta0 = (float)estimate[0];
        x.theta0_dot = (float)estimate[1];
        x.theta1 = (float)estimate[2];
        x.theta1_dot = (float)estimate[3];
    }
#endif

    return x;
}

FurutaState Furuta_GetRawStateEstimate(void) {
    return raw_state;
}
FurutaState Furuta_GetEKFStateEstimate(void) {
    return ekf_state;
}
uint32_t Furuta_GetEKFTimeUs(void) {
    return ekf_cycles / (SystemCoreClock / 1000000U);
}
void Furuta_RunMHE(void) {
    const uint32_t start = DWT->CYCCNT;
    FurutaMHE_Solve();
    mhe_us += (DWT->CYCCNT - start) / (SystemCoreClock / 1000000U);
    if (mhe_us > mhe_max_us)
        mhe_max_us = mhe_us;
}
uint32_t Furuta_GetMHETimeUs(void) {
    return mhe_us;
}
uint32_t Furuta_GetMHEMaxTimeUs(void) {
    return mhe_max_us;
}

/* ===================== Timer callback hook ===================== */

/* Called from HAL_TIM_PeriodElapsedCallback. */
void Furuta_OnTimerElapsed(TIM_HandleTypeDef *htim) {
    if (htim->Instance == TIM1) {
        if (TIM1->CCR2 == 0) {
            return;
        }

        if (digitalRead(DIR_PIN_GPIO_Port, DIR_PIN_Pin) == HIGH) {
            step_count++;
        } else {
            step_count--;
        }
    }
}

/* ===================== Controllers and STEP ===================== */

float wrapToPi(float angle) {
    angle = fmod(angle + M_PI, 2 * M_PI);
    if (angle < 0)
        angle += 2 * M_PI;
    return angle - M_PI;
}

static int parseFiveFloats(char *line, float *Ksu, float *Kq, float *Kdq, float *Ke, float *eta) {
    char *p = line;
    char *end;
    float values[5];

    for (int i = 0; i < 5; i++) {
        values[i] = strtof(p, &end);

        if (end == p) {
            return 0;
        }

        p = end;

        while (*p == ' ') {
            p++;
        }

        if (i < 4) {
            if (*p != ',') {
                return 0;
            }

            p++;
        }
    }

    *Ksu = values[0];
    *Kq = values[1];
    *Kdq = values[2];
    *Ke = values[3];
    *eta = values[4];

    return 1;
}

uint8_t furutaInitData(void) {
    static char line[128];

    int line_status = Serial_readLine(line, sizeof(line));

    if (line_status == 1) {
        float Ksu_tmp;
        float Kq_tmp;
        float Kdq_tmp;
        float Ke_tmp;
        float eta_tmp;

        if (parseFiveFloats(line, &Ksu_tmp, &Kq_tmp, &Kdq_tmp, &Ke_tmp, &eta_tmp)) {
            Ksu_uart = Ksu_tmp;
            Kq_uart = Kq_tmp;
            Kdq_uart = Kdq_tmp;
            Ke_uart = Ke_tmp;
            eta_uart = eta_tmp;

            furuta_data_ready = 1;

            Serial_printStr("RX OK: ");
            Serial_printFloat(Ksu_uart, 3);
            Serial_printStr(" ");
            Serial_printFloat(Kq_uart, 3);
            Serial_printStr(" ");
            Serial_printFloat(Kdq_uart, 3);
            Serial_printStr(" ");
            Serial_printFloat(Ke_uart, 3);
            Serial_printStr(" ");
            Serial_printFloat(eta_uart, 3);
            Serial_printStr("\r\n");

            return 1;
        } else {
            Serial_printStr("RX parse error: ");
            Serial_printStr(line);
            Serial_printStr("\r\n");

            return 0;
        }
    } else if (line_status == -1) {
        Serial_printlnStr("RX buffer overflow");
        return 0;
    }

    return 0;
}

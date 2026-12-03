#include "furuta_ekf.h"
#include "user_defines.h"
#include <math.h>
#include <string.h>

/* Same nominal dynamics as the currently generated NMPC model.
 * The uncertain grey-box fit is deliberately not deployed here. */
#define MODEL_K ((float)NMPC_MODEL_K)
#define MODEL_DAMPING ((float)NMPC_MODEL_DAMPING)
#define MODEL_A (MODEL_K * (float)NMPC_MODEL_G)
#define MODEL_B (MODEL_K * (float)NMPC_MODEL_ARM_LENGTH)
#define MODEL_C (MODEL_K * (float)NMPC_MODEL_PEND_LENGTH)

static void multiply(const float a[4][4], const float b[4][4], float out[4][4]) {
    for (int i = 0; i < 4; ++i)
        for (int j = 0; j < 4; ++j) {
            out[i][j] = 0.0f;
            for (int k = 0; k < 4; ++k)
                out[i][j] += a[i][k] * b[k][j];
        }
}

static void dynamics(const float x[4], float u, float out[4]) {
    const float s = sinf(x[2]), c = cosf(x[2]);
    out[0] = x[1];
    out[1] = u;
    out[2] = x[3];
    out[3] = MODEL_A * s - MODEL_B * u * c + MODEL_C * x[1] * x[1] * s * c - MODEL_DAMPING * x[3];
}

uint8_t FurutaEKF_Step(FurutaEKF *filter, float arm, float pendulum, float previous_u, float dt,
                       uint8_t measurement_mask) {
    return FurutaEKF_StepWithPrior(filter, arm, pendulum, previous_u, dt, measurement_mask, NULL,
                                   NULL);
}

uint8_t FurutaEKF_StepWithPrior(FurutaEKF *filter, float arm, float pendulum, float previous_u,
                                float dt, uint8_t measurement_mask, float prior_x[4],
                                float prior_covariance[4][4]) {
    if (!filter || !isfinite(previous_u) || !isfinite(dt) || dt <= 0.0f || dt > 0.1f)
        return 0;
    if (((measurement_mask & 1U) && !isfinite(arm)) ||
        ((measurement_mask & 2U) && !isfinite(pendulum)))
        return 0;
    const float r[2] = {DEF_EKF_ARM_MEAS_SIGMA_RAD * DEF_EKF_ARM_MEAS_SIGMA_RAD,
                        DEF_EKF_PEND_MEAS_SIGMA_RAD * DEF_EKF_PEND_MEAS_SIGMA_RAD};
    if (!filter->initialized) {
        if ((measurement_mask & 3U) != 3U)
            return 0;
        memset(filter, 0, sizeof(*filter));
        filter->x[0] = arm;
        filter->x[2] = pendulum;
        filter->covariance[0][0] = r[0];
        filter->covariance[1][1] = 1.0f;
        filter->covariance[2][2] = r[1];
        filter->covariance[3][3] = 1.0f;
        filter->initialized = 1;
        // Startup has no earlier data: use a weak prior, not the measurement covariance.
        if (prior_x)
            memcpy(prior_x, filter->x, sizeof(filter->x));
        if (prior_covariance) {
            memset(prior_covariance, 0, 16 * sizeof(float));
            for (int i = 0; i < 4; ++i)
                prior_covariance[i][i] = 1.0f;
        }
        return 1;
    }

    float k1[4], k2[4], k3[4], k4[4], temp[4], x[4];
    dynamics(filter->x, previous_u, k1);
    for (int i = 0; i < 4; ++i)
        temp[i] = filter->x[i] + dt * k1[i] / 2.0f;
    dynamics(temp, previous_u, k2);
    for (int i = 0; i < 4; ++i)
        temp[i] = filter->x[i] + dt * k2[i] / 2.0f;
    dynamics(temp, previous_u, k3);
    for (int i = 0; i < 4; ++i)
        temp[i] = filter->x[i] + dt * k3[i];
    dynamics(temp, previous_u, k4);
    for (int i = 0; i < 4; ++i)
        x[i] = filter->x[i] + dt * (k1[i] + 2 * k2[i] + 2 * k3[i] + k4[i]) / 6.0f;

    const float phi = (filter->x[2] + x[2]) / 2.0f, v = (filter->x[1] + x[1]) / 2.0f;
    const float s = sinf(phi), c = cosf(phi);
    float a[4][4] = {{0}}, a2[4][4], a3[4][4], a4[4][4], f[4][4];
    a[0][1] = dt;
    a[2][3] = dt;
    a[3][1] = dt * 2.0f * MODEL_C * v * s * c;
    a[3][2] = dt * (MODEL_A * c + MODEL_B * previous_u * s + MODEL_C * v * v * cosf(2 * phi));
    a[3][3] = -dt * MODEL_DAMPING;
    multiply(a, a, a2);
    multiply(a2, a, a3);
    multiply(a2, a2, a4);
    for (int i = 0; i < 4; ++i)
        for (int j = 0; j < 4; ++j)
            f[i][j] =
                (i == j ? 1.0f : 0.0f) + a[i][j] + a2[i][j] / 2 + a3[i][j] / 6 + a4[i][j] / 24;

    float work[4][4], covariance[4][4], updated[4][4];
    multiply(f, filter->covariance, work);
    for (int i = 0; i < 4; ++i)
        for (int j = 0; j < 4; ++j) {
            covariance[i][j] = 0.0f;
            for (int k = 0; k < 4; ++k)
                covariance[i][j] += work[i][k] * f[j][k];
        }
    const float angle = (measurement_mask & 2U) ? pendulum : x[2];
    const float pend_sigma = fabsf(atan2f(sinf(angle), cosf(angle))) > NMPC_CAPTURE_ANGLE
                                 ? DEF_EKF_SWING_ACCEL_SIGMA
                                 : DEF_EKF_PEND_ACCEL_SIGMA;
    const float sigmas[2] = {DEF_EKF_ARM_ACCEL_SIGMA, pend_sigma};
    const float g[2] = {dt * dt / 2, dt};
    for (int block = 0; block < 2; ++block)
        for (int i = 0; i < 2; ++i)
            for (int j = 0; j < 2; ++j)
                covariance[2 * block + i][2 * block + j] +=
                    sigmas[block] * sigmas[block] * g[i] * g[j];

    if (prior_x)
        memcpy(prior_x, x, sizeof(x));
    if (prior_covariance)
        memcpy(prior_covariance, covariance, sizeof(covariance));
    const float measurements[2] = {arm, pendulum};
    for (int measurement = 0; measurement < 2; ++measurement) {
        if (!(measurement_mask & (1U << measurement)))
            continue;
        const int index = 2 * measurement;
        const float variance = covariance[index][index] + r[measurement];
        if (!isfinite(variance) || variance <= 0.0f)
            return 0;
        float innovation = measurements[measurement] - x[index], gain[4];
        if (measurement == 1)
            innovation = atan2f(sinf(innovation), cosf(innovation));
        for (int i = 0; i < 4; ++i) {
            gain[i] = covariance[i][index] / variance;
            x[i] += gain[i] * innovation;
        }
        // Joseph form: (I-KH)P(I-KH)' + KRK'.
        for (int i = 0; i < 4; ++i)
            for (int j = 0; j < 4; ++j)
                f[i][j] = (i == j ? 1.0f : 0.0f) - (j == index ? gain[i] : 0.0f);
        multiply(f, covariance, work);
        for (int i = 0; i < 4; ++i)
            for (int j = 0; j < 4; ++j) {
                updated[i][j] = gain[i] * r[measurement] * gain[j];
                for (int k = 0; k < 4; ++k)
                    updated[i][j] += work[i][k] * f[j][k];
            }
        for (int i = 0; i < 4; ++i)
            for (int j = 0; j < 4; ++j)
                covariance[i][j] = (updated[i][j] + updated[j][i]) / 2.0f;
    }
    for (int i = 0; i < 4; ++i) {
        if (!isfinite(x[i]) || !isfinite(covariance[i][i]) || covariance[i][i] < 0.0f)
            return 0;
        for (int j = 0; j < 4; ++j)
            if (!isfinite(covariance[i][j]))
                return 0;
    }
    memcpy(filter->x, x, sizeof(x));
    memcpy(filter->covariance, covariance, sizeof(covariance));
    return 1;
}

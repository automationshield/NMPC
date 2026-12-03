#include "furuta_mhe.h"
#include "user_defines.h"
#include "acados_solver_furuta_mhe.h"
#include "furuta_mhe_model/furuta_mhe_model.h"
#include "mhe_arrival.h"
#include "acados/utils/timing.h"
#include <math.h>
#include <string.h>

#define N FURUTA_MHE_N
#define SCALE 1e-6
typedef struct {
    float arm, pendulum, previous_u;
    float seed[4];
} Sample;
static Sample window[N + 1];
static int count, status = -7, warm; // -7: disabled/not initialized
static furuta_mhe_solver_capsule *capsule;
static double states[N + 1][4], noises[N][2], estimate[4];
static MHEArrival arrival;
static int arrival_error;
static FurutaMHEPhaseMetrics phase_metrics;
const FurutaMHEPhaseMetrics *FurutaMHE_GetPhaseMetrics(void) {
    return &phase_metrics;
}

/* Reuse the generated discrete model and derivatives; no second observer/model. */
static int model(const double x[4], const double w[2], double command, double next[4],
                 double A[4][4], double B[4][2]) {
    const double *args[3] = {x, w, &command};
    double values[24], work[64];
    int iw[64], na, nr, ni, nw;
    double *result[2] = {next, values};
    if (A) {
        furuta_mhe_dyn_disc_phi_fun_jac_work(&na, &nr, &ni, &nw);
        if (na > 3 || nr > 2 || ni > 64 || nw > 64)
            return 0;
        if (furuta_mhe_dyn_disc_phi_fun_jac(args, result, iw, work, NULL))
            return 0;
        const int *s = furuta_mhe_dyn_disc_phi_fun_jac_sparsity_out(1);
        if (s[0] != 6 || s[1] != 4 || s[6] > 24)
            return 0;
        // CasADi output is sparse [df/dw, df/dx]' with dimensions 6 by 4.
        memset(A, 0, 16 * sizeof(double));
        memset(B, 0, 8 * sizeof(double));
        for (int col = 0; col < 4; ++col)
            for (int k = s[2 + col]; k < s[3 + col]; ++k) {
                const int row = s[7 + k];
                if (row < 2)
                    B[col][row] = values[k];
                else
                    A[col][row - 2] = values[k];
            }
    } else {
        furuta_mhe_dyn_disc_phi_fun_work(&na, &nr, &ni, &nw);
        if (na > 3 || nr > 2 || ni > 64 || nw > 64)
            return 0;
        if (furuta_mhe_dyn_disc_phi_fun(args, result, iw, work, NULL))
            return 0;
    }
    for (int i = 0; i < 4; ++i)
        if (!isfinite(next[i]))
            return 0;
    return 1;
}

static double pend_sigma(double phi) {
    return fabs(atan2(sin(phi), cos(phi))) > NMPC_CAPTURE_ANGLE ? DEF_MHE_SWING_ACCEL_SIGMA
                                                                : DEF_MHE_PEND_ACCEL_SIGMA;
}

static int advance_arrival(void) {
    MHEArrivalFactor factor = {0};
    for (int i = 0; i < 4; ++i)
        factor.x[i] = warm ? states[0][i] : window[0].seed[i];
    if (warm)
        memcpy(factor.w, noises[0], sizeof(factor.w));
    if (!model(factor.x, factor.w, window[1].previous_u, factor.next, factor.A, factor.B))
        return 0;
    factor.y[0] = window[0].arm;
    factor.y[1] = window[0].pendulum;
    factor.r[0] = DEF_MHE_ARM_MEAS_SIGMA_RAD * DEF_MHE_ARM_MEAS_SIGMA_RAD;
    factor.r[1] = DEF_MHE_PEND_MEAS_SIGMA_RAD * DEF_MHE_PEND_MEAS_SIGMA_RAD;
    factor.q[0] = DEF_MHE_ARM_ACCEL_SIGMA * DEF_MHE_ARM_ACCEL_SIGMA;
    const double sigma = pend_sigma(window[1].pendulum);
    factor.q[1] = sigma * sigma;
    return MHEArrival_Advance(&arrival, &factor);
}

int FurutaMHE_Init(void) {
    if (capsule)
        return 0;
    capsule = furuta_mhe_acados_create_capsule();
    if (!capsule)
        return status = -3;
    int result = furuta_mhe_acados_create(capsule);
    if (result) {
        furuta_mhe_acados_free_capsule(capsule);
        capsule = NULL;
        return status = result;
    }
    FurutaMHE_Reset();
    return 0;
}

void FurutaMHE_Reset(void) {
    memset(&phase_metrics, 0, sizeof(phase_metrics));
    count = 0;
    status = -2;
    warm = 0;
    arrival_error = 0;
    memset(estimate, 0, sizeof(estimate));
    memset(&arrival, 0, sizeof(arrival));
}

void FurutaMHE_Push(float arm, float pendulum, float previous_u, const float seed[4],
                    uint8_t valid) {
    memset(&phase_metrics, 0, sizeof(phase_metrics));
    if (!valid || !isfinite(arm) || !isfinite(pendulum) || !isfinite(previous_u)) {
        FurutaMHE_Reset();
        return;
    }
    for (int i = 0; i < 4; ++i)
        if (!isfinite(seed[i])) {
            FurutaMHE_Reset();
            return;
        }
    if (count == N + 1) {
        if (!advance_arrival()) {
            FurutaMHE_Reset();
            arrival_error = 1;
        } else {
            memmove(window, window + 1, N * sizeof(Sample));
            --count;
        }
    }
    if (!count) {
        for (int i = 0; i < 4; ++i) {
            arrival.mean[i] = seed[i];
            const double sigma = i % 2 ? DEF_MHE_INITIAL_RATE_SIGMA : DEF_MHE_INITIAL_ANGLE_SIGMA;
            arrival.information[i][i] = 1 / (sigma * sigma);
        }
    }
    Sample *s = &window[count++];
    s->arm = arm;
    s->pendulum = pendulum;
    s->previous_u = previous_u;
    memcpy(s->seed, seed, sizeof(s->seed));
    if (warm) {
        const double zero[2] = {0};
        double predicted[4];
        if (model(states[N], zero, previous_u, predicted, NULL, NULL))
            for (int i = 0; i < 4; ++i)
                s->seed[i] = (float)predicted[i];
    }
    for (int i = 0; i < 4; ++i)
        estimate[i] = seed[i]; // defined output while filling the window
}

int FurutaMHE_Solve(void) {
    memset(&phase_metrics, 0, sizeof(phase_metrics));
    if (!capsule)
        return status = -3;
    if (arrival_error) {
        arrival_error = 0;
        return status = -4;
    }
    if (count < N + 1)
        return status = -2;
    for (int stage = 0; stage <= N; ++stage) {
        const int ny = stage == 0 ? 8 : (stage == N ? 2 : 4);
        double weights[64] = {0}, reference[8] = {0}, seed[4], noise[2] = {0};
        weights[0] = SCALE / (DEF_MHE_ARM_MEAS_SIGMA_RAD * DEF_MHE_ARM_MEAS_SIGMA_RAD);
        weights[1 + ny] = SCALE / (DEF_MHE_PEND_MEAS_SIGMA_RAD * DEF_MHE_PEND_MEAS_SIGMA_RAD);
        reference[0] = window[stage].arm;
        reference[1] = window[stage].pendulum;
        if (stage < N) {
            const double phi = window[stage + 1].pendulum;
            double sigma = pend_sigma(phi);
            weights[2 + 2 * ny] = SCALE / (DEF_MHE_ARM_ACCEL_SIGMA * DEF_MHE_ARM_ACCEL_SIGMA);
            weights[3 + 3 * ny] = SCALE / (sigma * sigma);
            double parameter = window[stage + 1].previous_u;
            furuta_mhe_acados_update_params(capsule, stage, &parameter, 1);
        }
        if (stage == 0)
            for (int i = 0; i < 4; ++i) {
                reference[i + 4] = arrival.mean[i];
                for (int j = 0; j < 4; ++j)
                    weights[(i + 4) + (j + 4) * ny] = SCALE * arrival.information[i][j];
            }
        ocp_nlp_cost_model_set(capsule->nlp_config, capsule->nlp_dims, capsule->nlp_in, stage, "W",
                               weights);
        ocp_nlp_cost_model_set(capsule->nlp_config, capsule->nlp_dims, capsule->nlp_in, stage,
                               "yref", reference);
        for (int j = 0; j < 4; ++j)
            seed[j] = warm && stage < N ? states[stage + 1][j] : window[stage].seed[j];
        ocp_nlp_out_set(capsule->nlp_config, capsule->nlp_dims, capsule->nlp_out, capsule->nlp_in,
                        stage, "x", seed);
        if (stage < N) {
            if (warm && stage < N - 1)
                memcpy(noise, noises[stage + 1], sizeof(noise));
            ocp_nlp_out_set(capsule->nlp_config, capsule->nlp_dims, capsule->nlp_out,
                            capsule->nlp_in, stage, "u", noise);
        }
    }
    status = furuta_mhe_acados_solve(capsule);
    phase_metrics.valid = 1;
    if (status) {
        warm = 0;
        return status;
    }
    for (int i = 0; i <= N; ++i) {
        ocp_nlp_out_get(capsule->nlp_config, capsule->nlp_dims, capsule->nlp_out, i, "x",
                        states[i]);
        for (int j = 0; j < 4; ++j)
            if (!isfinite(states[i][j])) {
                warm = 0;
                return status = -5;
            }
        if (i < N)
            ocp_nlp_out_get(capsule->nlp_config, capsule->nlp_dims, capsule->nlp_out, i, "u",
                            noises[i]);
    }
    memcpy(estimate, states[N], sizeof(estimate));
    warm = 1;
    return status;
}

void FurutaMHE_ReadPhaseMetrics(void) {
    if (!capsule || !phase_metrics.valid)
        return;
    acados_timer timer;
    acados_tic(&timer);
    double seconds = 0;
    ocp_nlp_get(capsule->nlp_solver, "time_preparation", &seconds);
    phase_metrics.preparation_us = seconds * 1e6;
    ocp_nlp_get(capsule->nlp_solver, "time_feedback", &seconds);
    phase_metrics.estimation_us = seconds * 1e6;
    ocp_nlp_get(capsule->nlp_solver, "time_tot", &seconds);
    phase_metrics.rti_us = seconds * 1e6;
    phase_metrics.metrics_read_us = acados_toc(&timer) * 1e6;
}

void FurutaMHE_GetState(double state[4]) {
    memcpy(state, estimate, sizeof(estimate));
}
void FurutaMHE_Skip(void) {
    status = -6;
    warm = 0;
    memset(&phase_metrics, 0, sizeof(phase_metrics));
}
int FurutaMHE_GetStatus(void) {
    return status;
}
int FurutaMHE_GetHorizon(void) {
    return N;
}
void FurutaMHE_GetArrival(double mean[4], double information[16]) {
    memcpy(mean, arrival.mean, sizeof(arrival.mean));
    memcpy(information, arrival.information, sizeof(arrival.information));
}

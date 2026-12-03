/* NMPC.cpp
 *
 *  Created on: 03.06.2026
 *      Author: Michal Pauco
 */
#include "acados_solver_FurutaShield.h"
#include <math.h>
#include <stdint.h>
#include "CTRL_nmpc.hpp"
#include "user_defines.h"
#include "arm_reference.h"
#include "nmpc_qp_config.h"
#include "nmpc_swing_config.h"
#include "nmpc_weights.h"
#include "acados/utils/timing.h"

extern "C" {
void Serial_printStr(const char *text);
void Serial_printDouble(double value, int decimals);
}
#define NMPC_NX FURUTASHIELD_NX
#define NMPC_NU FURUTASHIELD_NU
#define NMPC_N DEF_NMPC_HORIZON
#define NMPC_NY FURUTASHIELD_NY
#define NMPC_NYN FURUTASHIELD_NYN
static_assert(NMPC_NX == 4, "Four-state controller requires original generated sources");

namespace {
static double yref[NMPC_NY] = {DEF_ARM_REFERENCE_RAD, 0.0, 0.0, 0.0, 0.0, 0.0};
static double yref_e[NMPC_NYN] = {DEF_ARM_REFERENCE_RAD, 0.0, 0.0, 0.0, 0.0};

static double W_su[NMPC_NY * NMPC_NY];
static double W_stab[NMPC_NY * NMPC_NY];

static double W_e_su[NMPC_NYN * NMPC_NYN];
static double W_e_stab[NMPC_NYN * NMPC_NYN];

static uint8_t weights_initialized = 0;
static uint8_t stab_mode = 0;

static void fill_diag(double *W, int n, const double *diag) {
    for (int i = 0; i < n * n; ++i) {
        W[i] = 0.0;
    }

    for (int i = 0; i < n; ++i) {
        W[i * n + i] = diag[i];
    }
}

static void init_weights_once(void) {
    if (weights_initialized)
        return;
    fill_diag(W_su, NMPC_NY, NMPC_W_SWING);
    fill_diag(W_e_su, NMPC_NYN, NMPC_W_SWING_TERMINAL);
    fill_diag(W_stab, NMPC_NY, NMPC_W_STABILIZATION);
    fill_diag(W_e_stab, NMPC_NYN, NMPC_W_STABILIZATION_TERMINAL);
    weights_initialized = 1;
}

static void update_stab_mode(const plantState *state) {
    // The pendulum encoder can reach upright after either direction of rotation.
    const float upright_error = atan2f(sinf(state->theta1), cosf(state->theta1));
    const float capture_angle = NMPC_CAPTURE_ANGLE;
    stab_mode = fabsf(upright_error) < capture_angle;
}
} // namespace

namespace CTRL {
NMPC::Result NMPC::create() {
    // allocate capsule (acados internal allocation)
    capsule_ = FurutaShield_acados_create_capsule();
    if (!capsule_)
        return CREATION_ERROR;
    double time_steps[HOR_LEN];
    for (int i = 0; i < HOR_LEN; ++i)
        time_steps[i] = 0.02;
    // Preserve the original N10 export path exactly. For other horizons the
    // generated API requires explicit time steps; its stage/terminal dims and
    // external-function arrays are allocated from the runtime N.
    int status = FurutaShield_acados_create_with_discretization(
        capsule_, HOR_LEN, HOR_LEN == FURUTASHIELD_N ? NULL : time_steps);

    if (status != ACADOS_SUCCESS)
        return CREATION_ERROR;

    nlp_config_ = FurutaShield_acados_get_nlp_config(capsule_);
    nlp_dims_ = FurutaShield_acados_get_nlp_dims(capsule_);
    nlp_in_ = FurutaShield_acados_get_nlp_in(capsule_);
    nlp_out_ = FurutaShield_acados_get_nlp_out(capsule_);
    nlp_solver_ = FurutaShield_acados_get_nlp_solver(capsule_);
    nlp_opts_ = FurutaShield_acados_get_nlp_opts(capsule_);

    return SUCCESS;
}

NMPC::Result NMPC::initialize(plantState *state) {
    if (!capsule_)
        return CREATION_ERROR;
    if (!state)
        return POINTER_ERROR;
    FurutaShield_acados_reset(capsule_, 1);
    stab_mode = 0;
    applied_cost_mode_ = -1;

    // initial state is not an optimization variable:
    double lbx0[NBX0];
    double ubx0[NBX0];
    for (int i = 0; i < NBX0; ++i) {
        lbx0[i] = 0.0;
        ubx0[i] = 0.0;
    }
    ocp_nlp_constraints_model_set(nlp_config_, nlp_dims_, nlp_in_, nlp_out_, 0, "lbx", lbx0);
    ocp_nlp_constraints_model_set(nlp_config_, nlp_dims_, nlp_in_, nlp_out_, 0, "ubx", ubx0);

    // set initial guess -----------------------------------------
    // construct initial guess for state values
    double x_init[HOR_LEN + 1][NX];
    for (int k = 0; k <= HOR_LEN; ++k) {
        x_init[k][0] = state->theta0;
        x_init[k][1] = state->dtheta0;
        x_init[k][2] = state->theta1;
        x_init[k][3] = state->dtheta1;
    }
    // construct initial guess for control inputs
    double u0[HOR_LEN][NU];
    for (int k = 0; k < HOR_LEN; ++k) {
        for (int j = 0; j < NU; ++j) {
            u0[k][j] = cosf(state->theta1) < -0.95f ? DEF_NMPC_SWING_SEED_ACCEL : 0.0;
        }
    }
    // apply initial guesses
    for (int i = 0; i < HOR_LEN; i++) {
        ocp_nlp_out_set(nlp_config_, nlp_dims_, nlp_out_, nlp_in_, i, "x", x_init[i]);
        ocp_nlp_out_set(nlp_config_, nlp_dims_, nlp_out_, nlp_in_, i, "u", u0[i]);
    }
    ocp_nlp_out_set(nlp_config_, nlp_dims_, nlp_out_, nlp_in_, HOR_LEN, "x", x_init[HOR_LEN]);

    return SUCCESS;
}

NMPC::Result NMPC::preparationStep(void) {
    if (!capsule_)
        return CREATION_ERROR;
    // preparation phase
    int rti_phase = 1;
    ocp_nlp_solver_opts_set(nlp_config_, nlp_opts_, "rti_phase", &rti_phase);
    statusSolver_ = FurutaShield_acados_solve(capsule_);
    if ((statusSolver_ != 5) && (statusSolver_ != 0)) {
        return INFEASIBLE;
    }
    return SUCCESS;
}

NMPC::Result NMPC::feedbackStep(plantState *state, f32_t *u_optimal) {
    if (!state)
        return POINTER_ERROR;
    if (!u_optimal)
        return POINTER_ERROR;
    double x_current[NX];
    x_current[0] = state->theta0;
    x_current[1] = state->dtheta0;
    x_current[2] = state->theta1;
    x_current[3] = state->dtheta1;

    // feedback phase
    int rti_phase = 2;
    ocp_nlp_solver_opts_set(nlp_config_, nlp_opts_, "rti_phase", &rti_phase);
    ocp_nlp_constraints_model_set(nlp_config_, nlp_dims_, nlp_in_, nlp_out_, 0, "lbx", x_current);
    ocp_nlp_constraints_model_set(nlp_config_, nlp_dims_, nlp_in_, nlp_out_, 0, "ubx", x_current);

    statusSolver_ = FurutaShield_acados_solve(capsule_);
    if (statusSolver_ != 0) {
        *u_optimal = 0.0f;
        return INFEASIBLE;
    }
    for (int stage = 0; stage < HOR_LEN; ++stage)
        ocp_nlp_out_get(nlp_config_, nlp_dims_, nlp_out_, stage, "u", &u_optimal_[stage]);

    *u_optimal = (f32_t)u_optimal_[0];

    return SUCCESS;
}

NMPC::Result NMPC::updateRuntimeCost(plantState *state) {
    if (!capsule_)
        return CREATION_ERROR;
    if (!state)
        return POINTER_ERROR;

    init_weights_once();
    update_stab_mode(state);

    const double reference = ArmReference_Get();
    const bool mode_changed = applied_cost_mode_ != (int)stab_mode;
    const bool reference_changed = yref[0] != reference;
    if (!mode_changed && !reference_changed)
        return SUCCESS;
    yref[0] = reference;
    yref_e[0] = reference;
    if (mode_changed) {
        // Exact-Hessian MIRROR regularization is useful during swing-up,
        // but a 0.1 floor heavily damps RTI steps around the upright state.
        double epsilon = stab_mode ? DEF_NMPC_STAB_REG_EPSILON : DEF_NMPC_SWING_REG_EPSILON;
        ocp_nlp_solver_opts_set(nlp_config_, nlp_opts_, "reg_epsilon", &epsilon);
    }

    const double *W_now = stab_mode ? W_stab : W_su;
    const double *W_e_now = stab_mode ? W_e_stab : W_e_su;

    for (int stage = 0; stage < NMPC_N; ++stage) {
        if (mode_changed)
            ocp_nlp_cost_model_set(nlp_config_, nlp_dims_, nlp_in_, stage, "W", (void *)W_now);

        ocp_nlp_cost_model_set(nlp_config_, nlp_dims_, nlp_in_, stage, "yref", (void *)yref);
    }

    if (mode_changed)
        ocp_nlp_cost_model_set(nlp_config_, nlp_dims_, nlp_in_, NMPC_N, "W", (void *)W_e_now);

    ocp_nlp_cost_model_set(nlp_config_, nlp_dims_, nlp_in_, NMPC_N, "yref", (void *)yref_e);
    applied_cost_mode_ = (int)stab_mode;

    return SUCCESS;
}
} // namespace CTRL

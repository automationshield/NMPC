/* NMPC.hpp
 *
 *  Created on: 26.02.2026
 *      Author: Michal Pauco
 */

#pragma once

#include "MyDataTypes.hpp"
#include "nmpc_qp_metrics.h"
#include "nmpc_qp_config.h"

#define SUCCESS HPIPM_SUCCESS_TEMP
#include "acados_solver_FurutaShield.h"
#undef SUCCESS

namespace CTRL {
class NMPC {
  public:
    static constexpr int NX = FURUTASHIELD_NX;
    static constexpr int NU = FURUTASHIELD_NU;
    static constexpr int NBX0 = FURUTASHIELD_NBX0;
    static constexpr int HOR_LEN = DEF_NMPC_HORIZON;

    NMPC() = default;
    NMPC(const NMPC &) = delete;
    NMPC &operator=(const NMPC &) = delete;

    enum Result { SUCCESS = 0, INFEASIBLE, CREATION_ERROR, POINTER_ERROR };

    // 1 on success, 0 on fail
    Result create(void);

    // 1 on success, 0 on fail
    Result initialize(plantState *state);

    Result preparationStep(void);
    Result feedbackStep(plantState *state, f32_t *u_optimal);
    Result updateRuntimeCost(plantState *state);
    int solverStatus() const {
        return statusSolver_;
    }
    int costMode() const {
        return applied_cost_mode_;
    }
    int horizon() const {
        return capsule_ ? capsule_->nlp_solver_plan->N : 0;
    }
    const NmpcQpMetrics *qpMetrics() const {
        return &qp_metrics_;
    }

  private:
    NmpcQpMetrics qp_metrics_ = {};
    NmpcPreparationMetrics prepared_metrics_ = {};
    // acados handles
    FurutaShield_solver_capsule *capsule_ = nullptr;
    ocp_nlp_config *nlp_config_ = nullptr;
    ocp_nlp_dims *nlp_dims_ = nullptr;
    ocp_nlp_in *nlp_in_ = nullptr;
    ocp_nlp_out *nlp_out_ = nullptr;
    ocp_nlp_solver *nlp_solver_ = nullptr;
    void *nlp_opts_ = nullptr;

    // runtime buffers
    double u_optimal_[HOR_LEN] = {0.0};

    volatile int statusSolver_ = 0;
    int applied_cost_mode_ = -1;
};
} // namespace CTRL

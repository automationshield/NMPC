#pragma once
typedef struct {
    double linearization_us, regularization_us, qp_us, condensing_us;
    double simulation_us, simulation_ad_us, simulation_la_us;
    double qp_scaling_us, globalization_us, qp_solver_call_us, read_us;
} NmpcPreparationMetrics;
typedef struct {
    double feedback_us, preparation_us, qp_us, condensing_us;
    int iterations, status;
    double residual[4]; /* original uncondensed QP: stat, eq, ineq, comp */
    /* Appended in telemetry schema v2, preserving the original 40 columns. */
    double last_call_us, linearization_us, regularization_us, globalization_us;
    double solution_sensitivities_us, simulation_us, simulation_la_us, simulation_ad_us;
    double qp_scaling_us, qp_solver_call_us, metrics_read_us;
    int cost_mode;
    NmpcPreparationMetrics preparation;
} NmpcQpMetrics;

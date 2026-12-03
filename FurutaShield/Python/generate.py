"""Generate the same NMPC and MHE as MATLAB/generate_furuta.m.
No native acados libraries are needed for C code generation.
"""

import argparse
import os
from pathlib import Path

import casadi as ca
import numpy as np
from acados_template import AcadosModel, AcadosOcp, AcadosOcpSolver

if __package__:
    from .furuta_rhs import furuta_rhs
    from .generation import apply_firmware_options, install_sources, write_firmware_headers
else:
    from furuta_rhs import furuta_rhs
    from generation import apply_firmware_options, install_sources, write_firmware_headers

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, help="Export to this directory (use --install to also install)")
    parser.add_argument("--install", action="store_true")
    args = parser.parse_args()
    acados_dir = ROOT / "build/acados"
    os.environ["ACADOS_SOURCE_DIR"] = str(acados_dir)
    os.environ["ACADOS_INSTALL_DIR"] = str(acados_dir)
    renderer = "t_renderer.exe" if os.name == "nt" else "t_renderer"
    os.environ["TERA_PATH"] = str(acados_dir / "bin" / renderer)
    output_dir = (args.output or HERE / "build/generated").resolve()
    output_dir.mkdir(parents=True, exist_ok=True)

    # Controller and estimator settings
    ts = 0.02                   # Sampling period [s], matches the STM32 control loop.
    n = 10                      # NMPC prediction horizon in samples.
    n_e = 8                     # MHE estimation horizon in samples.
    u_max = 100                 # Arm acceleration limit [rad/s^2].
    theta0_max = 3 * np.pi      # Arm angle limit [rad].
    x0 = np.array([0, 0, np.pi - 0.05, 0])
    qp_tolerance = 1e-6

    if ts != 0.02 or n != 10:
        raise ValueError("This firmware release uses Ts = 20 ms and N = 10.")

    config = {
        "input_limit": u_max,
        "arm_limit": theta0_max,
        "capture_angle": 0.3,    # Switch to stabilization within this angle [rad].
        "regularization": {"swing": 0.1, "stabilization": 0.03},
        "model": {
            "m": 0.015,          # Pendulum mass [kg].
            "l": 0.115,          # Pivot to pendulum center of mass [m].
            "arm_length": 0.073,  # Arm length [m].
            "inertia": 0.000107,  # Pendulum inertia about its center of mass [kg*m^2].
            "damping": 1e-6,
            "g": 9.81,
        },
        "estimator": {
            "arm_accel_sigma": 2,
            "pendulum_accel_sigma": 2,
            "swing_accel_sigma": 40,
            "arm_angle_sigma": 0.0004,
            "pendulum_angle_sigma": 0.0024,
        },
    }

    # NMPC model
    # x = [theta0, dtheta0, theta1, dtheta1], u = ddtheta0.
    # The pendulum angle is zero upright and pi downward.
    model = AcadosModel()
    model.name = "FurutaShield"
    x = ca.SX.sym("x", 4)
    u = ca.SX.sym("u", 1)
    xdot = ca.SX.sym("xdot", 4)
    model.x = x
    model.u = u
    model.xdot = xdot
    model.f_expl_expr = furuta_rhs(x, u[0], config)
    model.f_impl_expr = xdot - model.f_expl_expr
    # NMPC cost residuals
    model.cost_y_expr = ca.vertcat(
        x[0],           # Arm angle.
        x[1],           # Arm angular velocity.
        ca.sin(x[2]),   # Upright stabilization.
        1 - ca.cos(x[2]), # Periodic upright error used for swing-up.
        x[3],           # Pendulum angular velocity.
        u,              # Arm acceleration.
    )
    model.cost_y_expr_0 = model.cost_y_expr
    model.cost_y_expr_e = model.cost_y_expr[:5]
    # NMPC weight matrices
    # Weights follow the residual order above. The terminal cost omits u.
    w_su = np.diag([2, 0.3, 30, 1000, 1, 0.01])
    w_e_su = np.diag([20, 2, 100, 4000, 30])
    w_stab = np.diag([224, 50, 10000, 3, 1, 0.065])
    w_e_stab = np.diag([224, 50, 10000, 5, 4])

    # NMPC optimal control problem
    # The generated solver starts with swing-up weights. The firmware switches modes.
    mpc = AcadosOcp()
    mpc.model = model
    mpc.code_export_directory = str(output_dir / "mpc")
    mpc.cost.cost_type_0 = "NONLINEAR_LS"
    mpc.cost.cost_type = "NONLINEAR_LS"
    mpc.cost.cost_type_e = "NONLINEAR_LS"
    mpc.cost.W_0 = w_su
    mpc.cost.W = w_su
    mpc.cost.W_e = w_e_su
    mpc.cost.yref_0 = np.zeros(6)
    mpc.cost.yref = np.zeros(6)
    mpc.cost.yref_e = np.zeros(5)

    # NMPC constraints
    mpc.constraints.x0 = x0
    mpc.constraints.idxbu = np.array([0])
    mpc.constraints.lbu = np.array([-u_max])
    mpc.constraints.ubu = -mpc.constraints.lbu
    mpc.constraints.idxbx = np.array([0])
    mpc.constraints.lbx = np.array([-theta0_max])
    mpc.constraints.ubx = -mpc.constraints.lbx

    # NMPC integrator and solver settings
    # The STM32 build sets the RK4 substeps and QP iteration limit in nmpc_config.h.
    options = mpc.solver_options
    options.N_horizon = n
    options.tf = ts * n
    options.integrator_type = "ERK"
    options.sim_method_num_stages = 4
    options.sim_method_num_steps = 4
    options.hessian_approx = "EXACT"
    options.regularize_method = "MIRROR"
    options.reg_epsilon = config["regularization"]["swing"]
    options.qp_solver_iter_max = 10
    options.nlp_solver_type = "SQP_RTI"
    options.qp_solver = "FULL_CONDENSING_HPIPM"
    options.qp_solver_warm_start = 0
    options.timeout_heuristic = "ZERO"
    options.qp_solver_tol_stat = qp_tolerance
    options.qp_solver_tol_eq = qp_tolerance
    options.qp_solver_tol_ineq = qp_tolerance
    options.qp_solver_tol_comp = qp_tolerance

    # MHE discrete prediction model
    model = AcadosModel()
    model.name = "furuta_mhe"
    x = ca.SX.sym("x", 4)
    disturbance = ca.SX.sym("w", 2)
    applied_input = ca.SX.sym("p", 1)
    dt = ts
    # One RK4 step with a constant applied input and acceleration disturbances.
    k1 = furuta_rhs(x, applied_input[0], config, disturbance)
    k2 = furuta_rhs(x + dt * k1 / 2, applied_input[0], config, disturbance)
    k3 = furuta_rhs(x + dt * k2 / 2, applied_input[0], config, disturbance)
    k4 = furuta_rhs(x + dt * k3, applied_input[0], config, disturbance)
    model.x = x
    model.u = disturbance
    model.p = applied_input
    model.disc_dyn_expr = x + dt * (k1 + 2 * k2 + 2 * k3 + k4) / 6
    mhe = AcadosOcp()
    mhe.model = model
    mhe.code_export_directory = str(output_dir / "mhe")
    mhe.parameter_values = np.zeros(1)

    # MHE solver settings
    options = mhe.solver_options
    options.N_horizon = n_e
    options.tf = dt * n_e
    options.integrator_type = "DISCRETE"
    options.hessian_approx = "GAUSS_NEWTON"
    options.qp_solver_iter_max = 30
    options.cost_scaling = np.ones(n_e + 1)
    options.nlp_solver_type = "SQP_RTI"
    options.qp_solver = "FULL_CONDENSING_HPIPM"
    options.qp_solver_warm_start = 0
    options.timeout_heuristic = "ZERO"
    options.qp_solver_tol_stat = qp_tolerance
    options.qp_solver_tol_eq = qp_tolerance
    options.qp_solver_tol_ineq = qp_tolerance
    options.qp_solver_tol_comp = qp_tolerance

    # All stages measure both angles. Running stages penalize disturbances.
    # The first stage additionally penalizes the four-state arrival residual.
    angle_rows = np.array([[1.0, 0.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0]])
    mhe.cost.cost_type_0 = "LINEAR_LS"
    mhe.cost.Vx_0 = np.vstack((angle_rows, np.zeros((2, 4)), np.eye(4)))
    mhe.cost.Vu_0 = np.vstack((np.zeros((2, 2)), np.eye(2), np.zeros((4, 2))))
    mhe.cost.W_0 = np.eye(8)
    mhe.cost.yref_0 = np.zeros(8)

    mhe.cost.cost_type = "LINEAR_LS"
    mhe.cost.Vx = np.vstack((angle_rows, np.zeros((2, 4))))
    mhe.cost.Vu = np.vstack((np.zeros((2, 2)), np.eye(2)))
    mhe.cost.W = np.eye(4)
    mhe.cost.yref = np.zeros(4)

    mhe.cost.cost_type_e = "LINEAR_LS"
    mhe.cost.Vx_e = angle_rows
    mhe.cost.W_e = np.eye(2)
    mhe.cost.yref_e = np.zeros(2)

    # Generate the NMPC and MHE solvers.
    previous_dir = Path.cwd()
    try:
        os.chdir(output_dir)
        for name, ocp in [("mpc", mpc), ("mhe", mhe)]:
            AcadosOcpSolver.generate(ocp, json_file=str(output_dir / (name + ".json")))
    finally:
        os.chdir(previous_dir)

    apply_firmware_options(output_dir)
    # Copy the generated C sources and headers into the STM32 project.
    weights = {
        "swing": w_su,
        "swing_terminal": w_e_su,
        "stabilization": w_stab,
        "stabilization_terminal": w_e_stab,
    }
    write_firmware_headers(output_dir, config, weights)
    if args.install or args.output is None:
        install_sources(ROOT, output_dir)
        print("Copied generated NMPC and MHE sources and headers into the STM32 project.")
    print("Generated NMPC and MHE:", output_dir)

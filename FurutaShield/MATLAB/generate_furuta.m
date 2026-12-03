% FurutaShield NMPC and MHE code generation for STM32.
% x = [theta0; dtheta0; theta1; dtheta1], u = ddtheta0.
% The pendulum angle is zero upright and pi downward.

[shieldDir, outputDir] = setupGeneration();
import casadi.*

%% Controller and estimator settings

Ts = 0.02;                  % Sampling period [s], matches the STM32 control loop.
N = 10;                     % NMPC prediction horizon in samples.
N_e = 8;                    % MHE estimation horizon in samples.
U_max = 100;                % Arm acceleration limit [rad/s^2].
theta0_max = 3*pi;           % Arm angle limit [rad].
x0 = [0; 0; pi - 0.05; 0];   % Initial state in the generated OCP.
qpTolerance = 1e-6;

assert(Ts == 0.02 && N == 10, 'This firmware release uses Ts = 20 ms and N = 10.');

config.input_limit = U_max;
config.arm_limit = theta0_max;
config.capture_angle = 0.3;  % Switch to stabilization within this angle [rad].
config.regularization.swing = 0.1;
config.regularization.stabilization = 0.03;

% Physical coefficients used by the NMPC, MHE and firmware model.
config.model.m = 0.015;         % Pendulum mass [kg].
config.model.l = 0.115;         % Pivot to pendulum center of mass [m].
config.model.arm_length = 0.073; % Arm length [m].
config.model.inertia = 0.000107; % Pendulum inertia about its center of mass [kg*m^2].
config.model.damping = 1e-6;
config.model.g = 9.81;

% Standard deviations used by the firmware estimators.
config.estimator.arm_accel_sigma = 2;
config.estimator.pendulum_accel_sigma = 2;
config.estimator.swing_accel_sigma = 40;
config.estimator.arm_angle_sigma = 0.0004;
config.estimator.pendulum_angle_sigma = 0.0024;

%% NMPC model

x = SX.sym('x', 4);
u = SX.sym('u', 1);
xdot = SX.sym('xdot', 4);

model = AcadosModel();
model.name = 'FurutaShield';
model.x = x;
model.u = u;
model.xdot = xdot;
model.f_expl_expr = furuta_rhs(x, u, config);
model.f_impl_expr = xdot - model.f_expl_expr;

%% NMPC cost residuals

model.cost_y_expr = [
    x(1);              % Arm angle.
    x(2);              % Arm angular velocity.
    sin(x(3));         % Upright stabilization.
    1 - cos(x(3));     % Periodic upright error used for swing-up.
    x(4);              % Pendulum angular velocity.
    u                  % Arm acceleration.
];
model.cost_y_expr_0 = model.cost_y_expr;
model.cost_y_expr_e = model.cost_y_expr(1:5);

yref = zeros(6, 1);
yref_e = zeros(5, 1);

%% NMPC weight matrices
% Weights follow the residual order above. The terminal cost omits u.

W_su = diag([
    2;        % Arm angle.
    0.3;      % Arm angular velocity.
    30;       % sin(theta1).
    1000;     % 1 - cos(theta1).
    1;        % Pendulum angular velocity.
    0.01      % Arm acceleration.
]);
W_e_su = diag([20; 2; 100; 4000; 30]);

W_stab = diag([224; 50; 10000; 3; 1; 0.065]);
W_e_stab = diag([224; 50; 10000; 5; 4]);

%% NMPC optimal control problem
% The generated solver starts with swing-up weights. The firmware switches modes.

mpc = AcadosOcp();
mpc.model = model;
mpc.code_export_directory = 'mpc';
mpc.json_file = 'mpc.json';

mpc.cost.cost_type_0 = 'NONLINEAR_LS';
mpc.cost.cost_type = 'NONLINEAR_LS';
mpc.cost.cost_type_e = 'NONLINEAR_LS';
mpc.cost.W_0 = W_su;
mpc.cost.W = W_su;
mpc.cost.W_e = W_e_su;
mpc.cost.yref_0 = yref;
mpc.cost.yref = yref;
mpc.cost.yref_e = yref_e;

%% NMPC constraints
% acados uses zero-based component indices. State index 0 is the arm angle.

mpc.constraints.x0 = x0;
mpc.constraints.idxbu = 0;
mpc.constraints.lbu = -U_max;
mpc.constraints.ubu = U_max;
mpc.constraints.idxbx = 0;
mpc.constraints.lbx = -theta0_max;
mpc.constraints.ubx = theta0_max;

%% NMPC integrator and solver settings
% The STM32 build sets the RK4 substeps and QP iteration limit in nmpc_config.h.

options = mpc.solver_options;
options.N_horizon = N;
options.tf = Ts * N;
options.integrator_type = 'ERK';
options.sim_method_num_stages = 4;
options.sim_method_num_steps = 4;
options.nlp_solver_type = 'SQP_RTI';
options.qp_solver = 'FULL_CONDENSING_HPIPM';
options.hessian_approx = 'EXACT';
options.regularize_method = 'MIRROR';
options.reg_epsilon = config.regularization.swing;
options.qp_solver_iter_max = 10;
options.qp_solver_warm_start = 0;
options.timeout_heuristic = 'ZERO';
options.qp_solver_tol_stat = qpTolerance;
options.qp_solver_tol_eq = qpTolerance;
options.qp_solver_tol_ineq = qpTolerance;
options.qp_solver_tol_comp = qpTolerance;

%% MHE discrete prediction model
x = SX.sym('x', 4);
disturbance = SX.sym('w', 2);
appliedInput = SX.sym('p', 1);
dt = Ts;

% One RK4 step with the recorded input and both acceleration disturbances.
k1 = furuta_rhs(x, appliedInput, config, disturbance);
k2 = furuta_rhs(x + dt*k1/2, appliedInput, config, disturbance);
k3 = furuta_rhs(x + dt*k2/2, appliedInput, config, disturbance);
k4 = furuta_rhs(x + dt*k3, appliedInput, config, disturbance);

model = AcadosModel();
model.name = 'furuta_mhe';
model.x = x;
model.u = disturbance;
model.p = appliedInput;
model.disc_dyn_expr = x + dt*(k1 + 2*k2 + 2*k3 + k4)/6;

mhe = AcadosOcp();
mhe.model = model;
mhe.parameter_values = 0;
mhe.code_export_directory = 'mhe';
mhe.json_file = 'mhe.json';

%% MHE solver settings
options = mhe.solver_options;
options.N_horizon = N_e;
options.tf = dt * N_e;
options.integrator_type = 'DISCRETE';
options.nlp_solver_type = 'SQP_RTI';
options.qp_solver = 'FULL_CONDENSING_HPIPM';
options.hessian_approx = 'GAUSS_NEWTON';
options.qp_solver_iter_max = 30;
options.cost_scaling = ones(N_e + 1, 1);
options.qp_solver_warm_start = 0;
options.timeout_heuristic = 'ZERO';
options.qp_solver_tol_stat = qpTolerance;
options.qp_solver_tol_eq = qpTolerance;
options.qp_solver_tol_ineq = qpTolerance;
options.qp_solver_tol_comp = qpTolerance;

%% MHE measurement, disturbance and arrival costs
% Each stage measures both angles. Running stages also penalize the two
% disturbances. The first stage adds the four-state arrival residual.
angleRows = [1 0 0 0; 0 0 1 0];
mhe.cost.cost_type_0 = 'LINEAR_LS';
mhe.cost.Vx_0 = [angleRows; zeros(2, 4); eye(4)];
mhe.cost.Vu_0 = [zeros(2); eye(2); zeros(4, 2)];
mhe.cost.W_0 = eye(8);
mhe.cost.yref_0 = zeros(8, 1);

mhe.cost.cost_type = 'LINEAR_LS';
mhe.cost.Vx = [angleRows; zeros(2, 4)];
mhe.cost.Vu = [zeros(2); eye(2)];
mhe.cost.W = eye(4);
mhe.cost.yref = zeros(4, 1);

mhe.cost.cost_type_e = 'LINEAR_LS';
mhe.cost.Vx_e = angleRows;
mhe.cost.W_e = eye(2);
mhe.cost.yref_e = zeros(2, 1);

%% Generate the NMPC and MHE solvers
% acados resolves the export directories relative to the working directory.
previousDir = pwd;
cd(outputDir);
try
    for problem = {mpc, mhe}
        ocp = problem{1};
        ocp.make_consistent();
        ocp.generate_external_functions();
        ocp.dump_to_json();
        ocp.render_templates();
    end
catch err
    cd(previousDir);
    rethrow(err);
end
cd(previousDir);

%% Copy generated C sources and headers into the STM32 project
install_furuta_sources;
fprintf('Copied generated NMPC and MHE sources and headers into %s\n', shieldDir);

function [shieldDir, outputDir] = setupGeneration()
% Make the model and generator available and prepare the output folder.
    matlabDir = fileparts(mfilename('fullpath'));
    % Keep the model on the path when generation switches to the output directory.
    addpath(matlabDir);
    shieldDir = fileparts(matlabDir);
    root = fileparts(shieldDir);
    acados = fullfile(root, 'build', 'acados');
    assert(isfolder(fullfile(acados, 'interfaces')), ...
        'Prepare dependencies from the repository root: python tools/prepare_acados.py');
    addpath(fullfile(acados, 'interfaces', 'acados_matlab_octave'));
    addpath(fullfile(acados, 'external', 'jsonlab'));

    casadiDir = getenv('CASADI_MATLAB_DIR');
    if isempty(casadiDir)
        casadiDir = fullfile(root, 'FurutaShield', 'MATLAB', 'casadi');
    end
    if isfolder(casadiDir)
        addpath(casadiDir);
    end
    assert(exist('casadi.SX', 'class') == 8 || exist('casadi.SX', 'file') ~= 0, ...
        ['CasADi for MATLAB is missing. Follow README.md > Generate with MATLAB > step 1, ' ...
         'or set CASADI_MATLAB_DIR to your existing CasADi 3.7.2 MATLAB directory.']);

    renderer = 't_renderer';
    if ispc
        renderer = 't_renderer.exe';
    end
    setenv('ACADOS_INSTALL_DIR', acados);
    setenv('ACADOS_SOURCE_DIR', acados);
    setenv('ENV_RUN', 'true');
    setenv('TERA_PATH', fullfile(acados, 'bin', renderer));

    outputDir = fullfile(matlabDir, 'build', 'generated');
    if ~isfolder(outputDir)
        mkdir(outputDir);
    end
end

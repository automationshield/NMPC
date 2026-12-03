%% Install the solvers prepared by generate_furuta.m
% Uses the output path, model parameters and weight matrices from generate_furuta.m.

%% Firmware solver options
% Expose the same compile-time solver options as Python/generation.py.
sourceFile = fullfile(outputDir, 'mpc', 'acados_solver_FurutaShield.c');
source = fileread(sourceFile);
solverHeader = '#include "acados_solver_FurutaShield.h"';
source = strrep(source, solverHeader, ...
    sprintf('%s\n#include "nmpc_qp_config.h"', solverHeader));

optionMacros = {
    'nlp_solver_exact_hessian', 'DEF_NMPC_EXACT_HESSIAN'
    'sim_method_num_steps',     'DEF_NMPC_INTEGRATION_STEPS'
    'qp_solver_iter_max',       'DEF_NMPC_QP_ITER_MAX'
};
for i = 1:size(optionMacros, 1)
    option = optionMacros{i, 1};
    macro = optionMacros{i, 2};
    pattern = ['(int ' option ' = )\d+;'];
    assert(numel(regexp(source, pattern)) == 1, 'Expected one generated option: %s.', option);
    source = regexprep(source, pattern, ['$1' macro ';']);
end
solverText = source;

%% Firmware headers for weights and model parameters
preamble = sprintf('#pragma once\n/* Generated from the generation script; do not edit. */\n');
weightMatrices = {
    'SWING', W_su
    'SWING_TERMINAL', W_e_su
    'STABILIZATION', W_stab
    'STABILIZATION_TERMINAL', W_e_stab
};
lines = cell(1, size(weightMatrices, 1));
for i = 1:size(weightMatrices, 1)
    name = weightMatrices{i, 1};
    diagonal = diag(weightMatrices{i, 2});
    values = arrayfun(@(v) sprintf('%.17g', v), diagonal, 'UniformOutput', false);
    lines{i} = sprintf('static const double NMPC_W_%s[%d] = {%s};\n', ...
        name, numel(diagonal), strjoin(values, ', '));
end
weightHeader = [sprintf('#pragma once\n/* Edit the weight matrices in the generation script. */\n') lines{:}];

model = config.model;
inertia = model.inertia + model.m * model.l^2;
parameters = {
    'NMPC_MODEL_K',              model.m * model.l / inertia
    'NMPC_MODEL_DAMPING',        model.damping / inertia
    'NMPC_MODEL_G',              model.g
    'NMPC_MODEL_ARM_LENGTH',     model.arm_length
    'NMPC_MODEL_PEND_LENGTH',    model.l
    'NMPC_INPUT_LIMIT',          config.input_limit
    'NMPC_ARM_LIMIT',            config.arm_limit
    'NMPC_CAPTURE_ANGLE',        config.capture_angle
    'DEF_NMPC_SWING_REG_EPSILON', config.regularization.swing
    'DEF_NMPC_STAB_REG_EPSILON',  config.regularization.stabilization
};
noise = {
    'ARM_ACCEL_SIGMA',     config.estimator.arm_accel_sigma
    'PEND_ACCEL_SIGMA',    config.estimator.pendulum_accel_sigma
    'SWING_ACCEL_SIGMA',   config.estimator.swing_accel_sigma
    'ARM_MEAS_SIGMA_RAD',  config.estimator.arm_angle_sigma
    'PEND_MEAS_SIGMA_RAD', config.estimator.pendulum_angle_sigma
};
for i = 1:size(noise, 1)
    parameters(end+1, :) = {['DEF_EKF_' noise{i, 1}], noise{i, 2}};
    parameters(end+1, :) = {['DEF_MHE_' noise{i, 1}], noise{i, 2}};
end
lines = cell(size(parameters, 1), 1);
for i = 1:size(parameters, 1)
    lines{i} = sprintf('#define %s %.17g\n', parameters{i, 1}, parameters{i, 2});
end
parameterHeader = [preamble lines{:}];

filesToWrite = {
    sourceFile, solverText
    fullfile(outputDir, 'nmpc_weights.h'), weightHeader
    fullfile(outputDir, 'nmpc_parameters.h'), parameterHeader
};
for i = 1:size(filesToWrite, 1)
    file = filesToWrite{i, 1};
    fid = fopen(file, 'w');
    assert(fid >= 0, 'Cannot write %s.', file);
    fprintf(fid, '%s', filesToWrite{i, 2});
    assert(fclose(fid) == 0, 'Cannot close %s.', file);
end

%% Copy sources used by both IDEs
target = fullfile(shieldDir, 'Firmware', 'acados_generated');
for solver = {'mpc', 'mhe'}
    base = fullfile(outputDir, solver{1});
    files = [dir(fullfile(base, '**', '*.c')); dir(fullfile(base, '**', '*.h'))];
    for i = 1:numel(files)
        file = files(i);
        if startsWith(file.name, {'main_', 'acados_mex_'}) || contains(file.folder, 'CMakeFiles')
            continue;
        end
        source = fullfile(file.folder, file.name);
        relativePath = erase(source, [base filesep]);
        destination = fullfile(target, solver{1}, relativePath);
        if ~isfolder(fileparts(destination))
            mkdir(fileparts(destination));
        end
        copyfile(source, destination);
    end
end
copyfile(fullfile(outputDir, 'nmpc_weights.h'), fullfile(shieldDir, 'Config', 'nmpc_weights.h'));
copyfile(fullfile(outputDir, 'nmpc_parameters.h'), fullfile(shieldDir, 'Config', 'nmpc_parameters.h'));

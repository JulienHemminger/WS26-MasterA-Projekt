% Verification script for compute_static_muscle_equilibrium.
project_root = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(project_root, 'src'));
addpath(fullfile(project_root, 'src', 'init_muscles'));
addpath(fullfile(project_root, 'src', 'control'));

run(fullfile(project_root, 'src', 'init.m'));

muscles(1).name = 'MEE';
muscles(1).parameters = Param_Mus_MEE;
muscles(1).mtc_length_m = Param_Mus_MEE.l_MTC_init;
muscles(2).name = 'MEF';
muscles(2).parameters = Param_Mus_MEF;
muscles(2).mtc_length_m = Param_Mus_MEF.l_MTC_init;

moment_arms_m = [0.025, -0.025];
reference_stimulus = [0.25; 0.35];
reference_forces = zeros(numel(muscles), 1);
for index = 1:numel(muscles)
    muscle = muscles(index);
    stimulus = reference_stimulus(index);
    fiber_upper_bound = min(muscle.mtc_length_m, ...
        muscle.parameters.ActDyn.k * muscle.parameters.CE.l_CEopt * (1 - 1e-10));
    force_residual = @(fiber_length) ...
        init_muscle_force_equilib_with_Hatze_ActDyn( ...
            fiber_length, muscle.mtc_length_m, stimulus, ...
            muscle.parameters, muscle.parameters.ActDyn);
    fiber_length = fzero(force_residual, [0, fiber_upper_bound]);
    [~, reference_forces(index)] = ...
        init_muscle_force_equilib_with_Hatze_ActDyn( ...
            fiber_length, muscle.mtc_length_m, stimulus, ...
            muscle.parameters, muscle.parameters.ActDyn);
end
target_torque_Nm = moment_arms_m * reference_forces;

equilibrium = compute_static_muscle_equilibrium( ...
    target_torque_Nm, moment_arms_m, muscles);
assert(max(abs(equilibrium.torque_error_Nm)) <= 1e-3);
assert(all(equilibrium.stimulus >= 0 & equilibrium.stimulus <= 1));
assert(max(abs(equilibrium.force_equilibrium_residual_N)) <= 1e-6);

fprintf('Static muscle equilibrium verification passed.\n');

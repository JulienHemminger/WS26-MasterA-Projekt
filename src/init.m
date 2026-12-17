%% Initialization of muscle parameters
init_muscle_MEE;
init_muscle_MEF;
init_muscle_BEF;
init_muscle_BEE;
init_muscle_BIClong;
init_muscle_BICshort;
init_muscle_BRA;
init_muscle_BRD;
init_muscle_TRIlong;
init_muscle_TRIlat;
init_muscle_TRImed;
init_muscle_DELT1;
init_muscle_DELT2;
init_muscle_DELT3;
%% Controller initialization
controller_settings;
model_name = bdroot;
if isempty(model_name)
    error('Open the Simulink arm model before running init.m.');
end
configure_sinusoidal_controller(model_name, controller_period_min, controller_period_max);
%% Peturbation settings
perturbation_control;

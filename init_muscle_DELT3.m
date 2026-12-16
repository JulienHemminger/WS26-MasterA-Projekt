%% Initialization of the posterior deltoid
Param_Mus_DELT3.CE.F_max = 259.9;    % [N] Maximum isometric muscle force
Param_Mus_DELT3.CE.l_CEopt = 0.137; % [m] Optimal fiber length
Param_Mus_DELT3.SEE.l_SEE0 = 0.038; % [m] Rest length of the series elastic element

Param_Mus_DELT3 = Library_mtu_simulink_mtu_standard_parameters(Param_Mus_DELT3);
Param_Mus_DELT3.ActDyn = Library_mtu_simulink_actdyn_standard_parameters;

Param_Mus_DELT3.l_MTC_init = Param_Mus_DELT3.CE.l_CEopt + Param_Mus_DELT3.SEE.l_SEE0;
Param_Mus_DELT3.ActDyn.u_init = 0;
fhandle = @(l_CE) init_muscle_force_equilib_with_Hatze_ActDyn( ...
    l_CE, Param_Mus_DELT3.l_MTC_init, Param_Mus_DELT3.ActDyn.u_init, ...
    Param_Mus_DELT3, Param_Mus_DELT3.ActDyn);
Param_Mus_DELT3.CE.l_CE_init = fzero(fhandle, [0 Param_Mus_DELT3.l_MTC_init]);
clear fhandle

%% Initialization of the brachioradialis
Param_Mus_BRD.CE.F_max = 261.3;    % [N] Maximum isometric muscle force
Param_Mus_BRD.CE.l_CEopt = 0.173; % [m] Optimal fiber length
Param_Mus_BRD.SEE.l_SEE0 = 0.133; % [m] Rest length of the series elastic element

Param_Mus_BRD = Library_mtu_simulink_mtu_standard_parameters(Param_Mus_BRD);
Param_Mus_BRD.ActDyn = Library_mtu_simulink_actdyn_standard_parameters;

Param_Mus_BRD.l_MTC_init = Param_Mus_BRD.CE.l_CEopt + Param_Mus_BRD.SEE.l_SEE0;
Param_Mus_BRD.ActDyn.u_init = 0;
fhandle = @(l_CE) init_muscle_force_equilib_with_Hatze_ActDyn( ...
    l_CE, Param_Mus_BRD.l_MTC_init, Param_Mus_BRD.ActDyn.u_init, ...
    Param_Mus_BRD, Param_Mus_BRD.ActDyn);
Param_Mus_BRD.CE.l_CE_init = fzero(fhandle, [0 Param_Mus_BRD.l_MTC_init]);
clear fhandle

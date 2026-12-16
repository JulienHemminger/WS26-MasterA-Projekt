%% Initialization of the middle deltoid
Param_Mus_DELT2.CE.F_max = 1142.6;    % [N] Maximum isometric muscle force
Param_Mus_DELT2.CE.l_CEopt = 0.108;  % [m] Optimal fiber length
Param_Mus_DELT2.SEE.l_SEE0 = 0.110;  % [m] Rest length of the series elastic element

Param_Mus_DELT2 = Library_mtu_simulink_mtu_standard_parameters(Param_Mus_DELT2);
Param_Mus_DELT2.ActDyn = Library_mtu_simulink_actdyn_standard_parameters;

Param_Mus_DELT2.l_MTC_init = Param_Mus_DELT2.CE.l_CEopt + Param_Mus_DELT2.SEE.l_SEE0;
Param_Mus_DELT2.ActDyn.u_init = 0;
fhandle = @(l_CE) init_muscle_force_equilib_with_Hatze_ActDyn( ...
    l_CE, Param_Mus_DELT2.l_MTC_init, Param_Mus_DELT2.ActDyn.u_init, ...
    Param_Mus_DELT2, Param_Mus_DELT2.ActDyn);
Param_Mus_DELT2.CE.l_CE_init = fzero(fhandle, [0 Param_Mus_DELT2.l_MTC_init]);
clear fhandle

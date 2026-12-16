%% Initialization of the brachialis
Param_Mus_BRA.CE.F_max = 987.3;    % [N] Maximum isometric muscle force
Param_Mus_BRA.CE.l_CEopt = 0.086; % [m] Optimal fiber length
Param_Mus_BRA.SEE.l_SEE0 = 0.054; % [m] Rest length of the series elastic element

Param_Mus_BRA = Library_mtu_simulink_mtu_standard_parameters(Param_Mus_BRA);
Param_Mus_BRA.ActDyn = Library_mtu_simulink_actdyn_standard_parameters;

Param_Mus_BRA.l_MTC_init = Param_Mus_BRA.CE.l_CEopt + Param_Mus_BRA.SEE.l_SEE0;
Param_Mus_BRA.ActDyn.u_init = 0;
fhandle = @(l_CE) init_muscle_force_equilib_with_Hatze_ActDyn( ...
    l_CE, Param_Mus_BRA.l_MTC_init, Param_Mus_BRA.ActDyn.u_init, ...
    Param_Mus_BRA, Param_Mus_BRA.ActDyn);
Param_Mus_BRA.CE.l_CE_init = fzero(fhandle, [0 Param_Mus_BRA.l_MTC_init]);
clear fhandle

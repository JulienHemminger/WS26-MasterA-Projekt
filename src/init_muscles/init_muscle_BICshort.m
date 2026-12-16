%% Initialization of the biceps short head
Param_Mus_BICshort.CE.F_max = 435.6;    % [N] Maximum isometric muscle force
Param_Mus_BICshort.CE.l_CEopt = 0.132; % [m] Optimal fiber length
Param_Mus_BICshort.SEE.l_SEE0 = 0.192; % [m] Rest length of the series elastic element

Param_Mus_BICshort = Library_mtu_simulink_mtu_standard_parameters(Param_Mus_BICshort);
Param_Mus_BICshort.ActDyn = Library_mtu_simulink_actdyn_standard_parameters;

Param_Mus_BICshort.l_MTC_init = Param_Mus_BICshort.CE.l_CEopt + Param_Mus_BICshort.SEE.l_SEE0;
Param_Mus_BICshort.ActDyn.u_init = 0;
fhandle = @(l_CE) init_muscle_force_equilib_with_Hatze_ActDyn( ...
    l_CE, Param_Mus_BICshort.l_MTC_init, Param_Mus_BICshort.ActDyn.u_init, ...
    Param_Mus_BICshort, Param_Mus_BICshort.ActDyn);
Param_Mus_BICshort.CE.l_CE_init = fzero(fhandle, [0 Param_Mus_BICshort.l_MTC_init]);
clear fhandle

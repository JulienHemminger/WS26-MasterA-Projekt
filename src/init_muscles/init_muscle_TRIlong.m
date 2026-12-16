%% Initialization of the triceps long head
Param_Mus_TRIlong.CE.F_max = 798.5;    % [N] Maximum isometric muscle force
Param_Mus_TRIlong.CE.l_CEopt = 0.134; % [m] Optimal fiber length
Param_Mus_TRIlong.SEE.l_SEE0 = 0.143; % [m] Rest length of the series elastic element

Param_Mus_TRIlong = Library_mtu_simulink_mtu_standard_parameters(Param_Mus_TRIlong);
Param_Mus_TRIlong.ActDyn = Library_mtu_simulink_actdyn_standard_parameters;

Param_Mus_TRIlong.l_MTC_init = Param_Mus_TRIlong.CE.l_CEopt + Param_Mus_TRIlong.SEE.l_SEE0;
Param_Mus_TRIlong.ActDyn.u_init = 0;
fhandle = @(l_CE) init_muscle_force_equilib_with_Hatze_ActDyn( ...
    l_CE, Param_Mus_TRIlong.l_MTC_init, Param_Mus_TRIlong.ActDyn.u_init, ...
    Param_Mus_TRIlong, Param_Mus_TRIlong.ActDyn);
Param_Mus_TRIlong.CE.l_CE_init = fzero(fhandle, [0 Param_Mus_TRIlong.l_MTC_init]);
clear fhandle

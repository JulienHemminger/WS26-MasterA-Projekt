%% Initialization of the triceps medial head
Param_Mus_TRImed.CE.F_max = 624.3;    % [N] Maximum isometric muscle force
Param_Mus_TRImed.CE.l_CEopt = 0.114; % [m] Optimal fiber length
Param_Mus_TRImed.SEE.l_SEE0 = 0.091; % [m] Rest length of the series elastic element

Param_Mus_TRImed = Library_mtu_simulink_mtu_standard_parameters(Param_Mus_TRImed);
Param_Mus_TRImed.ActDyn = Library_mtu_simulink_actdyn_standard_parameters;

Param_Mus_TRImed.l_MTC_init = Param_Mus_TRImed.CE.l_CEopt + Param_Mus_TRImed.SEE.l_SEE0;
Param_Mus_TRImed.ActDyn.u_init = 0;
fhandle = @(l_CE) init_muscle_force_equilib_with_Hatze_ActDyn( ...
    l_CE, Param_Mus_TRImed.l_MTC_init, Param_Mus_TRImed.ActDyn.u_init, ...
    Param_Mus_TRImed, Param_Mus_TRImed.ActDyn);
Param_Mus_TRImed.CE.l_CE_init = fzero(fhandle, [0 Param_Mus_TRImed.l_MTC_init]);
clear fhandle

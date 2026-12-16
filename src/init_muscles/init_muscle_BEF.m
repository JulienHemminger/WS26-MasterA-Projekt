%% Initialization of the biarticular elbow flexor
Param_Mus_BEF.CE.F_max = 414;       % [N] Maximum isometric muscle force
Param_Mus_BEF.CE.l_CEopt = 0.137;   % [m] Optimal fiber length
Param_Mus_BEF.SEE.l_SEE0 = 0.204;   % [m] Rest length of the series elastic element

Param_Mus_BEF = Library_mtu_simulink_mtu_standard_parameters(Param_Mus_BEF);
Param_Mus_BEF.ActDyn = Library_mtu_simulink_actdyn_standard_parameters;

Param_Mus_BEF.l_MTC_init = Param_Mus_BEF.CE.l_CEopt + Param_Mus_BEF.SEE.l_SEE0;
Param_Mus_BEF.ActDyn.u_init = 0;
fhandle = @(l_CE) init_muscle_force_equilib_with_Hatze_ActDyn( ...
    l_CE, Param_Mus_BEF.l_MTC_init, Param_Mus_BEF.ActDyn.u_init, ...
    Param_Mus_BEF, Param_Mus_BEF.ActDyn);
Param_Mus_BEF.CE.l_CE_init = fzero(fhandle, [0 Param_Mus_BEF.l_MTC_init]);
clear fhandle

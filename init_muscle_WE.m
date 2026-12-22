Param_Mus_WE.CE.F_max = 304.9;
Param_Mus_WE.CE.l_CEopt = 0.081;
Param_Mus_WE.SEE.l_SEE0 = 0.224;
Param_Mus_WE.r_wrist = -0.018;
Param_Mus_WE = Library_mtu_simulink_mtu_standard_parameters(Param_Mus_WE);
Param_Mus_WE.ActDyn = Library_mtu_simulink_actdyn_standard_parameters;
Param_Mus_WE.l_MTC_init = Param_Mus_WE.CE.l_CEopt + Param_Mus_WE.SEE.l_SEE0;
Param_Mus_WE.ActDyn.u_init = 0;
fhandle = @(l_CE)init_muscle_force_equilib_with_Hatze_ActDyn(l_CE, Param_Mus_WE.l_MTC_init, Param_Mus_WE.ActDyn.u_init, Param_Mus_WE, Param_Mus_WE.ActDyn);
Param_Mus_WE.CE.l_CE_init = fzero(fhandle, [0 Param_Mus_WE.l_MTC_init]);
clear fhandle

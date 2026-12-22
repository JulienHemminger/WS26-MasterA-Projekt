Param_Mus_WF.CE.F_max = 150.0;
Param_Mus_WF.CE.l_CEopt = 0.063;
Param_Mus_WF.SEE.l_SEE0 = 0.244;
Param_Mus_WF.r_wrist = 0.014;
Param_Mus_WF = Library_mtu_simulink_mtu_standard_parameters(Param_Mus_WF);
Param_Mus_WF.ActDyn = Library_mtu_simulink_actdyn_standard_parameters;
Param_Mus_WF.l_MTC_init = Param_Mus_WF.CE.l_CEopt + Param_Mus_WF.SEE.l_SEE0;
Param_Mus_WF.ActDyn.u_init = 0;
fhandle = @(l_CE)init_muscle_force_equilib_with_Hatze_ActDyn(l_CE, Param_Mus_WF.l_MTC_init, Param_Mus_WF.ActDyn.u_init, Param_Mus_WF, Param_Mus_WF.ActDyn);
Param_Mus_WF.CE.l_CE_init = fzero(fhandle, [0 Param_Mus_WF.l_MTC_init]);
clear fhandle

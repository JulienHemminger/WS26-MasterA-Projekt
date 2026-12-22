Param_Mus_SE.CE.F_max = 1142.6;
Param_Mus_SE.CE.l_CEopt = 0.137;
Param_Mus_SE.SEE.l_SEE0 = 0.038;
Param_Mus_SE.r_shoulder = -0.019;
Param_Mus_SE = Library_mtu_simulink_mtu_standard_parameters(Param_Mus_SE);
Param_Mus_SE.ActDyn = Library_mtu_simulink_actdyn_standard_parameters;
Param_Mus_SE.l_MTC_init = Param_Mus_SE.CE.l_CEopt + Param_Mus_SE.SEE.l_SEE0;
Param_Mus_SE.ActDyn.u_init = 0;
fhandle = @(l_CE)init_muscle_force_equilib_with_Hatze_ActDyn(l_CE, Param_Mus_SE.l_MTC_init, Param_Mus_SE.ActDyn.u_init, Param_Mus_SE, Param_Mus_SE.ActDyn);
Param_Mus_SE.CE.l_CE_init = fzero(fhandle, [0 Param_Mus_SE.l_MTC_init]);
clear fhandle

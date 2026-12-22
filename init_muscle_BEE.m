Param_Mus_BEE.CE.F_max = 798.5;
Param_Mus_BEE.CE.l_CEopt = 0.134;
Param_Mus_BEE.SEE.l_SEE0 = 0.143;
Param_Mus_BEE.r_shoulder = -0.021;
Param_Mus_BEE.r_elbow = -0.021;
Param_Mus_BEE = Library_mtu_simulink_mtu_standard_parameters(Param_Mus_BEE);
Param_Mus_BEE.ActDyn = Library_mtu_simulink_actdyn_standard_parameters;
Param_Mus_BEE.l_MTC_init = Param_Mus_BEE.CE.l_CEopt + Param_Mus_BEE.SEE.l_SEE0;
Param_Mus_BEE.ActDyn.u_init = 0;
fhandle = @(l_CE)init_muscle_force_equilib_with_Hatze_ActDyn(l_CE, Param_Mus_BEE.l_MTC_init, Param_Mus_BEE.ActDyn.u_init, Param_Mus_BEE, Param_Mus_BEE.ActDyn);
Param_Mus_BEE.CE.l_CE_init = fzero(fhandle, [0 Param_Mus_BEE.l_MTC_init]);
clear fhandle

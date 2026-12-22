%Param_Mus_EE.CE.F_max = 1600;
%Param_Mus_EE.CE.l_CEopt = 0.114;
%Param_Mus_EE.SEE.l_SEE0 = 0.098;
%Param_Mus_EE.r_elbow = 0.021;

Param_Mus_EE.CE.F_max = 1200.0;
Param_Mus_EE.CE.l_CEopt = 0.114;
Param_Mus_EE.SEE.l_SEE0 = 0.098;
Param_Mus_EE.r_elbow = -0.021;
Param_Mus_EE = Library_mtu_simulink_mtu_standard_parameters(Param_Mus_EE);
Param_Mus_EE.ActDyn = Library_mtu_simulink_actdyn_standard_parameters;
Param_Mus_EE.l_MTC_init = Param_Mus_EE.CE.l_CEopt + Param_Mus_EE.SEE.l_SEE0;
Param_Mus_EE.ActDyn.u_init = 0;
fhandle = @(l_CE)init_muscle_force_equilib_with_Hatze_ActDyn(l_CE, Param_Mus_EE.l_MTC_init, Param_Mus_EE.ActDyn.u_init, Param_Mus_EE, Param_Mus_EE.ActDyn);
Param_Mus_EE.CE.l_CE_init = fzero(fhandle, [0 Param_Mus_EE.l_MTC_init]);
clear fhandle

Param_Mus_SF.CE.F_max = 1142.6;
Param_Mus_SF.CE.l_CEopt = 0.098;
Param_Mus_SF.SEE.l_SEE0 = 0.093;
Param_Mus_SF.r_shoulder = 0.019;
Param_Mus_SF = Library_mtu_simulink_mtu_standard_parameters(Param_Mus_SF);
Param_Mus_SF.ActDyn = Library_mtu_simulink_actdyn_standard_parameters;
Param_Mus_SF.l_MTC_init = Param_Mus_SF.CE.l_CEopt + Param_Mus_SF.SEE.l_SEE0;
Param_Mus_SF.ActDyn.u_init = 0;
fhandle = @(l_CE)init_muscle_force_equilib_with_Hatze_ActDyn(l_CE, Param_Mus_SF.l_MTC_init, Param_Mus_SF.ActDyn.u_init, Param_Mus_SF, Param_Mus_SF.ActDyn);
Param_Mus_SF.CE.l_CE_init = fzero(fhandle, [0 Param_Mus_SF.l_MTC_init]);
clear fhandle

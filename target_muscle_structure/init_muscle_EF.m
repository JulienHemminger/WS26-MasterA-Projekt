%Param_Mus_EF.CE.F_max = 1700;
%Param_Mus_EF.CE.l_CEopt = 0.086;
%Param_Mus_EF.SEE.l_SEE0 = 0.054;
%Param_Mus_EF.r_elbow = -0.025;


Param_Mus_EF.CE.F_max = 30000; %idk why but i gotta make it this high to fully fold
Param_Mus_EF.CE.l_CEopt = 0.086;
Param_Mus_EF.SEE.l_SEE0 = 0.054;
Param_Mus_EF.r_elbow = -0.025;
Param_Mus_EF = Library_mtu_simulink_mtu_standard_parameters(Param_Mus_EF);
Param_Mus_EF.ActDyn = Library_mtu_simulink_actdyn_standard_parameters;
Param_Mus_EF.l_MTC_init = Param_Mus_EF.CE.l_CEopt + Param_Mus_EF.SEE.l_SEE0;
Param_Mus_EF.ActDyn.u_init = 0;
fhandle = @(l_CE)init_muscle_force_equilib_with_Hatze_ActDyn(l_CE, Param_Mus_EF.l_MTC_init, Param_Mus_EF.ActDyn.u_init, Param_Mus_EF, Param_Mus_EF.ActDyn);
Param_Mus_EF.CE.l_CE_init = fzero(fhandle, [0 Param_Mus_EF.l_MTC_init]);
clear fhandle

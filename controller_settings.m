%% Controller Setting
% Use this script to set different parameters for your controller

%% Extensor controller parameter
mode_MEF = 3; %(), switch index extensor controller: 1 = Feedforward control, 2 = Feedback control, 3 = Feedforward + feedback control

% Feedforward control
u_open_MEF = 0.5;  %(), feedforward stimulus for extensor muscle

% Feedback control (stretch reflex)
lambda_MEF = 0.05; %(m), target length for the stretch reflex in the extensor muscle
k_MEF = 10;     %(), gain for the stretch reflex in the extensor muscle



%% Flexor controller parameter
mode_MEE = 3; %(), switch index flexor controller: 1 = Feedforward control, 2 = Feedback control, 3 = Feedforward + feedback control

% Feedforward control
u_open_MEE = 0.2;  %(), feedforward stimulus for flexor muscle

% Feedback control (stretch reflex)
lambda_MEE = 0.1; %(m), target length for the stretch reflex in the flexor muscle
k_MEE = 10;     %(), gain for the stretch reflex in the flexor muscle
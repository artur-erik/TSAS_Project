clear; clc;

% Quaternions controller parameters

Kp_craft = 0.6;
Kd_craft = 0.7;

q_init = [1; 0; 0; 0];
q_ref = [0.1118796; 0.0372932; 0.0559398; 0.9914449];

% Device parameters

Inertia = diag([2, 1.5, 1]);
Inertia_inv = inv(Inertia);
Ir = 0.001; % Reaction wheel inertia

% Motor parameters 
% For Maxon motor: https://www.maxongroup.com/maxon/view/category/motor?target=filter&filterCategory%5B%5D=ecmotor&filterCategory%5B%5D=ECX&q=#

Vmax = 48;
N = 8;
Kt = 62.4 * 1e-3;
R_terminal = 0.144;
L_terminal = 0.234 * 1e-3;
Jmotor = 170 * 1e-7;

Pmax = 400;
PM = Kt/(1.5*N)
Tmax = 4.8;
Vdc = 10;



IR = Ir + Jmotor;
Rs = R_terminal / 2; 
Ld = L_terminal / 2;
Lq = Ld;
L0 = Ld;

% FOC parameters

Tsc = 5e-5;
fsw = 20000;
Kp_id = 0.25;
Ki_id = 150;
Kp_iq = 0.25;
Ki_iq = 150;
Kp_w = 0.05;
Ki_w = 0.5;
Kaw_id = 4;
Kaw_iq = 4;
Kaw_w = 20;


% Distribution Matrix

beta_deg = 45;
gamma_deg = 45;

ca = cosd(beta_deg);
sa = sind(beta_deg);
cg = cosd(gamma_deg);
sg = sind(gamma_deg);

Aw_T = [cg*ca,  cg*sa,  sg;
       -cg*ca,  cg*sa,  sg;
       -cg*ca, -cg*sa,  sg;
	cg*ca, -cg*sa,  sg];
Aw = Aw_T';

% ACS Matrix Calculations

J_plus = pinv(Aw);

% Simulation settings

Ts = 5e-06;
max_alpha = 50;

% System Controller Gains

Kp_val = 0.005;
Ki_val = 0;
Kd_val = 0.00001;

% Motors Controller Gains

KpM_val = 0.05;
KiM_val = 0;
KdM_val = 0;

% Low pass filter

w_lp = 2*pi*100;


input = 2;

disp("TSAS: Initialization complete.");
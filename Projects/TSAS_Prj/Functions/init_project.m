clear; clc;

% Device parameters

Inertia = diag([2, 1.5, 1]);
Inertia_inv = inv(Inertia);
Ir = 0.003; % Reaction wheel inertia

% Quaternions controller parameters

zeta = 1.0;
t_settle = 1.9;
wn = 4 / (zeta * t_settle);
J_design = max(diag(Inertia));

Kp_craft = 2 * wn^2 * J_design * eye(3);
Kd_craft = 2 * zeta * wn * J_design * eye(3);

q_init = [1; 0; 0; 0];
q_ref = [0.556; 0.184; 0.533; 0.612];
% q_ref = [0.1118796; 0.0372932; 0.0559398; 0.9914449];

% Motor parameters 
% For Maxon motor: https://www.maxongroup.com/maxon/view/category/motor?target=filter&filterCategory%5B%5D=ecmotor&filterCategory%5B%5D=ECX&q=#

Vnom = 48;
Vmax = Vnom;
Vdc = 10;

p = 8;
N = p;

torque_constant = 62.4e-3;
back_emf_constant = torque_constant;
Kt = torque_constant;
Kb = back_emf_constant;

R_terminal = 0.144;
L_terminal = 0.234e-3;
Jmotor = 170e-7;

Rs = R_terminal / 2;
Ld = L_terminal / 2;
Lq = Ld;
L0 = Ld;
J = Jmotor;
IR = Ir + Jmotor;


pm_flux_linkage = Kb / p;
PM = pm_flux_linkage;

Pmax = 400;
Tmax = 4.8;

% FOC parameters


fsw = 20000;
Tsc = 1 / fsw;
i_loop_bw_hz = 2000;
wc_i = 2*pi*i_loop_bw_hz;

Kp_id = wc_i * Ld;
Ki_id = wc_i * Rs;
Kp_iq = wc_i * Lq;
Ki_iq = wc_i * Rs;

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
% Ts = 5e-06;
% PMSM_FOC_v2 standalone test input

Tref_test = 0.1; % N*m, constant torque command for standalone motor testing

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
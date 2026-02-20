% PMSM Parameters
Rs = 1.9; % Stator resistance (ohm)
Ld = 0.015; % d-axis inductance (H)
Lq = 0.031; % q-axis inductance (H)
P = 4; % Number of poles
J = 0.0005; % Moment of inertia (kg.m^2)
B = 0.003; % Friction coefficient (N.m.s/rad)
lamda = 0.227; % Flux linkage (Wb)
wm = 2000; % Reference mechanical speed (rad/s)
% Torque constant
Kt = (3/2) * (P/2) * lamda;
Vdc = 200;
Ts = 0.0001;

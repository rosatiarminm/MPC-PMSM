function [sys, x0, str, ts] = PMSM_MPC_Controller(t, x, u, flag); 
 
switch flag  
    case 0   % Initialization  
        sizes = simsizes;  
        sizes.NumContStates = 0;  
        sizes.NumDiscStates = 2;     % State dimensions  
        sizes.NumOutputs = 1;         % Outputs: Control input and delta control  
        sizes.NumInputs = 2;          % Inputs: Reference speed and current speed  
        sizes.DirFeedthrough = 1;  
        sizes.NumSampleTimes = 1;  
        
        sys = simsizes(sizes);  
        str = [];  
        x0 = [0; 0];                 % Initial state  
        ts = [-1 0];                 % Sampling time  
        
    case 3   % Main MPC Calculation  
        % Persistent variables for tracking state  
        persistent Speed D DeltaD Xf  
        
        % Initialize if empty  
        if isempty(Speed), Speed = 0; end  
        if isempty(D), D = 0; end  
        if isempty(DeltaD), DeltaD = [0; 0]; end  
        if isempty(Xf), Xf = [0; 0]; end  
        
        % Inputs  
        wm_ref = u(1);   % Reference mechanical speed  
        wm_current = u(2);  % Current mechanical speed  
        
        
% Motor Parameters (as provided)  
  
Rs = 1.9;      % Stator resistance (ohm)  
Ld = 0.015;    % d-axis inductance (H)  
Lq = 0.031;    % q-axis inductance (H)  
P = 4;         % Number of poles  
J = 0.0005;    % Moment of inertia (kg.m^2)  
B = 0.003;     % Friction coeffic% Skrip Pengujian PMSM_MPC_Controller   
lamda = 0.227; % Flux linkage (Wb)  
Kt = (3/2) * (P/2) * lamda; % Torque constant  
Vdc = 200;     % DC voltage  
Ts = 0.0001;   % Sampling time  

% Discrete State-Space Matrices (as provided)  
persistent Ap Bp Cp Dp Np Nc  
Ap = [0.994];   % A matrix  
Bp = [1.361];   % B matrix  
Cp = [1];       % C matrix  
Dp = 0;         % D matrix   
Np = 5;         % Prediction horizon  
Nc = 3;         % Control horizon 
        
        % Predefined MPC matrices (you might need to tune these)  
Phi_F = [73.093386158290940,20.267293716613153;53.267300004001456,13.538524865808000;34.683539285400386,8.139361032000000];  
        
Phi_Phi = [1.001541166474771e+02,72.987990548742450,47.524125258264920;72.987990548742450,54.877786399911415,36.658265123421444;47.524125258264920,36.658265123421444,25.726816295611112]; 

Phi_R = [20.267293716613153;13.538524865808000;8.139361032000000];  

% MPC Tuning Parameters  
        R_mpc = eye(Nc);  % Input penalty matrix  
          
        
        % MPC Control Calculation  
        r_ki = wm_ref;  % Reference setpoint  
        
        % Compute delta control input 
        term1 = Phi_R * r_ki;  
        term2 = Phi_F * Xf;  

        DeltaD = inv(Phi_Phi + R_mpc) * (term1 - term2); 
        
        % Robust input calculation  
%         try  
%             DeltaD = inv(Phi_Phi + R_mpc) * (term1 - term2);  
%         catch  
%             DeltaD = zeros(size(DeltaD));  
%         end  
        
        % Update duty cycle  
        deltaD = DeltaD(1,1);  
        D = D + deltaD;  
        
        % Limit duty cycle  
%         D = max(0, min(D, 1));

         % Prediction Model Update  
        xm = wm_current;  % Previous state  
        xm_old = xm;  
        U = D;    % Current control input (duty cycle)  
        
        % State Update  
        xm = Ap * xm + Bp * U;  
        y = Cp * xm;  
        Xf = [xm - xm_old; y];  % State change
        
        % Output to Simulink  
        sys = real(U);  
        
    otherwise  
        sys = [];  
end  
end
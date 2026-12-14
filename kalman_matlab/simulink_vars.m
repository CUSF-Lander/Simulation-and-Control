%% Parameters

% Drone Constants
Kt = 0.021;       % N / (1/s^2) 
Jx = 0.1;         % Kg * m^2
Jy = 0.1;         % Kg * m^2
Jz = 0.3;         % Kg * m^2
m = 1.0;          % Kg
g = 9.807;        % m/s^2
a = 0.1;          % m - CoM to gimbal
Km = 1.05e-3;     % Moment arm constant

% Time step
dt = 0.01;

% Put parameters into a struct that can be input into the kalman_filter()
% function
params = struct();

params.m  = m;   
params.g  = g;   
params.Kt = Kt;     
params.Km = Km;     
params.Jx = Jx;    
params.Jy = Jy;    
params.Jz = Jz;    
params.a  = a;     
params.dt = dt;


%% EQUILIBRIUM

% equilibrium point
x_eq = zeros(18,1);
x_eq(3) = 3;

% Calculate motor speed (wt) needed to hover: F t = Kt*(wt1^2 + wt2^2) = m*g
weight = m*g;
stationary_wt = sqrt(weight/(Kt * 2));

%Control inputs at equilibrium
u_eq = [0; 0; stationary_wt; stationary_wt]; 

%Process noise (the 'physics' noise) and initial noise
LIN_TUNING = 1; %Can modify this as a way to tune the kalman filter
ANG_TUNING = 1; 
angular_acc_noise = ANG_TUNING*ones(3,1);
linear_acc_noise  = LIN_TUNING*ones(3,1);
process_noise_variance = [linear_acc_noise; angular_acc_noise]; % [x,y,z,p,q,u] %this is only the noise in the acceleration
initial_noise = 0.000001; % Effectively zero

% Initial State
X0 = [0;0;1; 0;0;0; 0;0;0; 0;0;0]; % [position (m), euler angles (rad), velocity (m/s), angular velocity (rad/s)]
U_initial = [0;0;9.81;0]; %In terms of new control scheme

% Actual Acceleration Noise
lin_acc_noise = 0.01 * ones(1,3);
ang_acc_noise = 0.001 * ones(1,3);
acc_variance = [0,0,0,0,0,0,lin_acc_noise,ang_acc_noise];

%% Sensors

% Variance of sensors

angle_error = (2 * pi * 3.5/360)^2 * ones(1,3); % using 'rotating vector' output
acc_error = (0.35)^2 * ones(1,3); % m/s^2
gryo_error = (3.1 * 2 * pi/360)^2 * ones(1,3);
imu_variance =  [angle_error,acc_error,gryo_error]; %[euler angles (rad), linear acceleration(m/s^2), angular velocity(rad/s)]
barometer_variance = [0.25^2]; % (m) - 0.25m error
gps_variance = (0.05^2) * ones(1,3); % (m) - 0.05m error

% Sampling frequency (s)
imu_sample_time = 1/100; 
barometer_sample_time = 1/100;
gps_sample_time = 1/20;

ekf_sample_time = min([imu_sample_time, barometer_sample_time, gps_sample_time]);


%% Control System

% Q is the state cost matrix, R is the control cost matrix

% Attitude and z controller
% Q:9x9, R:4x4 
Q_control = diag([30.0, 10.0, 300,  300, 10.0, 10.0,  10.0, 1.0, 30.0]);
R_control = diag([1.0, 1.0, 0.6, 2500]);

% x and y controller
% Q:6x6, R:2x2 
Q_hor = diag([1e7, 1e7, 1e4, 1e4, 30.0, 30.0]);
R_hor = diag([1e9, 1e9]);

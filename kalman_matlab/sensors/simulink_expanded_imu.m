function z_imu = simulink_expanded_imu(state, inputs, params)
    % Extract States 
    % Euler Angles (Roll, Pitch, Yaw)
    p = state(4); q = state(5); u = state(6); 
    % Angular Rates (p, q, r)
    wx = state(10); wy = state(11); wz = state(12);
    
    % Extract control inputs
    a1 = inputs(1); a2 = inputs(2); wt1 = inputs(3); wt2 = inputs(4); % angles, rotation rates
    
    % Drone Constants
    m  = params.m;
    g  = params.g;
    Kt = params.Kt;
    
    % Rotation matrix from body to world frame, input: roll, pitch, yaw
    R = [cos(q)*cos(u), sin(p)*sin(q)*cos(u)-cos(p)*sin(u), cos(p)*sin(q)*cos(u)+sin(p)*sin(u) ;
        cos(q)*sin(u), sin(p)*sin(q)*sin(u)+cos(p)*cos(u), cos(p)*sin(q)*sin(u)-sin(p)*cos(u) ;
        -sin(q),       sin(p)*cos(q),                      cos(p)*cos(q)                     ];


    % Magnitude of force from rotor
    Ft = Kt * (wt1^2 + wt2 ^2);
    
    % Direction of gimbal
    X_force = [sin(a2) * cos(a1);
        -sin(a1);
        cos(a2) * cos(a1)];
    
    % Force from rotors
    fb = Ft * X_force;
    
    % State vectors used for derivation
    nw = [p q u].';     % Attitude (world frame)
    wb = [wx wy wz].';  % Angular velocity (body frame) 
    
    vb_dot = 1/m * ( fb) + R' * [0;0;-params.g];
    
    z_imu = [nw; % angular position
            vb_dot; % linear acceleration in body frame
            wb]; % angular velocity

end
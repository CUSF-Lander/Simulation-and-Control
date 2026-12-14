function next_state = expanded_drone_dynamics(state, inputs, params)
    % Discrete-time dynamics for the 18x1 state vector (includes accelerations)
    % Used to generate Jacobians and propagate state in improved_kalman_filter.m
    
    dt = params.dt;
    
    % Extract States (World frame position/velocity/attitude, Body frame rates)
    pw = state(1:3);    % Position [x; y; z]
    nw = state(4:6);    % Euler Angles [p; q; u] (Roll, Pitch, Yaw)
    vw = state(7:9);    % Linear Velocity [vx; vy; vz]
    wb = state(10:12);  % Angular Rates [wx; wy; wz]
    % Note: state(13:18) are previous accelerations and are replaced by current physics
    
    p = nw(1); q = nw(2); u = nw(3);
    
    % Extract control inputs
    a1 = inputs(1); a2 = inputs(2); wt1 = inputs(3); wt2 = inputs(4);
    
    % Drone Constants
    m  = params.m;
    g  = params.g;
    Kt = params.Kt;
    Km = params.Km;
    Jx = params.Jx;
    Jy = params.Jy;
    Jz = params.Jz;
    a  = params.a;
    
    % Transformation matrix from body angular velocity to Euler rates
    Winv = [ 1,  sin(p)*tan(q),  cos(p)*tan(q);
        0,  cos(p),        -sin(p);
        0,  sin(p)/cos(q),  cos(p)/cos(q) ];
    
    % Rotation matrix from body to world frame
    R = [cos(q)*cos(u), sin(p)*sin(q)*cos(u)-cos(p)*sin(u), cos(p)*sin(q)*cos(u)+sin(p)*sin(u);
        cos(q)*sin(u), sin(p)*sin(q)*sin(u)+cos(p)*cos(u), cos(p)*sin(q)*sin(u)-sin(p)*cos(u);
        -sin(q),       sin(p)*cos(q),                      cos(p)*cos(q)];
    
    % Matrix of mass inertia
    J = diag([Jx, Jy, Jz]);
    
    % Thrust & Torque
    Ft = Kt * (wt1^2 + wt2^2);
    X_force = [sin(a2) * cos(a1);
        -sin(a1);
        cos(a2) * cos(a1)];
    
    fb = Ft * X_force;
    t1 = a * Ft * [-sin(a1); -sin(a2) * cos(a1); 0];
    t2 = (Km * (wt1^2 - wt2^2)) * X_force;
    tb = t1 + t2;
    
    %% Compute Current Accelerations (at time t)
    wb_dot = J \ (tb - cross(wb, J * wb));
    vb_dot = (1/m) * (fb - R.' * [0; 0; m*g]);
    vw_dot = R * vb_dot;
    
    %% Discrete-Time Integration (using current accelerations)
    % Linear kinematics
    pw_next = pw + vw * dt + 0.5 * vw_dot * dt^2;
    vw_next = vw + vw_dot * dt;
    
    % Rotational kinematics
    nw_dot  = Winv * wb;
    nw_ddot = Winv * wb_dot; % Neglects d(Winv)/dt * wb (standard for small dt)
    nw_next = nw + nw_dot * dt + 0.5 * nw_ddot * dt^2;
    wb_next = wb + wb_dot * dt;
    
    %% Assemble Next State (18x1)
    next_state = [pw_next;
        nw_next;
        vw_next;
        wb_next;
        vw_dot;
        wb_dot];
end
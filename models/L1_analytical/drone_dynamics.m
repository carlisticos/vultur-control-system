function dx = drone_dynamics(t, x, u, p) %#ok<INUSL>
% DRONE_DYNAMICS  Time derivative of the state x = [pos(3); vel(3)] in NED.
%
%   Inputs:
%     t  time [s] (unused for now)
%     x  state, 6x1: [North; East; Down; vN; vE; vD]
%     u  rotor thrust vector, 3x1 [T1; T2; T3] in N (front-left, front-right, rear)
%     p  parameter struct from params/initialize_project.m
%
%   Output:
%     dx time derivative of the state, 6x1.

    % --- 1) unpack the state ---

    pos = x(1:3);

    vel = x(4:6);

    % rotor thrusts from u
    T1 = u(1);
    T2 = u(2);
    T3 = u(3);

    tau_deg = p.tilt.hover_deg;

    % direction of the front motors (body frame)
    dir_front = [cosd(tau_deg); 0; -sind(tau_deg)];

    % total rotor thrust in the body frame

    F_thrust = (T1 + T2) * dir_front + T3 * [0;0;-1];


    % --- 2) forces in the world frame (NED); thrust added directly because R = I ---
    
    F_total = [0;0;p.m*p.g] + F_thrust;

    % --- 3) derivatives ---
    pos_dot = vel;
    vel_dot = F_total / p.m;

    % --- 4) pack the derivative (6x1 column) ---
    dx = [pos_dot;vel_dot];   
end

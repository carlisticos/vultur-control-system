function dx = drone_dynamics(t, x, p) %#ok<INUSL>
% DRONE_DYNAMICS  Time derivative of the state x = [pos(3); vel(3)] in NED.
%
%   Inputs:
%     t  time [s] (unused for now)
%     x  state, 6x1: [North; East; Down; vN; vE; vD]
%     p  parameter struct from params/initialize_project.m
%
%   Output:
%     dx time derivative of the state, 6x1.

    % --- 1) unpack the state ---

    pos = x(1:3);

    vel = x(4:6);

    % --- 2) forces in the world frame (NED) ---
    
    F_total = [0;0;p.m*p.g];

    % --- 3) derivatives ---
    pos_dot = vel;
    vel_dot = F_total / p.m;

    % --- 4) pack the derivative (6x1 column) ---
    dx = [pos_dot;vel_dot];   
end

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
    % TODO: split  pos = x(1:3)  and  vel = x(4:6)

    % --- 2) forces in the world frame (NED) ---
    % TODO: for now only gravity.
    %       In NED, gravity points to +z (Down). Build F_total (3x1 vector).

    % --- 3) derivatives ---
    % TODO: pos_dot = vel
    % TODO: vel_dot = F_total / mass

    % --- 4) pack the derivative (6x1 column) ---
    % dx = [pos_dot; vel_dot];
    dx = zeros(6, 1);   % <-- replace this line
end

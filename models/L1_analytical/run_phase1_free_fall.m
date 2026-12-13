% RUN_PHASE1_FREE_FALL  Phase 1 – rigid-body simulator, minimal version.
%
%   Goal: reproduce the free-fall parabola  d = d0 + 0.5*g*t^2.
%
%   Frame convention: NED. The z axis points DOWN, so gravity is POSITIVE
%   in z. (See docs/conventions.md.)
%
%   How to use:
%     1) Fill the TODOs in drone_dynamics.m.
%     2) Fill the TODO below (theoretical curve).
%     3) Run this script. Both curves must coincide.

clear; clc;

% ---- parameters (single source: params/initialize_project.m) ------------
here = fileparts(mfilename('fullpath'));
addpath(fullfile(here, '..', '..', 'params'));
p = initialize_project();

% ---- initial state  x = [pos(3); vel(3)]  in NED -------------------------
% pos = [North; East; Down].  Dropping from 50 m of altitude:
d0 = -50;                         % initial Down (negative = 50 m above ground)
x0 = [0; 0; d0; 0; 0; 0];         % at rest                                                                                                                                 

% ---- integrate -------------------------------------------------------------
tspan = [0 3];                    % 3 seconds
[t, X] = ode45(@(t, x) drone_dynamics(t, x, [0;0;0], p), tspan, x0);            
% ---- plot altitude ---------------------------------------------------------
altitude = -X(:, 3);              % altitude = -Down
figure;
plot(t, altitude, 'LineWidth', 2); hold on;
% TODO: also plot the theoretical parabola  -(d0 + 0.5*g*t.^2)
theoreticalAltitude = - (d0 + 0.5*p.g*t.^2);
plot(t, theoreticalAltitude, '--', 'LineWidth', 2);
legend('Simulation', 'Theory', 'Location', 'best');
%       and check that both curves coincide.
grid on; xlabel('t [s]'); ylabel('altitude [m]');
title('Phase 1 - free fall');

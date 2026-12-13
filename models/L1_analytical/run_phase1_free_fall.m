% Phase 1 - free-fall test (Task 1)
%
%  Goal: with zero thrust, the simulated altitude must match the analytical
%  free-fall parabola  h(t) = h0 - 0.5*g*t^2.
%
%  Frame convention: NED. The z axis points DOWN, so gravity is POSITIVE
%  in z. (See docs/conventions.md.)
%
%  How to use:
%    1) Run this script (drone_dynamics.m must be complete).
%    2) Both curves must coincide.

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
[t, X] = ode45(@(t, x) drone_dynamics(t, x, [0;0;0;90], p), tspan, x0);            
% ---- plot altitude ---------------------------------------------------------
altitude = -X(:, 3);              % altitude = -Down
figure;
plot(t, altitude, 'LineWidth', 2); hold on;
% analytical altitude: h(t) = h0 - 0.5*g*t^2  (D is negative, so h = -D)
theoreticalAltitude = - (d0 + 0.5*p.g*t.^2);
plot(t, theoreticalAltitude, '--', 'LineWidth', 2);
legend('Simulation', 'Theory', 'Location', 'best');

grid on; xlabel('t [s]'); ylabel('altitude [m]');
title('Phase 1 - free fall');

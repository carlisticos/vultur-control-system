% Phase 1 - hover test (Task 2A)
%
%  Goal: with each rotor thrusting m*g/3 and the front tilt at 90 deg, the
%  net force is zero, so the altitude must stay constant at h0.
%
%  Frame convention: NED. The z axis points DOWN, so gravity is POSITIVE
%  in z. (See docs/conventions.md.)
%
%  How to use:
%    1) Run this script (drone_dynamics.m must be complete).
%    2) The simulated altitude must stay flat at h0 = 50 m.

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
u = [p.m*p.g/3; p.m*p.g/3; p.m*p.g/3; p.tilt.hover_deg];   % hover: equal split, tilt at hover 
[t, X] = ode45(@(t, x) drone_dynamics(t, x, u, p), tspan, x0);         
% ---- plot altitude ---------------------------------------------------------
altitude = -X(:, 3);              % altitude = -Down
figure;
plot(t, altitude, 'LineWidth', 2); hold on;
% expected altitude: constant at h0 (net force is zero)
theoreticalAltitude = -d0 * ones(size(t));   % hover: constant altitude at h0
plot(t, theoreticalAltitude, '--', 'LineWidth', 2);
legend('Simulation', 'Theory', 'Location', 'best');

grid on; xlabel('t [s]'); ylabel('altitude [m]');
title('Phase 1 - hover');
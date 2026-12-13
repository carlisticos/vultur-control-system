% Phase 1 - tilt test (Task 2A)
%
%  Goal: with each rotor thrusting m*g/3 and the front motors tilted at
%  tilt_deg, the net force is constant, so the drone has constant
%  acceleration. The simulated altitude and north position must match the
%  analytical curves:
%      h(t) = h0 - 0.5*a_D*t^2        N(t) = 0.5*a_N*t^2
%
%  Frame convention: NED. The z axis points DOWN, so gravity is POSITIVE
%  in z. (See docs/conventions.md.)
%
%  How to use:
%    1) Run this script (drone_dynamics.m must be complete).
%    2) In both figures the simulation and the expected curve must coincide.

clear; clc;

% ---- parameters (single source: params/initialize_project.m) ------------
here = fileparts(mfilename('fullpath'));
addpath(fullfile(here, '..', '..', 'params'));
p = initialize_project();

% ---- initial state  x = [pos(3); vel(3)]  in NED -------------------------
% pos = [North; East; Down].  Starting at 50 m of altitude, at rest:
d0 = -50;                         % initial Down (negative = 50 m above ground)
x0 = [0; 0; d0; 0; 0; 0];         % at rest

% ---- inputs: rotor thrusts and front tilt ---------------------------------
tilt_deg = 45;                    % front tilt angle [deg] (90 = hover, 0 = cruise)
T1 = p.m*p.g/3;                   % front-left thrust [N]
T2 = p.m*p.g/3;                   % front-right thrust [N]
T3 = p.m*p.g/3;                   % rear thrust [N]
u = [T1; T2; T3; tilt_deg];       % input vector [T1; T2; T3; tau]

% ---- integrate -------------------------------------------------------------
tspan = [0 3];                    % 3 seconds
[t, X] = ode45(@(t, x) drone_dynamics(t, x, u, p), tspan, x0);

% ---- expected motion (constant acceleration) -------------------------------
F_up = (T1 + T2) * sind(tilt_deg) + T3;         % total upward thrust [N]
a_D  = p.g - F_up / p.m;                        % net acceleration downward [m/s^2]
a_N  = ((T1 + T2) * cosd(tilt_deg)) / p.m;      % acceleration to the north [m/s^2]

expectedAltitude = -d0 - 0.5 * a_D * t.^2;      % h(t) = h0 - 0.5*a_D*t^2
expectedNorth    = 0.5 * a_N * t.^2;            % N(t) = 0.5*a_N*t^2

% ---- plot altitude ---------------------------------------------------------
altitude = -X(:, 3);              % altitude = -Down
figure;
plot(t, altitude, 'LineWidth', 2); hold on;
plot(t, expectedAltitude, '--', 'LineWidth', 2);
legend('Simulation', 'Expected', 'Location', 'best');
grid on; xlabel('t [s]'); ylabel('altitude [m]');
title(sprintf('Phase 1 - tilt %g deg: altitude', tilt_deg));

% ---- plot north position ---------------------------------------------------
north = X(:, 1);                  % North position
figure;
plot(t, north, 'LineWidth', 2); hold on;
plot(t, expectedNorth, '--', 'LineWidth', 2);
legend('Simulation', 'Expected', 'Location', 'northwest');
grid on; xlabel('t [s]'); ylabel('north position [m]');
title(sprintf('Phase 1 - tilt %g deg: north position', tilt_deg));

% ---- numerical check -------------------------------------------------------
fprintf('a_D = %.3f m/s^2, a_N = %.3f m/s^2\n', a_D, a_N);
fprintf('At t = %.1f s: altitude = %.2f m (expected %.2f), north = %.2f m (expected %.2f)\n', ...
    t(end), altitude(end), expectedAltitude(end), north(end), expectedNorth(end));
fprintf('Max error: altitude %.2e m, north %.2e m\n', ...
    max(abs(altitude - expectedAltitude)), max(abs(north - expectedNorth)));
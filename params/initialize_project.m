function p = initialize_project()
% INITIALIZE_PROJECT  Model parameters for the Vultur tri-rotor.
%
%   p = initialize_project() returns a struct with all parameters.
%
%   Conventions (see docs/conventions.md):
%     - SI units.
%     - Body frame: x nose, y right, z down, origin at the CG.
%     - Tilt: 90 deg = hover, 0 deg = cruise, range 0..90 deg.
%
%   Every value has a status (PROVISIONAL or FINAL) and a source.
%   Change values here only; do not hard-code numbers in the models.

    p = struct();

    % ---- Constants ------------------------------------------------------
    p.g = 9.81;                 % [m/s^2]  FINAL    standard gravity

    % ---- Tilt convention (team agreement) --------------------------------
    p.tilt.hover_deg  = 90;     % [deg]    FINAL    front motors pointing up
    p.tilt.cruise_deg = 0;      % [deg]    FINAL    front motors pointing forward
    p.tilt.range_deg  = [0 90]; % [deg]    FINAL    servo range

    % ---- Mass properties (from the CAD export) ---------------------------
    p.m = 10;                   % [kg]     PROVISIONAL  placeholder.
                                %          Free fall does not depend on it.
    p.J = NaN(3,3);             % [kg m^2] PROVISIONAL  TODO: inertia tensor about the
                                %          CG, in body axes, at the tilt angle you
                                %          choose (state which one).

    % ---- Rotor geometry (from the CAD export) ----------------------------
    % Columns: 1 = front-left, 2 = front-right, 3 = rear.
    % Each column is [x; y; z] of the rotor center relative to the CG,
    % in body axes [m].
    p.rotor.pos_b = NaN(3,3);   %          PROVISIONAL  TODO

    % TODO: add the tilt pivot position and axis direction (body axes) and the
    %       distance from the pivot to each front rotor.
    % TODO: add the motor/propeller constants (thrust and torque vs. speed)
    %       when you have them.
end

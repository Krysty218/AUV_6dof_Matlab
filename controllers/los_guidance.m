% =========================================================================
% los_guidance.m
% Line-of-Sight (LOS) Heading Reference Generator
%
% PURPOSE:
%   Given the AUV's current pose and a 3D target waypoint, compute the
%   desired heading that points directly from the vehicle toward the
%   waypoint (the "line-of-sight" direction). This heading is then
%   fed as a setpoint to the heading PID controller.
%
%   The LOS guidance law is the simplest and most widely used guidance
%   strategy for marine vehicles. It produces straight-line paths between
%   waypoints and handles curved approach naturally through the PID lag.
%
% INPUTS:
%   eta  —  6x1 pose vector [x; y; z; phi; theta; psi]  (NED frame)
%           x = North (m), y = East (m), z = Down (m)
%   wp   —  3x1 waypoint [x_wp; y_wp; z_wp]  (NED frame, metres)
%
% OUTPUTS:
%   psi_des  —  desired heading [rad], in (-pi, pi]
%               This is the bearing from vehicle to waypoint.
%   dist_xy  —  horizontal (North-East plane) distance to waypoint [m]
%               Used for plotting and diagnostics.
%   dist_3d  —  3D Euclidean distance to waypoint [m]
%               Used by the sphere-of-acceptance switching condition.
%
% GUIDANCE LAW:
%   In the NED frame, x is North and y is East. The bearing from the
%   vehicle at (x, y) to a waypoint at (x_wp, y_wp) is:
%
%     psi_des = atan2(y_wp - y,  x_wp - x)
%             = atan2(delta_East, delta_North)
%
%   Note the argument order: atan2(East_delta, North_delta).
%   This matches the NED convention where heading 0 = North, pi/2 = East.
%   atan2 returns in (-pi, pi] so no additional wrapping is needed here.
%
%   The heading error fed to the PID is computed externally as:
%     e_psi = wrapToPi(psi_des - eta(6))
%   This ensures the shortest angular path is always taken.
%
% USAGE:
%   [psi_des, dist_xy, dist_3d] = los_guidance(eta, waypoints(:, wp_idx));
%
% REFERENCE:
%   Fossen (2011), Chapter 10 — Guidance Systems for Marine Vessels
% =========================================================================

function [psi_des, dist_xy, dist_3d] = los_guidance(eta, wp)

    % ---------------------------------------------------------------
    %  Separation vector from vehicle to waypoint (NED components)
    % ---------------------------------------------------------------

    dx = wp(1) - eta(1);   % North separation [m]
    dy = wp(2) - eta(2);   % East  separation [m]
    dz = wp(3) - eta(3);   % Down  separation [m]  (positive = waypoint deeper)

    % ---------------------------------------------------------------
    %  LOS heading: bearing to waypoint in the NED horizontal plane
    %  atan2(East_delta, North_delta) → heading measured CW from North
    %  Result is already in (-pi, pi]; no wrapToPi needed.
    % ---------------------------------------------------------------

    psi_des = atan2(dy, dx);   % [rad]

    % ---------------------------------------------------------------
    %  Distance metrics
    % ---------------------------------------------------------------

    dist_xy = sqrt(dx^2 + dy^2);          % horizontal range [m]
    dist_3d = sqrt(dx^2 + dy^2 + dz^2);   % 3D Euclidean range [m]

end

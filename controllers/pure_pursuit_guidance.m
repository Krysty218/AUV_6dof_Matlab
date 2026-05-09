% =========================================================================
% pure_pursuit_guidance.m
% Pure Pursuit Heading Reference Generator
%
% PURPOSE:
%   Given the AUV's current pose, the previous waypoint, the current target
%   waypoint, and a look-ahead distance, compute the desired heading that
%   steers toward a look-ahead point on the current path segment. This
%   heading is fed as a setpoint to the heading PID controller.
%
%   Pure Pursuit places a look-ahead point L_d metres ahead of the vehicle
%   along the straight-line segment (wp_prev → wp_cur). The vehicle steers
%   toward that point rather than directly at the waypoint, producing
%   smoother heading commands and reducing transient yaw rates at waypoint
%   switches.
%
%   When the vehicle is within L_d of wp_cur, the look-ahead clamps to
%   wp_cur — identical to LOS — ensuring clean sphere-of-acceptance capture.
%
% INPUTS:
%   eta     —  6x1 pose vector [x; y; z; phi; theta; psi]  (NED frame)
%               x = North (m), y = East (m), z = Down (m)
%   wp_prev —  3x1 previous waypoint [x; y; z]  (NED frame, metres)
%               For the first leg, pass the starting position (same as eta0).
%   wp_cur  —  3x1 current target waypoint [x; y; z]  (NED frame, metres)
%   L_d     —  look-ahead distance [m]  (scalar, > 0)
%               Typical: 3–8 m for a 1 m/s vehicle with 3.5 m accept radius.
%
% OUTPUTS:
%   psi_des  —  desired heading [rad], in (-pi, pi]
%               Bearing from vehicle to the look-ahead point on the segment.
%   dist_xy  —  horizontal (North-East plane) distance to wp_cur [m]
%               Used for sphere-of-acceptance switching — same as LOS.
%   dist_3d  —  3D Euclidean distance to wp_cur [m]
%               Diagnostic output.
%
% ALGORITHM:
%   1. Segment vector: seg = wp_cur(1:2) - wp_prev(1:2), length seg_len.
%   2. If seg_len < 1e-6 (degenerate first step), fall back to direct
%      bearing to wp_cur (same as LOS).
%   3. Unit tangent: u = seg / seg_len.
%   4. Along-track projection: s = dot(vehicle_pos - wp_prev, u), clamped
%      to [0, seg_len].
%   5. Look-ahead along-track: s_la = min(s + L_d, seg_len).
%   6. Look-ahead NED point:  P_la = wp_prev(1:2) + s_la * u.
%   7. psi_des = atan2(P_la(2) - eta(2),  P_la(1) - eta(1)).
%
% USAGE:
%   wp_prev_col = max(1, wp_idx - 1);
%   [psi_des, dist_xy, dist_3d] = pure_pursuit_guidance( ...
%       eta, waypoints(:, wp_prev_col), waypoints(:, wp_idx), L_d);
%
% REFERENCE:
%   Coulter, R.C. (1992). Implementation of the Pure Pursuit Path Tracking
%   Algorithm. CMU-RI-TR-92-01. Carnegie Mellon University.
% =========================================================================

function [psi_des, dist_xy, dist_3d] = pure_pursuit_guidance(eta, wp_prev, wp_cur, L_d)

    % ---------------------------------------------------------------
    %  Separation to current waypoint (for acceptance check outputs)
    % ---------------------------------------------------------------

    dx_cur = wp_cur(1) - eta(1);
    dy_cur = wp_cur(2) - eta(2);
    dz_cur = wp_cur(3) - eta(3);

    dist_xy = sqrt(dx_cur^2 + dy_cur^2);
    dist_3d = sqrt(dx_cur^2 + dy_cur^2 + dz_cur^2);

    % ---------------------------------------------------------------
    %  Segment from previous waypoint to current waypoint (2D NE plane)
    % ---------------------------------------------------------------

    seg    = wp_cur(1:2) - wp_prev(1:2);   % [North; East]
    seg_len = norm(seg);

    if seg_len < 1e-6
        % Degenerate segment (first tick before any switch): direct bearing
        psi_des = atan2(dy_cur, dx_cur);
        return;
    end

    u = seg / seg_len;   % unit tangent along segment

    % ---------------------------------------------------------------
    %  Project vehicle position onto the segment
    % ---------------------------------------------------------------

    diff = eta(1:2) - wp_prev(1:2);        % vehicle relative to wp_prev
    s    = dot(diff, u);                    % along-track distance [m]
    s    = max(0, min(s, seg_len));         % clamp to [0, seg_len]

    % ---------------------------------------------------------------
    %  Look-ahead point on the segment
    % ---------------------------------------------------------------

    s_la = min(s + L_d, seg_len);          % clamp look-ahead to segment end
    P_la = wp_prev(1:2) + s_la * u;        % [North; East]

    % ---------------------------------------------------------------
    %  Desired heading: bearing from vehicle to look-ahead point
    %  atan2(East_delta, North_delta) → heading CW from North, (-pi, pi]
    % ---------------------------------------------------------------

    psi_des = atan2(P_la(2) - eta(2),  P_la(1) - eta(1));

end

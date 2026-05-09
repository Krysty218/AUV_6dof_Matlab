% =========================================================================
% main_phase7.m
% Phase 7 Entry Point — Waypoint Navigation (Pure Pursuit Guidance)
%
% PROJECT: 6-DoF Autonomous Underwater Vehicle Simulation Framework
% PHASE:   7 — Autonomous Waypoint Tracking
%
% NEW IN PHASE 7:
%   controllers/pure_pursuit_guidance.m  —  Pure Pursuit heading law
%
% NO CHANGES to Phase 6 files: pid_controller.m, dynamics.m, auv_ode.m,
%   init_params.m are all reused without modification.
%
% GUIDANCE ARCHITECTURE:
%   At each 10 Hz control tick:
%     1. Call pure_pursuit_guidance(eta, wp_prev, wp_cur, L_d) → psi_des
%     2. Check horizontal sphere-of-acceptance → if inside R_accept, advance WP
%     3. Update z_des from current waypoint depth
%     4. Compute PID errors → run pid_controller × 3
%     5. Integrate dynamics one 0.1 s ode45 segment
%
%   Pure Pursuit steers toward a look-ahead point L_d metres ahead of the
%   vehicle along the current path segment, producing smoother heading
%   commands than direct LOS bearing. Surge speed is gated by heading error:
%   u_cruise on straights, u_turn when |e_psi| exceeds turn_thresh.
%
% MISSION:
%   4 waypoints forming a rectangular dog-leg at two depths:
%     WP1: [  0,  0, -5 m]  — start (NE corner)
%     WP2: [ 30,  0, -8 m]  — dive while moving North
%     WP3: [ 30, 20, -8 m]  — turn East (flat leg)
%     WP4: [  0, 20, -5 m]  — return West, ascend
%
%   Coordinates are [x_North; y_East; z_Down] in metres.
%   z negative = below surface (NED: positive z = deeper).
%
% WAYPOINT SWITCHING:
%   Sphere-of-acceptance: advance when horizontal distance < R_accept = 3.5 m.
%   Vehicle starts at WP1 coordinates, so the first switch fires
%   immediately (dist_xy ≈ 0) and the vehicle orients toward WP2.
%
% HOW TO RUN:
%   Navigate to auv_project/, then:  main_phase7
%
% OUTPUTS:
%   5 PNG files  in plots/phase7_*.png
%   1 MAT file   in data/phase7_simulation.mat
%
% VALIDATION (printed to console):
%   WP capture times and positions, mission duration, cross-track RMS
% =========================================================================

clear; clc; close all;

fprintf('==============================================\n');
fprintf('  AUV Phase 7 — Waypoint Navigation\n');
fprintf('==============================================\n\n');

% -------------------------------------------------------------------------
%  PATH SETUP
% -------------------------------------------------------------------------

script_dir = fileparts(mfilename('fullpath'));
addpath(fullfile(script_dir, 'scripts'));
addpath(fullfile(script_dir, 'functions'));
addpath(fullfile(script_dir, 'controllers'));

init_params;   % loads struct p (includes PID gains from Section 10)

% =========================================================================
%  MISSION DEFINITION
% =========================================================================

% Waypoints: 3 x n_wp matrix, each column = [x_North; y_East; z_Down] (m)
% WP1 is the start; vehicle starts at rest at WP1 position.
waypoints = [ 0,  30,  30,   0;   % x — North (m)
              0,   0,  20,  20;   % y — East  (m)
             -5,  -8,  -8,  -5]; % z — Down  (m)  negative = below surface

n_wp        = size(waypoints, 2);  % 4 waypoints
u_cruise    = 1.0;                 % m/s — surge speed when on-heading
u_turn      = 0.5;                 % m/s — surge speed during sharp turns
turn_thresh = deg2rad(30);         % rad — heading-error gate for slow-down
R_accept    = 3.5;                 % m   — horizontal acceptance radius
L_d         = 8.0;                 % m   — pure pursuit look-ahead distance (longer = smoother corners)
t_end       = 300;                 % s   — maximum mission time

fprintf('Mission definition:\n');
for i = 1:n_wp
    fprintf('  WP%d: N=%.0f m  E=%.0f m  z=%.0f m\n', ...
            i, waypoints(1,i), waypoints(2,i), waypoints(3,i));
end
fprintf('  Cruise speed  : %.1f m/s (slows to %.1f m/s when |e_psi| > %.0f deg)\n', ...
        u_cruise, u_turn, rad2deg(turn_thresh));
fprintf('  Accept radius : %.1f m\n', R_accept);
fprintf('  Look-ahead    : %.1f m\n\n', L_d);

% =========================================================================
%  SIMULATION SETTINGS
% =========================================================================

dt_ctrl  = 0.1;   % s — control update rate (10 Hz)
ode_opts = odeset('RelTol', 1e-6, 'AbsTol', 1e-8, 'MaxStep', p.dt);

% =========================================================================
%  INITIAL CONDITIONS
% =========================================================================

% Start at WP1 position, level, zero velocity
eta0   = [waypoints(1,1); waypoints(2,1); waypoints(3,1); 0; 0; 0];
nu0    = zeros(6, 1);
state  = [eta0; nu0];

% =========================================================================
%  PRE-ALLOCATE HISTORY ARRAYS
% =========================================================================

N_max = floor(t_end / dt_ctrl);   % 3000 steps maximum

t_hist        = zeros(1,   N_max + 1);
eta_hist      = zeros(6,   N_max + 1);
nu_hist       = zeros(6,   N_max + 1);
tau_hist      = zeros(6,   N_max);
psi_pp_hist   = zeros(1,   N_max);   % Pure Pursuit heading command at each step
dist_hist     = zeros(1,   N_max);   % 3D distance to active waypoint
e_ct_hist     = zeros(1,   N_max);   % cross-track error (horizontal plane)
wp_idx_hist   = zeros(1,   N_max);   % active waypoint index
err_hist      = zeros(3,   N_max);   % [e_z; e_psi; e_u] tracking errors

% Waypoint event records
wp_switch_t   = NaN(1,     n_wp);    % time of each WP capture [s] (NaN = not yet reached)
wp_switch_eta = zeros(6,   n_wp);    % pose at each WP capture

% Store initial state
t_hist(1)      = 0;
eta_hist(:, 1) = eta0;
nu_hist(:,  1) = nu0;

% =========================================================================
%  PID CONTROLLER STATE INITIALISATION
% =========================================================================

pid_z     = struct('integral', 0, 'prev_error', 0);
pid_psi   = struct('integral', 0, 'prev_error', 0);
pid_u     = struct('integral', 0, 'prev_error', 0);
pid_pitch = struct('integral', 0, 'prev_error', 0);   % Phase 7: pitch hold to break surge→pitch coupling

theta_des = 0;   % keep level — surge thrust at body z=0 + r_G=[0;0;0.02] otherwise pitches the vehicle

% =========================================================================
%  MISSION CONTROL LOOP
% =========================================================================

wp_idx  = 1;       % index of current target waypoint (1-based)
k_final = N_max;   % overwritten if mission completes before N_max

fprintf('Mission running...\n');

for k = 1:N_max

    t_now = (k - 1) * dt_ctrl;

    % --- Unpack current state ---
    eta = state(1:6);
    nu  = state(7:12);

    % ---------------------------------------------------------------
    %  PURE PURSUIT GUIDANCE
    %  Look-ahead point on the segment from the previous to the current
    %  waypoint, steers the heading PID toward that point.
    % ---------------------------------------------------------------

    wp_prev_col = max(1, wp_idx - 1);
    [psi_des, dist_xy, dist_3d] = pure_pursuit_guidance( ...
        eta, waypoints(:, wp_prev_col), waypoints(:, wp_idx), L_d);

    % ---------------------------------------------------------------
    %  WAYPOINT SWITCHING — ADVANCING CHECK
    %  Use 2D horizontal distance (dist_xy) so that depth lag does not
    %  block waypoint capture. The depth controller converges independently
    %  and does not need to be at the target before the next leg begins.
    % ---------------------------------------------------------------

    if dist_xy < R_accept && wp_idx < n_wp
        wp_switch_t(wp_idx)      = t_now;
        wp_switch_eta(:, wp_idx) = eta;
        fprintf('  WP%d reached at t = %.1f s  (N=%.1f  E=%.1f  z=%.1f m)\n', ...
                wp_idx, t_now, eta(1), eta(2), eta(3));
        wp_idx  = wp_idx + 1;
        [psi_des, dist_xy, dist_3d] = pure_pursuit_guidance( ...
            eta, waypoints(:, wp_idx - 1), waypoints(:, wp_idx), L_d);
        % Reset heading PID on leg change: zero integral, set prev_error to the
        % new heading error so the derivative term doesn't fire a large kick.
        pid_psi.integral   = 0;
        pid_psi.prev_error = wrapToPi(psi_des - eta(6));
    end

    % ---------------------------------------------------------------
    %  WAYPOINT SWITCHING — FINAL WAYPOINT CHECK
    %  Separate block (not elseif) so both the advance AND final capture
    %  can trigger on the same step if needed.
    % ---------------------------------------------------------------

    if wp_idx == n_wp && dist_xy < R_accept
        wp_switch_t(wp_idx)      = t_now;
        wp_switch_eta(:, wp_idx) = eta;
        fprintf('  WP%d (FINAL) reached at t = %.1f s  (N=%.1f  E=%.1f  z=%.1f m)\n', ...
                wp_idx, t_now, eta(1), eta(2), eta(3));
        k_final = k;
        break;
    end

    % ---------------------------------------------------------------
    %  DEPTH SETPOINT from current waypoint
    % ---------------------------------------------------------------

    z_des = waypoints(3, wp_idx);

    % ---------------------------------------------------------------
    %  CROSS-TRACK ERROR (horizontal plane)
    %  Perpendicular distance from vehicle to the straight line between
    %  the previous and current waypoint.
    %
    %  For the 2D cross product of vectors A and B:
    %    |A × B| = |A(1)*B(2) - A(2)*B(1)|
    %  Dividing by |leg| gives the perpendicular distance.
    %
    %  Not computed on the first leg (no previous waypoint).
    % ---------------------------------------------------------------

    if wp_idx > 1
        p_prev   = waypoints(1:2, wp_idx - 1);   % previous WP (North, East)
        p_cur_wp = waypoints(1:2, wp_idx);        % current  WP (North, East)
        p_now    = eta(1:2);                       % vehicle position (North, East)

        leg_vec  = p_cur_wp - p_prev;             % 2D vector along the leg
        diff_vec = p_now    - p_prev;             % 2D vector from prev WP to vehicle
        leg_len  = norm(leg_vec);

        if leg_len > 1e-6
            e_ct = abs(leg_vec(1)*diff_vec(2) - leg_vec(2)*diff_vec(1)) / leg_len;
        else
            e_ct = 0;
        end
    else
        e_ct = 0;
    end

    % ---------------------------------------------------------------
    %  PID ERRORS
    %  Depth:   direct position error
    %  Heading: wrapToPi ensures shortest angular path (same as Phase 6)
    %  Surge:   velocity error
    % ---------------------------------------------------------------

    e_z     = z_des     - eta(3);
    e_psi   = wrapToPi(psi_des   - eta(6));
    e_theta = wrapToPi(theta_des - eta(5));

    % Surge gating: slow down during sharp turns so the heading PID can
    % catch up before yaw moment saturation forces a wide arc.
    if abs(e_psi) > turn_thresh
        u_des_now = u_turn;
    else
        u_des_now = u_cruise;
    end
    e_u = u_des_now - nu(1);

    % ---------------------------------------------------------------
    %  PID CONTROLLERS — same pid_controller.m as Phase 6
    %  Pitch loop added in Phase 7 to cancel surge-induced pitch
    %  moment from CG offset (without it, vehicle tumbles under surge).
    % ---------------------------------------------------------------

    [tau_z,   pid_z]     = pid_controller(e_z,     pid_z,     p.pid_z,     dt_ctrl);
    [tau_psi, pid_psi]   = pid_controller(e_psi,   pid_psi,   p.pid_psi,   dt_ctrl);
    [tau_M,   pid_pitch] = pid_controller(e_theta, pid_pitch, p.pid_pitch, dt_ctrl);
    [tau_u,   pid_u]     = pid_controller(e_u,     pid_u,     p.pid_u,     dt_ctrl);

    % ---------------------------------------------------------------
    %  ASSEMBLE WRENCH
    %  [surge; sway(0); heave; roll(0); pitch; yaw]
    % ---------------------------------------------------------------

    p.tau_cmd = [tau_u; 0; tau_z; 0; tau_M; tau_psi];

    % ---------------------------------------------------------------
    %  INTEGRATE DYNAMICS — one control interval
    % ---------------------------------------------------------------

    t_span = [t_now, t_now + dt_ctrl];
    [~, st_seg] = ode45(@(t, s) auv_ode(t, s, p), t_span, state, ode_opts);
    state = st_seg(end, :)';

    % ---------------------------------------------------------------
    %  PERIODIC PROGRESS REPORT  (every 30 s)
    % ---------------------------------------------------------------

    if mod(k, 300) == 0
        fprintf('  t=%3.0f s  pos: N=%.1f  E=%.1f  z=%.1f  hdg=%.0f deg  WP=%d  d_xy=%.1f m\n', ...
                t_now, eta(1), eta(2), eta(3), rad2deg(eta(6)), wp_idx, dist_xy);
    end

    % ---------------------------------------------------------------
    %  STORE HISTORY
    % ---------------------------------------------------------------

    t_hist(k + 1)       = t_now + dt_ctrl;
    eta_hist(:, k + 1)  = state(1:6);
    nu_hist(:,  k + 1)  = state(7:12);
    tau_hist(:, k)      = p.tau_cmd;
    psi_pp_hist(k)      = psi_des;
    dist_hist(k)        = dist_3d;
    e_ct_hist(k)        = e_ct;
    wp_idx_hist(k)      = wp_idx;
    err_hist(:, k)      = [e_z; e_psi; e_u];

end

% =========================================================================
%  TRIM ARRAYS TO ACTUAL MISSION LENGTH
%  If the mission ended early (break fired), trim trailing zeros from
%  all pre-allocated arrays so plots don't show a flat zero tail.
% =========================================================================

t_hist       = t_hist(1 : k_final + 1);
eta_hist     = eta_hist(:, 1 : k_final + 1);
nu_hist      = nu_hist(:,  1 : k_final + 1);
tau_hist     = tau_hist(:, 1 : k_final);
psi_pp_hist  = psi_pp_hist(1 : k_final);
dist_hist    = dist_hist(1 : k_final);
e_ct_hist    = e_ct_hist(1 : k_final);
wp_idx_hist  = wp_idx_hist(1 : k_final);
err_hist     = err_hist(:,  1 : k_final);
t_ctrl       = t_hist(1 : k_final);   % time axis for N-sample control arrays

% =========================================================================
%  VALIDATION SUMMARY
% =========================================================================

n_reached = sum(~isnan(wp_switch_t));
e_ct_rms  = sqrt(mean(e_ct_hist.^2));

fprintf('\n==============================================\n');
fprintf('  Phase 7 Mission Summary\n');
fprintf('==============================================\n');
fprintf('  Mission time      : %.1f s\n',  t_hist(end));
fprintf('  Waypoints reached : %d / %d\n', n_reached, n_wp);
fprintf('  Cross-track RMS   : %.3f m\n',  e_ct_rms);
fprintf('  Final position    : N=%.2f m  E=%.2f m  z=%.2f m\n', ...
        eta_hist(1,end), eta_hist(2,end), eta_hist(3,end));
fprintf('\n  Waypoint capture log:\n');
for i = 1:n_wp
    if ~isnan(wp_switch_t(i))
        fprintf('    WP%d: t = %6.1f s\n', i, wp_switch_t(i));
    else
        fprintf('    WP%d: NOT reached\n', i);
    end
end
fprintf('==============================================\n\n');

% =========================================================================
%  PLOTS
% =========================================================================

plots_dir = fullfile(script_dir, 'plots', 'phase7');
if ~exist(plots_dir, 'dir'), mkdir(plots_dir); end

% -----------------------------------------------------------------------
%  Figure 1 — 2D Path: Top-Down North-East View
%  Shows the planned waypoints, actual AUV path, and waypoint capture
%  markers. Axis convention: East on x-axis, North on y-axis (nautical).
% -----------------------------------------------------------------------

fig1 = figure(1);
fig1.Name = 'Phase 7 — 2D Path (Top-Down)';
fig1.Position = [50, 500, 700, 700];

% Actual path
plot(eta_hist(2,:), eta_hist(1,:), 'b-', 'LineWidth', 2, ...
     'DisplayName', 'Actual path');
hold on;

% Planned waypoint route (dashed line connecting WPs)
plot(waypoints(2,:), waypoints(1,:), 'rs--', 'LineWidth', 1.5, ...
     'MarkerSize', 12, 'MarkerFaceColor', 'r', 'DisplayName', 'Waypoints');

% Waypoint capture markers (green triangles at actual capture positions)
for i = 1:n_wp
    if ~isnan(wp_switch_t(i))
        plot(wp_switch_eta(2,i), wp_switch_eta(1,i), 'g^', ...
             'MarkerSize', 10, 'MarkerFaceColor', 'g', 'HandleVisibility', 'off');
    end
end

% Waypoint labels
for i = 1:n_wp
    text(waypoints(2,i) + 0.5, waypoints(1,i) + 0.5, ...
         sprintf(' WP%d', i), 'FontSize', 10, 'FontWeight', 'bold');
end

% Start and end markers
plot(eta_hist(2,1),   eta_hist(1,1),   'go', 'MarkerSize', 12, ...
     'MarkerFaceColor', 'g', 'DisplayName', 'Start');
plot(eta_hist(2,end), eta_hist(1,end), 'rs', 'MarkerSize', 12, ...
     'MarkerFaceColor', 'r', 'DisplayName', 'End');

hold off;
xlabel('East (m)');
ylabel('North (m)');
title('Phase 7: 2D Path — Top-Down View');
legend('Location', 'best');
axis equal;
grid on;

saveas(fig1, fullfile(plots_dir, 'phase7_2D_path.png'));
fprintf('Saved: plots/phase7_2D_path.png\n');

% -----------------------------------------------------------------------
%  Figure 2 — 3D Trajectory
%  Full 3D path with depth. ZDir reversed so depth increases downward.
% -----------------------------------------------------------------------

fig2 = figure(2);
fig2.Name = 'Phase 7 — 3D Trajectory';
fig2.Position = [800, 500, 700, 600];

plot3(eta_hist(2,:), eta_hist(1,:), eta_hist(3,:), 'b-', 'LineWidth', 2, ...
      'DisplayName', 'Actual path');
hold on;

% Waypoints
plot3(waypoints(2,:), waypoints(1,:), waypoints(3,:), ...
      'rs--', 'LineWidth', 1.5, 'MarkerSize', 10, 'MarkerFaceColor', 'r', ...
      'DisplayName', 'Waypoints');

% Labels
for i = 1:n_wp
    text(waypoints(2,i), waypoints(1,i), waypoints(3,i), ...
         sprintf(' WP%d', i), 'FontSize', 10, 'FontWeight', 'bold');
end

% Start and end
plot3(eta_hist(2,1),   eta_hist(1,1),   eta_hist(3,1),   'go', ...
      'MarkerSize', 12, 'MarkerFaceColor', 'g', 'DisplayName', 'Start');
plot3(eta_hist(2,end), eta_hist(1,end), eta_hist(3,end), 'rs', ...
      'MarkerSize', 12, 'MarkerFaceColor', 'r', 'DisplayName', 'End');

hold off;
xlabel('East (m)');
ylabel('North (m)');
zlabel('Depth (m)');
title('Phase 7: 3D Trajectory');
set(gca, 'ZDir', 'reverse');   % depth increases downward (project convention)
legend('Location', 'best');
grid on;

saveas(fig2, fullfile(plots_dir, 'phase7_3D_trajectory.png'));
fprintf('Saved: plots/phase7_3D_trajectory.png\n');

% -----------------------------------------------------------------------
%  Figure 3 — Heading: Actual vs LOS Desired
%  Vertical dotted lines mark waypoint switch events.
%  LOS command jumps discontinuously at switches (new bearing to next WP).
% -----------------------------------------------------------------------

fig3 = figure(3);
fig3.Name = 'Phase 7 — Heading Tracking';
fig3.Position = [50, 50, 900, 420];

plot(t_ctrl, rad2deg(psi_pp_hist), 'r--', 'LineWidth', 1.5, ...
     'DisplayName', '\psi_{PP} (desired)');
hold on;
plot(t_ctrl, rad2deg(eta_hist(6, 1:k_final)), 'b-', 'LineWidth', 2, ...
     'DisplayName', '\psi_{actual}');

% WP switch event lines
for i = 1:n_wp
    if ~isnan(wp_switch_t(i))
        xline(wp_switch_t(i), 'k:', 'LineWidth', 1.2, ...
              'Label', sprintf('WP%d', i), 'LabelVerticalAlignment', 'bottom');
    end
end

hold off;
xlabel('Time (s)');
ylabel('Heading (deg)');
title('Phase 7: Heading — Actual vs Pure Pursuit Desired  (dotted lines = WP switches)');
legend('Location', 'best');
grid on;

saveas(fig3, fullfile(plots_dir, 'phase7_heading.png'));
fprintf('Saved: plots/phase7_heading.png\n');

% -----------------------------------------------------------------------
%  Figure 4 — Depth Tracking
%  Dashed horizontal reference lines show the target depth for each WP.
%  YDir reversed so deeper = lower on the plot (intuitive).
% -----------------------------------------------------------------------

fig4 = figure(4);
fig4.Name = 'Phase 7 — Depth Tracking';
fig4.Position = [800, 50, 900, 420];

plot(t_hist, eta_hist(3,:), 'b-', 'LineWidth', 2);
hold on;

% Per-waypoint depth reference lines (unique depths only, labelled)
shown_depths = [];
for i = 1:n_wp
    if ~any(abs(shown_depths - waypoints(3,i)) < 0.01)
        yline(waypoints(3,i), 'r--', 'LineWidth', 1.2, ...
              'Label', sprintf('WP%d: z = %.0f m', i, waypoints(3,i)));
        shown_depths(end+1) = waypoints(3,i);  %#ok<AGROW>
    end
end

% WP switch event lines
for i = 1:n_wp
    if ~isnan(wp_switch_t(i))
        xline(wp_switch_t(i), 'k:', 'LineWidth', 1.2);
    end
end

hold off;
set(gca, 'YDir', 'reverse');   % depth increases downward
xlabel('Time (s)');
ylabel('z — depth (m)');
title('Phase 7: Depth Tracking  (dotted = WP switches)');
grid on;

saveas(fig4, fullfile(plots_dir, 'phase7_depth.png'));
fprintf('Saved: plots/phase7_depth.png\n');

% -----------------------------------------------------------------------
%  Figure 5 — Surge Speed and Cross-Track Error
%  Upper: surge velocity vs setpoint
%  Lower: cross-track error with RMS reference line
%  Cross-track spikes at WP switches (new leg geometry), then decays.
% -----------------------------------------------------------------------

fig5 = figure(5);
fig5.Name = 'Phase 7 — Speed and Cross-Track Error';
fig5.Position = [50, 250, 900, 600];

subplot(2, 1, 1);
plot(t_ctrl, nu_hist(1, 1:k_final), 'b-', 'LineWidth', 2);
hold on;
yline(u_cruise, 'r--', 'LineWidth', 1.5, ...
      'Label', sprintf('u_{cruise} = %.1f m/s', u_cruise));
yline(u_turn,   'k:',  'LineWidth', 1.2, ...
      'Label', sprintf('u_{turn} = %.1f m/s', u_turn));
for i = 1:n_wp
    if ~isnan(wp_switch_t(i))
        xline(wp_switch_t(i), 'k:', 'LineWidth', 1.2);
    end
end
hold off;
ylabel('u — surge (m/s)');
title('Phase 7: Surge Speed and Cross-Track Error  (dotted = WP switches)');
grid on;

subplot(2, 1, 2);
plot(t_ctrl, e_ct_hist, 'm-', 'LineWidth', 1.5);
hold on;
yline(e_ct_rms, 'r--', 'LineWidth', 1.5, ...
      'Label', sprintf('RMS = %.2f m', e_ct_rms));
for i = 1:n_wp
    if ~isnan(wp_switch_t(i))
        xline(wp_switch_t(i), 'k:', 'LineWidth', 1.2);
    end
end
hold off;
ylabel('e_{ct} — cross-track (m)');
xlabel('Time (s)');
grid on;

saveas(fig5, fullfile(plots_dir, 'phase7_speed.png'));
fprintf('Saved: plots/phase7_speed.png\n\n');

% =========================================================================
%  SAVE DATA
% =========================================================================

data_dir  = fullfile(script_dir, 'data');
save_file = fullfile(data_dir, 'phase7_simulation.mat');
save(save_file, ...
     'waypoints', 'n_wp', 'u_cruise', 'u_turn', 'turn_thresh', 'R_accept', 'L_d', ...
     't_hist', 'eta_hist', 'nu_hist', 'tau_hist', ...
     'psi_pp_hist', 'e_ct_hist', 'dist_hist', 'wp_idx_hist', 'err_hist', ...
     'wp_switch_t', 'wp_switch_eta', 'p');
fprintf('Simulation data saved to: data/phase7_simulation.mat\n\n');

fprintf('==============================================\n');
fprintf('  Phase 7 complete!\n');
fprintf('\n  Guidance law : Pure Pursuit (L_d = %.1f m)\n', L_d);
fprintf('  psi_des = bearing to look-ahead point on path segment\n');
fprintf('\n  Next: Phase 8 — Ocean current disturbances\n');
fprintf('==============================================\n');

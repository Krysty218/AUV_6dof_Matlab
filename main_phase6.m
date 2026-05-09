% =========================================================================
% main_phase6.m
% Phase 6 Entry Point — PID Control System
%
% PROJECT: 6-DoF Autonomous Underwater Vehicle Simulation Framework
% PHASE:   6 — Closed-Loop PID Control (depth, heading, surge)
%
% NEW IN PHASE 6:
%   controllers/pid_controller.m  —  discrete PID with anti-windup
%   init_params.m Section 10      —  PID gains Kp, Ki, Kd for each DoF
%
% CONTROL ARCHITECTURE:
%   Three independent SISO PID loops run at 10 Hz (dt_ctrl = 0.1 s):
%     Loop 1 — Depth   (z):   error = z_des   - eta(3)              → tau_cmd(3) [N]
%     Loop 2 — Heading (ψ):   error = wrapToPi(ψ_des - eta(6))      → tau_cmd(6) [N*m]
%     Loop 3 — Surge   (u):   error = u_des   - nu(1)               → tau_cmd(1) [N]
%
%   tau_cmd is held constant over each 0.1 s ode45 segment (zero-order
%   hold). dynamics.m reads p.tau_cmd at every sub-step of the integrator,
%   so the actuator command is constant within each control interval.
%
% FOUR TEST SCENARIOS:
%   A — Depth step:   z: -5 m → -10 m,   heading & surge held constant
%   B — Heading step: ψ:  0  →  90°,     depth & surge held constant
%   C — Surge step:   u:  0  →  1 m/s,   depth & heading held constant
%   D — Combined mission + disturbance: all three change simultaneously;
%       a 15 N heave disturbance injected at t = 25 s for 3 s
%
% HOW TO RUN:
%   Navigate to auv_project/, then:  main_phase6
%
% OUTPUTS:
%   5 PNG files in plots/phase6_*.png
%   1 MAT file  in data/phase6_simulation.mat
%
% VALIDATION CHECKS (printed to console):
%   - Final steady-state error for each controlled DoF
%   - 5% settling time for each scenario
% =========================================================================

clear; clc; close all;

fprintf('==============================================\n');
fprintf('  AUV Phase 6 — PID Control System\n');
fprintf('==============================================\n\n');

% -------------------------------------------------------------------------
%  PATH SETUP
% -------------------------------------------------------------------------

script_dir = fileparts(mfilename('fullpath'));
addpath(fullfile(script_dir, 'scripts'));
addpath(fullfile(script_dir, 'functions'));
addpath(fullfile(script_dir, 'controllers'));

init_params;    % loads struct p (including Section 10 PID gains)

% =========================================================================
%  COMMON SIMULATION SETTINGS
% =========================================================================

% Control loop rate: PID executes at 10 Hz; ode45 integrates between updates
dt_ctrl = 0.1;      % s — control time step (zero-order hold interval)

% ode45 integration options — MaxStep keeps sub-step dynamics accurate
ode_opts = odeset('RelTol', 1e-6, 'AbsTol', 1e-8, 'MaxStep', p.dt);

% All scenarios start from rest at 5 m depth, level attitude, zero velocity
eta0   = [0; 0; -5; 0; 0; 0];   % [x; y; z; phi; theta; psi]
nu0    = zeros(6, 1);             % [u; v; w; p; q; r]
state0 = [eta0; nu0];             % 12x1 combined initial state

% =========================================================================
%  SCENARIO A — Depth Step:  z = -5 m  →  -10 m
%
%  Tests heave position control. The integral term must overcome the 1%
%  positive buoyancy (W - B ≈ -2.94 N upward) for zero steady-state error.
%  Heading and surge are held at their initial values.
% =========================================================================

fprintf('--- Scenario A: Depth Step (-5 m → -10 m) ---\n');

setpts_A.z_des   = -10;   % m   — target depth (NED: more negative = shallower)
setpts_A.psi_des =   0;   % rad — hold north heading
setpts_A.u_des   =   0;   % m/s — hold zero forward speed

t_end_A = 60;   % s — long enough for full settling

[t_A, eta_A, nu_A, tau_A, err_A] = ...
    run_pid_sim(p, state0, setpts_A, t_end_A, dt_ctrl, ode_opts, []);

% --- Validation metrics ---
z_final   = eta_A(3, end);
e_z_ss    = abs(setpts_A.z_des - z_final);
idx_5A    = find(abs(err_A(1,:)) < 0.05 * abs(setpts_A.z_des - eta0(3)), 1, 'first');
t_setA    = [];
if ~isempty(idx_5A),  t_setA = (idx_5A - 1) * dt_ctrl;  end

fprintf('  Final depth           : %.3f m  (target %.1f m)\n',  z_final, setpts_A.z_des);
fprintf('  Steady-state error    : %.4f m\n',                    e_z_ss);
if ~isempty(t_setA)
    fprintf('  5%% settling time    : %.1f s\n\n', t_setA);
else
    fprintf('  Did not reach 5%% band within %.0f s\n\n', t_end_A);
end

% =========================================================================
%  SCENARIO B — Heading Step:  ψ = 0°  →  90°
%
%  Tests yaw response. wrapToPi ensures the controller always takes the
%  shortest angular path (avoids going 270° the wrong way).
%  Depth and surge are held constant.
% =========================================================================

fprintf('--- Scenario B: Heading Step (0° → 90°) ---\n');

setpts_B.z_des   = -5;      % m   — hold initial 5 m depth
setpts_B.psi_des = pi/2;    % rad — 90° turn to starboard
setpts_B.u_des   =  0;      % m/s

t_end_B = 30;

[t_B, eta_B, nu_B, tau_B, err_B] = ...
    run_pid_sim(p, state0, setpts_B, t_end_B, dt_ctrl, ode_opts, []);

% --- Validation metrics ---
psi_final  = eta_B(6, end);
e_psi_ss   = abs(wrapToPi(setpts_B.psi_des - psi_final));
idx_5B     = find(abs(err_B(2,:)) < 0.05 * abs(setpts_B.psi_des - eta0(6)), 1, 'first');
t_setB     = [];
if ~isempty(idx_5B),  t_setB = (idx_5B - 1) * dt_ctrl;  end

fprintf('  Final heading         : %.2f deg  (target %.1f deg)\n', ...
        rad2deg(psi_final), rad2deg(setpts_B.psi_des));
fprintf('  Steady-state error    : %.4f deg\n', rad2deg(e_psi_ss));
if ~isempty(t_setB)
    fprintf('  5%% settling time    : %.1f s\n\n', t_setB);
else
    fprintf('  Did not reach 5%% band within %.0f s\n\n', t_end_B);
end

% =========================================================================
%  SCENARIO C — Surge Velocity Step:  u = 0  →  1 m/s
%
%  Tests surge speed tracking against combined linear + quadratic drag.
%  The integral term compensates the velocity-dependent drag at steady state.
%  Theoretical tau_X at u = 1 m/s: |Xu|*1 + |Xuu|*1^2 = 10 + 18 = 28 N.
% =========================================================================

fprintf('--- Scenario C: Surge Velocity Step (0 → 1 m/s) ---\n');

setpts_C.z_des   = -5;    % m
setpts_C.psi_des =  0;    % rad
setpts_C.u_des   =  1;    % m/s

t_end_C = 40;

[t_C, eta_C, nu_C, tau_C, err_C] = ...
    run_pid_sim(p, state0, setpts_C, t_end_C, dt_ctrl, ode_opts, []);

% --- Validation metrics ---
u_final   = nu_C(1, end);
e_u_ss    = abs(setpts_C.u_des - u_final);
idx_5C    = find(abs(err_C(3,:)) < 0.05 * abs(setpts_C.u_des - nu0(1)), 1, 'first');
t_setC    = [];
if ~isempty(idx_5C),  t_setC = (idx_5C - 1) * dt_ctrl;  end

tau_drag_ss = abs(p.Xu)*setpts_C.u_des + abs(p.Xuu)*setpts_C.u_des^2;

fprintf('  Final surge speed     : %.4f m/s  (target %.1f m/s)\n', u_final, setpts_C.u_des);
fprintf('  Steady-state error    : %.5f m/s\n',                      e_u_ss);
fprintf('  Drag balance tau_X    : %.2f N  (expected at u = %.1f m/s)\n', ...
        tau_drag_ss, setpts_C.u_des);
if ~isempty(t_setC)
    fprintf('  5%% settling time    : %.1f s\n\n', t_setC);
else
    fprintf('  Did not reach 5%% band within %.0f s\n\n', t_end_C);
end

% =========================================================================
%  SCENARIO D — Combined Mission + Disturbance Rejection
%
%  All three setpoints change simultaneously from the initial condition.
%  A 15 N downward (heave) disturbance is injected at t = 25 s for 3 s
%  to test the depth controller's ability to reject external forces.
%
%  Mission:   z_des = -10 m,   ψ_des = 45°,   u_des = 0.5 m/s
% =========================================================================

fprintf('--- Scenario D: Combined Mission + Disturbance ---\n');

setpts_D.z_des   = -10;    % m   — dive to 10 m
setpts_D.psi_des = pi/4;   % rad — 45° turn to NE
setpts_D.u_des   =  0.5;   % m/s — cruise speed

% Heave disturbance: 15 N downward (simulates current pushing vehicle deeper)
disturb_D.t_start = 25;                    % s
disturb_D.t_end   = 28;                    % s
disturb_D.wrench  = [0; 0; 15; 0; 0; 0];  % 6x1 N or N*m

t_end_D = 60;

[t_D, eta_D, nu_D, tau_D, err_D] = ...
    run_pid_sim(p, state0, setpts_D, t_end_D, dt_ctrl, ode_opts, disturb_D);

fprintf('  Final depth           : %.3f m  (target %.1f m)\n',   eta_D(3,end), setpts_D.z_des);
fprintf('  Final heading         : %.2f deg  (target %.1f deg)\n', ...
        rad2deg(eta_D(6,end)), rad2deg(setpts_D.psi_des));
fprintf('  Final surge speed     : %.4f m/s  (target %.2f m/s)\n', nu_D(1,end), setpts_D.u_des);
fprintf('  Disturbance: t = %.0f–%.0f s,  %d N heave\n\n', ...
        disturb_D.t_start, disturb_D.t_end, disturb_D.wrench(3));

% =========================================================================
%  PLOTS
% =========================================================================

plots_dir = fullfile(script_dir, 'plots');

% -----------------------------------------------------------------------
%  Figure 1 — Scenario A: Depth Step Response
%  Subplots: depth, heave velocity, heave control effort
% -----------------------------------------------------------------------

fig1 = figure(1);
fig1.Name = 'Phase 6 — Depth Step';
fig1.Position = [50, 500, 900, 600];

subplot(3, 1, 1);
plot(t_A, eta_A(3,:), 'b-', 'LineWidth', 2);
hold on;
yline(setpts_A.z_des, 'r--', 'LineWidth', 1.5, ...
      'Label', sprintf('z_{des} = %.0f m', setpts_A.z_des));
hold off;
ylabel('z — depth (m)');
title('Scenario A: Depth Step   z_{des} = -10 m  |  initial z = -5 m');
set(gca, 'YDir', 'reverse');
grid on;

subplot(3, 1, 2);
plot(t_A, nu_A(3,:), 'b-', 'LineWidth', 2);
yline(0, 'k:', 'LineWidth', 1);
ylabel('w — heave (m/s)');
grid on;

subplot(3, 1, 3);
stairs(t_A(1:end-1), tau_A(3,:), 'b-', 'LineWidth', 1.5);
yline( p.pid_z.u_max, 'r:', 'LineWidth', 1, 'Label', 'sat');
yline(-p.pid_z.u_max, 'r:', 'LineWidth', 1);
ylabel('\tau_Z — heave force (N)');
xlabel('Time (s)');
grid on;

saveas(fig1, fullfile(plots_dir, 'phase6_depth_step.png'));
fprintf('Saved: plots/phase6_depth_step.png\n');

% -----------------------------------------------------------------------
%  Figure 2 — Scenario B: Heading Step Response
%  Subplots: heading, yaw rate, yaw moment control effort
% -----------------------------------------------------------------------

fig2 = figure(2);
fig2.Name = 'Phase 6 — Heading Step';
fig2.Position = [50, 50, 900, 600];

subplot(3, 1, 1);
plot(t_B, rad2deg(eta_B(6,:)), 'b-', 'LineWidth', 2);
hold on;
yline(rad2deg(setpts_B.psi_des), 'r--', 'LineWidth', 1.5, ...
      'Label', sprintf('\\psi_{des} = %.0f°', rad2deg(setpts_B.psi_des)));
hold off;
ylabel('\psi — heading (deg)');
title('Scenario B: Heading Step   \psi_{des} = 90°  |  initial \psi = 0°');
grid on;

subplot(3, 1, 2);
plot(t_B, rad2deg(nu_B(6,:)), 'b-', 'LineWidth', 2);
yline(0, 'k:', 'LineWidth', 1);
ylabel('r — yaw rate (deg/s)');
grid on;

subplot(3, 1, 3);
stairs(t_B(1:end-1), tau_B(6,:), 'b-', 'LineWidth', 1.5);
yline( p.pid_psi.u_max, 'r:', 'LineWidth', 1, 'Label', 'sat');
yline(-p.pid_psi.u_max, 'r:', 'LineWidth', 1);
ylabel('\tau_N — yaw moment (N·m)');
xlabel('Time (s)');
grid on;

saveas(fig2, fullfile(plots_dir, 'phase6_heading_step.png'));
fprintf('Saved: plots/phase6_heading_step.png\n');

% -----------------------------------------------------------------------
%  Figure 3 — Scenario C: Surge Velocity Step Response
%  Subplots: surge speed, north position, surge force
% -----------------------------------------------------------------------

fig3 = figure(3);
fig3.Name = 'Phase 6 — Surge Velocity Step';
fig3.Position = [1000, 500, 900, 600];

subplot(3, 1, 1);
plot(t_C, nu_C(1,:), 'b-', 'LineWidth', 2);
hold on;
yline(setpts_C.u_des, 'r--', 'LineWidth', 1.5, ...
      'Label', sprintf('u_{des} = %.1f m/s', setpts_C.u_des));
hold off;
ylabel('u — surge speed (m/s)');
title('Scenario C: Surge Velocity Step   u_{des} = 1 m/s  |  initial u = 0');
grid on;

subplot(3, 1, 2);
plot(t_C, eta_C(1,:), 'b-', 'LineWidth', 2);
ylabel('x — north position (m)');
grid on;

subplot(3, 1, 3);
stairs(t_C(1:end-1), tau_C(1,:), 'b-', 'LineWidth', 1.5);
yline( p.pid_u.u_max, 'r:', 'LineWidth', 1, 'Label', 'sat');
yline(-p.pid_u.u_max, 'r:', 'LineWidth', 1);
ylabel('\tau_X — surge force (N)');
xlabel('Time (s)');
grid on;

saveas(fig3, fullfile(plots_dir, 'phase6_surge_step.png'));
fprintf('Saved: plots/phase6_surge_step.png\n');

% -----------------------------------------------------------------------
%  Figure 4 — Scenario D: Combined Mission + Disturbance Rejection
%  Subplots: depth, heading, surge speed, 3D trajectory
%  Pink shading marks the disturbance window.
% -----------------------------------------------------------------------

fig4 = figure(4);
fig4.Name = 'Phase 6 — Combined Mission';
fig4.Position = [1000, 50, 1100, 700];

dw_x = [disturb_D.t_start, disturb_D.t_end, disturb_D.t_end, disturb_D.t_start];

subplot(2, 2, 1);
plot(t_D, eta_D(3,:), 'b-', 'LineWidth', 2);
hold on;
yline(setpts_D.z_des, 'r--', 'LineWidth', 1.5, 'Label', 'z_{des}');
yl = ylim;
patch(dw_x, [yl(1) yl(1) yl(2) yl(2)], [1 0.8 0.8], 'FaceAlpha', 0.35, 'EdgeColor', 'none');
hold off;
ylabel('z  (m)');
title('Depth  (z_{des} = -10 m)');
set(gca, 'YDir', 'reverse');
grid on;

subplot(2, 2, 2);
plot(t_D, rad2deg(eta_D(6,:)), 'b-', 'LineWidth', 2);
hold on;
yline(rad2deg(setpts_D.psi_des), 'r--', 'LineWidth', 1.5, 'Label', '\psi_{des}');
hold off;
ylabel('\psi  (deg)');
title('Heading  (\psi_{des} = 45°)');
grid on;

subplot(2, 2, 3);
plot(t_D, nu_D(1,:), 'b-', 'LineWidth', 2);
hold on;
yline(setpts_D.u_des, 'r--', 'LineWidth', 1.5, 'Label', 'u_{des}');
hold off;
ylabel('u  (m/s)');
xlabel('Time (s)');
title('Surge Speed  (u_{des} = 0.5 m/s)');
grid on;

subplot(2, 2, 4);
plot3(eta_D(2,:), eta_D(1,:), eta_D(3,:), 'b-', 'LineWidth', 2);
hold on;
plot3(eta_D(2,1),   eta_D(1,1),   eta_D(3,1),   'go', 'MarkerSize', 10, ...
      'MarkerFaceColor', 'g', 'DisplayName', 'Start');
plot3(eta_D(2,end), eta_D(1,end), eta_D(3,end), 'rs', 'MarkerSize', 10, ...
      'MarkerFaceColor', 'r', 'DisplayName', 'End');
hold off;
xlabel('East (m)');  ylabel('North (m)');  zlabel('Down (m)');
title('3D Trajectory');
set(gca, 'ZDir', 'reverse');
grid on;
legend('Trajectory', 'Start', 'End', 'Location', 'best');

sgtitle('Scenario D: Combined Mission + Disturbance Rejection  (pink = 15 N heave disturbance)');

saveas(fig4, fullfile(plots_dir, 'phase6_combined.png'));
fprintf('Saved: plots/phase6_combined.png\n');

% -----------------------------------------------------------------------
%  Figure 5 — Tracking Errors (Scenario D)
%  Three subplots: depth error, heading error, surge velocity error
% -----------------------------------------------------------------------

fig5 = figure(5);
fig5.Name = 'Phase 6 — Tracking Errors';
fig5.Position = [50, 200, 900, 600];

t_ctrl_D = t_D(1:end-1);   % N error samples (one per control step)

subplot(3, 1, 1);
plot(t_ctrl_D, err_D(1,:), 'b-', 'LineWidth', 2);
hold on;
yline(0, 'k:', 'LineWidth', 1);
yl = ylim;
patch(dw_x, [yl(1) yl(1) yl(2) yl(2)], [1 0.8 0.8], 'FaceAlpha', 0.35, 'EdgeColor', 'none');
hold off;
ylabel('e_z  (m)');
title('Tracking Errors — Scenario D   (pink band = disturbance)');
grid on;

subplot(3, 1, 2);
plot(t_ctrl_D, rad2deg(err_D(2,:)), 'b-', 'LineWidth', 2);
hold on;
yline(0, 'k:', 'LineWidth', 1);
yl = ylim;
patch(dw_x, [yl(1) yl(1) yl(2) yl(2)], [1 0.8 0.8], 'FaceAlpha', 0.35, 'EdgeColor', 'none');
hold off;
ylabel('e_\psi  (deg)');
grid on;

subplot(3, 1, 3);
plot(t_ctrl_D, err_D(3,:), 'b-', 'LineWidth', 2);
hold on;
yline(0, 'k:', 'LineWidth', 1);
yl = ylim;
patch(dw_x, [yl(1) yl(1) yl(2) yl(2)], [1 0.8 0.8], 'FaceAlpha', 0.35, 'EdgeColor', 'none');
hold off;
ylabel('e_u  (m/s)');
xlabel('Time (s)');
grid on;

saveas(fig5, fullfile(plots_dir, 'phase6_errors.png'));
fprintf('Saved: plots/phase6_errors.png\n\n');

% =========================================================================
%  SAVE DATA
% =========================================================================

data_dir  = fullfile(script_dir, 'data');
save_file = fullfile(data_dir, 'phase6_simulation.mat');
save(save_file, ...
     't_A', 'eta_A', 'nu_A', 'tau_A', 'err_A', ...
     't_B', 'eta_B', 'nu_B', 'tau_B', 'err_B', ...
     't_C', 'eta_C', 'nu_C', 'tau_C', 'err_C', ...
     't_D', 'eta_D', 'nu_D', 'tau_D', 'err_D', ...
     'setpts_A', 'setpts_B', 'setpts_C', 'setpts_D', 'p');
fprintf('Simulation data saved to: data/phase6_simulation.mat\n\n');

% =========================================================================
%  SUMMARY
% =========================================================================

fprintf('==============================================\n');
fprintf('  Phase 6 complete!\n');
fprintf('\n  Controllers implemented:\n');
fprintf('    Depth   — PID  Kp=%4.1f  Ki=%4.1f  Kd=%4.1f\n', ...
        p.pid_z.Kp,   p.pid_z.Ki,   p.pid_z.Kd);
fprintf('    Heading — PID  Kp=%4.1f  Ki=%4.1f  Kd=%4.1f\n', ...
        p.pid_psi.Kp, p.pid_psi.Ki, p.pid_psi.Kd);
fprintf('    Surge   — PI   Kp=%4.1f  Ki=%4.1f  Kd=%4.1f\n', ...
        p.pid_u.Kp,   p.pid_u.Ki,   p.pid_u.Kd);
fprintf('\n  Next: Phase 7 — Waypoint navigation (LOS guidance)\n');
fprintf('==============================================\n');

% =========================================================================
%  LOCAL FUNCTION — run_pid_sim
%  Runs a closed-loop PID simulation for a given duration.
%
%  INPUTS:
%    p        — parameter struct (must include p.pid_z, p.pid_psi, p.pid_u)
%    state0   — 12x1 initial state [eta; nu]
%    setpts   — struct: .z_des, .psi_des, .u_des
%    t_end    — simulation duration [s]
%    dt_ctrl  — control update interval [s]
%    ode_opts — options struct for ode45
%    disturb  — disturbance struct (.t_start, .t_end, .wrench 6x1), or []
%
%  OUTPUTS:
%    t_hist, eta_hist, nu_hist — time and state history (N+1 samples)
%    tau_hist                  — 6 x N control effort (N samples)
%    err_hist                  — 3 x N tracking errors [e_z; e_psi; e_u]
%
%  PHYSICAL LAYOUT OF tau_cmd:
%    tau_cmd = [tau_X;  0;  tau_Z;  0;  0;  tau_N]
%               surge  sway  heave roll pitch  yaw
%    sway (2) and roll (4) are unactuated.
%    pitch (5) is left to restoring forces — no dedicated PID in Phase 6.
% =========================================================================

function [t_hist, eta_hist, nu_hist, tau_hist, err_hist] = ...
         run_pid_sim(p, state0, setpts, t_end, dt_ctrl, ode_opts, disturb)

    N = floor(t_end / dt_ctrl);

    % Pre-allocate — avoids growing arrays inside the loop
    t_hist   = zeros(1, N + 1);
    eta_hist = zeros(6, N + 1);
    nu_hist  = zeros(6, N + 1);
    tau_hist = zeros(6, N);
    err_hist = zeros(3, N);

    % Initialise PID states: integral accumulator and previous error
    pid_z   = struct('integral', 0, 'prev_error', 0);
    pid_psi = struct('integral', 0, 'prev_error', 0);
    pid_u   = struct('integral', 0, 'prev_error', 0);

    % Store initial state (k = 0)
    t_hist(1)      = 0;
    eta_hist(:, 1) = state0(1:6);
    nu_hist(:,  1) = state0(7:12);

    state = state0;

    for k = 1:N

        t_now = (k - 1) * dt_ctrl;
        eta   = state(1:6);
        nu    = state(7:12);

        % ---------------------------------------------------------------
        %  Compute tracking errors
        %  Heading uses wrapToPi so the shortest angular path is taken.
        %  Without wrapToPi, a 350° → 10° command would go the wrong way.
        % ---------------------------------------------------------------

        e_z   = setpts.z_des   - eta(3);
        e_psi = wrapToPi(setpts.psi_des - eta(6));
        e_u   = setpts.u_des   - nu(1);

        % ---------------------------------------------------------------
        %  Run each PID — returns saturated output and updated state
        % ---------------------------------------------------------------

        [tau_z,   pid_z  ] = pid_controller(e_z,   pid_z,   p.pid_z,   dt_ctrl);
        [tau_psi, pid_psi] = pid_controller(e_psi, pid_psi, p.pid_psi, dt_ctrl);
        [tau_u,   pid_u  ] = pid_controller(e_u,   pid_u,   p.pid_u,   dt_ctrl);

        % ---------------------------------------------------------------
        %  Assemble 6x1 wrench command
        %  Elements 2 (sway), 4 (roll), 5 (pitch) are set to zero:
        %    sway  — unactuated (no lateral thrusters)
        %    roll  — stabilised passively by gravity/buoyancy offset
        %    pitch — stabilised passively; no explicit PID in Phase 6
        % ---------------------------------------------------------------

        p.tau_cmd = [tau_u; 0; tau_z; 0; 0; tau_psi];

        % ---------------------------------------------------------------
        %  Inject optional external disturbance
        %  Added directly to tau_cmd so it passes through compute_thrust
        %  exactly as if extra actuator effort were requested. For heave
        %  disturbances this is physically equivalent to a current force.
        % ---------------------------------------------------------------

        if ~isempty(disturb)
            if t_now >= disturb.t_start && t_now < disturb.t_end
                p.tau_cmd = p.tau_cmd + disturb.wrench;
            end
        end

        % ---------------------------------------------------------------
        %  Integrate dynamics over one control interval [t_now, t_now+dt]
        %  ode45 uses p.tau_cmd (constant within this segment) at each
        %  sub-step via dynamics.m → compute_thrust.
        % ---------------------------------------------------------------

        t_span = [t_now, t_now + dt_ctrl];
        [~, st_seg] = ode45(@(t, s) auv_ode(t, s, p), t_span, state, ode_opts);
        state = st_seg(end, :)';

        % ---------------------------------------------------------------
        %  Store history (k+1 = state after this interval)
        % ---------------------------------------------------------------

        t_hist(k + 1)      = t_now + dt_ctrl;
        eta_hist(:, k + 1) = state(1:6);
        nu_hist(:,  k + 1) = state(7:12);
        tau_hist(:, k)     = p.tau_cmd;
        err_hist(:, k)     = [e_z; e_psi; e_u];

    end

end

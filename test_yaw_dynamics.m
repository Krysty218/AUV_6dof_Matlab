% =========================================================================
% test_yaw_dynamics.m
% Subsystem isolation diagnostic — runs two scenarios at fixed setpoints
% and compares them to localize the failing subsystem.
%
% SCENARIOS:
%   A : u_des = 0   — depth + heading hold, NO surge.
%   B : u_des = 1   — depth + heading hold WITH 1 m/s surge.
%
% Both use psi_des = 0 (due North) and z_des = -5 m (5 m depth) for 60 s.
% No guidance, no waypoint switching. Just three independent SISO PIDs.
%
% INTERPRETATION:
%   A pass, B pass : depth + heading + dynamics all healthy.
%                    Phase 7 problem is in guidance / switching.
%   A pass, B fail : surge-induced coupling. Surge thrust at body z=0 with
%                    CG offset r_G=[0;0;0.02] creates a pitch moment;
%                    pitch then leaks into NED z via z_dot ≈ -u·sin(θ).
%                    Or surge×yaw-rate Coriolis bleeds into heave/sway.
%   A fail         : depth controller or dynamics is broken independent
%                    of surge. Sign error, gain error, or unstable plant.
%
% LOGGED PER SCENARIO (every control tick):
%   eta(6×N+1)  pose  [x; y; z; phi; theta; psi]
%   nu(6×N+1)   body velocities  [u; v; w; p; q; r]
%   tau(6×N)    commanded wrench
%   gv(6×N)     restoring forces from restoring_forces(eta, p)
%   err(3×N)    PID errors  [e_z; e_psi; e_u]
%
% OUTPUTS:
%   plots/test_diag_A.png   9-panel diagnostic for scenario A
%   plots/test_diag_B.png   9-panel diagnostic for scenario B
%   data/test_diagnostic.mat  raw histories of both scenarios
% =========================================================================

clear; clc; close all;

fprintf('==============================================\n');
fprintf('  AUV Subsystem Isolation Diagnostic\n');
fprintf('==============================================\n');

script_dir = fileparts(mfilename('fullpath'));
addpath(fullfile(script_dir, 'scripts'));
addpath(fullfile(script_dir, 'functions'));
addpath(fullfile(script_dir, 'controllers'));

init_params;

t_end   = 60;
psi_des = 0;
z_des   = -5;

% =========================================================================
%  Scenario A — no surge
% =========================================================================
fprintf('\n--- Scenario A : u_des = 0  (no surge) ---\n');
A = run_diagnostic(p, 0.0, psi_des, z_des, t_end);
report_scenario(A, z_des, psi_des);

% =========================================================================
%  Scenario B — with surge
% =========================================================================
fprintf('\n--- Scenario B : u_des = 1  (with surge) ---\n');
B = run_diagnostic(p, 1.0, psi_des, z_des, t_end);
report_scenario(B, z_des, psi_des);

% =========================================================================
%  Comparison & automatic diagnosis
% =========================================================================
fprintf('\n==============================================\n');
fprintf('  Diagnosis\n');
fprintf('==============================================\n');

A_depth_pass = max(abs(A.eta(3,:) - z_des))           < 1.0;
A_hdg_pass   = max(abs(rad2deg(A.eta(6,:) - psi_des))) < 5.0;
A_pitch_pass = max(abs(rad2deg(A.eta(5,:))))            < 5.0;

B_depth_pass = max(abs(B.eta(3,:) - z_des))           < 1.0;
B_hdg_pass   = max(abs(rad2deg(B.eta(6,:) - psi_des))) < 5.0;
B_pitch_pass = max(abs(rad2deg(B.eta(5,:))))            < 5.0;

fprintf('  Scenario A (no surge):\n');
fprintf('    depth hold : %s   (max err = %.2f m)\n',  tern(A_depth_pass,'PASS','FAIL'), max(abs(A.eta(3,:)-z_des)));
fprintf('    heading    : %s   (max err = %.2f deg)\n',tern(A_hdg_pass,  'PASS','FAIL'), max(abs(rad2deg(A.eta(6,:)-psi_des))));
fprintf('    pitch hold : %s   (max |theta| = %.2f deg)\n',tern(A_pitch_pass,'PASS','FAIL'), max(abs(rad2deg(A.eta(5,:)))));

fprintf('  Scenario B (with surge):\n');
fprintf('    depth hold : %s   (max err = %.2f m)\n',  tern(B_depth_pass,'PASS','FAIL'), max(abs(B.eta(3,:)-z_des)));
fprintf('    heading    : %s   (max err = %.2f deg)\n',tern(B_hdg_pass,  'PASS','FAIL'), max(abs(rad2deg(B.eta(6,:)-psi_des))));
fprintf('    pitch hold : %s   (max |theta| = %.2f deg)\n',tern(B_pitch_pass,'PASS','FAIL'), max(abs(rad2deg(B.eta(5,:)))));

fprintf('\n  Conclusion:\n');
if A_depth_pass && A_hdg_pass && B_depth_pass && B_hdg_pass
    fprintf('    Depth + heading subsystems are HEALTHY in both modes.\n');
    fprintf('    The Phase 7 spin must be a guidance/switching issue.\n');
elseif A_depth_pass && ~B_depth_pass
    fprintf('    SURGE-INDUCED COUPLING is the bug.\n');
    fprintf('    Without surge, depth holds cleanly. With surge, depth diverges.\n');
    fprintf('    Likely root: surge thrust creates a pitch moment about CG\n');
    fprintf('    (r_G = [0;0;0.02], surge applied at body z=0), or surge*r\n');
    fprintf('    Coriolis bleeds into heave once the heading PID nudges r.\n');
    if ~B_pitch_pass
        fprintf('    Confirmed: pitch in B reaches %.1f deg — the pitch leak.\n', ...
                max(abs(rad2deg(B.eta(5,:)))));
    end
    fprintf('    Fix candidates:\n');
    fprintf('      1. Add a pitch PID (4th SISO loop) commanding tau_M.\n');
    fprintf('      2. Re-tune depth PID gains with surge in plant model.\n');
    fprintf('      3. Add a feed-forward heave term to cancel surge*pitch.\n');
elseif ~A_depth_pass
    fprintf('    DEPTH CONTROLLER OR DYNAMICS IS BROKEN.\n');
    fprintf('    Even with no surge, depth diverges. Inspect:\n');
    fprintf('      - sign of e_z = z_des - eta(3) in PID error  [main_phase7.m]\n');
    fprintf('      - sign of tau_z in p.tau_cmd assembly         [main_phase7.m]\n');
    fprintf('      - sign of g(3) in restoring_forces.m          [functions/]\n');
    fprintf('      - depth PID gains in init_params.m Section 10\n');
    fprintf('      - dynamics.m heave equation\n');
end
fprintf('==============================================\n\n');

% =========================================================================
%  Plots & data save
% =========================================================================

plots_dir = fullfile(script_dir, 'plots', 'diagnostics');
data_dir  = fullfile(script_dir, 'data');
if ~exist(plots_dir, 'dir'), mkdir(plots_dir); end

plot_scenario('Scenario A : u_des = 0 (no surge)',  A, ...
              fullfile(plots_dir, 'test_diag_A.png'), z_des, psi_des);
plot_scenario('Scenario B : u_des = 1 (with surge)', B, ...
              fullfile(plots_dir, 'test_diag_B.png'), z_des, psi_des);

save(fullfile(data_dir, 'test_diagnostic.mat'), 'A', 'B', 'z_des', 'psi_des');
fprintf('Saved: data/test_diagnostic.mat\n\n');

% =========================================================================
%  Local functions
% =========================================================================

function S = run_diagnostic(p, u_des, psi_des, z_des, t_end)
% Run a closed-loop sim with fixed setpoints; log everything.

    eta0  = [0; 0; -5; 0; 0; 0];
    nu0   = zeros(6, 1);
    state = [eta0; nu0];

    dt       = 0.1;
    N        = floor(t_end / dt);
    ode_opts = odeset('RelTol', 1e-6, 'AbsTol', 1e-8, 'MaxStep', p.dt);

    t   = zeros(1, N + 1);
    eta = zeros(6, N + 1);
    nu  = zeros(6, N + 1);
    tau = zeros(6, N);
    gv  = zeros(6, N);
    err = zeros(3, N);

    eta(:, 1) = eta0;
    nu(:,  1) = nu0;

    pid_z     = struct('integral', 0, 'prev_error', 0);
    pid_psi   = struct('integral', 0, 'prev_error', 0);
    pid_u     = struct('integral', 0, 'prev_error', 0);
    pid_pitch = struct('integral', 0, 'prev_error', 0);

    theta_des = 0;   % keep level

    for k = 1:N
        tk      = (k - 1) * dt;
        eta_now = state(1:6);
        nu_now  = state(7:12);

        e_z     = z_des     - eta_now(3);
        e_psi   = wrapToPi(psi_des   - eta_now(6));
        e_theta = wrapToPi(theta_des - eta_now(5));
        e_u     = u_des     - nu_now(1);

        [tau_z,   pid_z]     = pid_controller(e_z,     pid_z,     p.pid_z,     dt);
        [tau_psi, pid_psi]   = pid_controller(e_psi,   pid_psi,   p.pid_psi,   dt);
        [tau_M,   pid_pitch] = pid_controller(e_theta, pid_pitch, p.pid_pitch, dt);
        [tau_u,   pid_u]     = pid_controller(e_u,     pid_u,     p.pid_u,     dt);

        p.tau_cmd = [tau_u; 0; tau_z; 0; tau_M; tau_psi];

        gv(:, k)  = restoring_forces(eta_now, p);
        tau(:, k) = p.tau_cmd;
        err(:, k) = [e_z; e_psi; e_u];

        [~, st_seg] = ode45(@(t, s) auv_ode(t, s, p), ...
                            [tk, tk + dt], state, ode_opts);
        state = st_seg(end, :)';

        t(k + 1)      = tk + dt;
        eta(:, k + 1) = state(1:6);
        nu(:,  k + 1) = state(7:12);
    end

    S.t       = t;
    S.eta     = eta;
    S.nu      = nu;
    S.tau     = tau;
    S.gv      = gv;
    S.err     = err;
    S.u_des   = u_des;
    S.psi_des = psi_des;
    S.z_des   = z_des;
end

function report_scenario(S, z_des, psi_des)
    fprintf('  Final pose : N=%6.2f  E=%6.2f  z=%6.2f m   |   roll=%6.2f  pitch=%6.2f  hdg=%6.2f deg\n', ...
        S.eta(1,end), S.eta(2,end), S.eta(3,end), ...
        rad2deg(S.eta(4,end)), rad2deg(S.eta(5,end)), rad2deg(S.eta(6,end)));
    fprintf('  Final vel  : u=%5.2f  v=%5.2f  w=%5.2f m/s   |   p=%6.3f  q=%6.3f  r=%6.3f rad/s\n', ...
        S.nu(1,end), S.nu(2,end), S.nu(3,end), ...
        S.nu(4,end), S.nu(5,end), S.nu(6,end));
    fprintf('  Max |z - z_des|   = %6.2f m\n', max(abs(S.eta(3,:) - z_des)));
    fprintf('  Max |hdg - psi|   = %6.2f deg\n', max(abs(rad2deg(S.eta(6,:) - psi_des))));
    fprintf('  Max |pitch|       = %6.2f deg\n', max(abs(rad2deg(S.eta(5,:)))));
    fprintf('  Max |roll|        = %6.2f deg\n', max(abs(rad2deg(S.eta(4,:)))));
    fprintf('  Max |q| (pitch r) = %6.3f rad/s\n', max(abs(S.nu(5,:))));
    fprintf('  Max |w| (heave v) = %6.3f m/s\n', max(abs(S.nu(3,:))));
    fprintf('  Max |tau_z|       = %6.1f N\n', max(abs(S.tau(3,:))));
    fprintf('  Max |tau_psi|     = %6.1f N*m\n', max(abs(S.tau(6,:))));
end

function plot_scenario(name, S, save_path, z_des, psi_des)
    f = figure('Name', ['Diagnostic — ', name], 'Position', [50, 50, 1500, 900]);

    t  = S.t;
    tk = t(1:end-1);

    % 1. Top-down trajectory
    subplot(3,3,1);
    plot(S.eta(2,:), S.eta(1,:), 'b-', 'LineWidth', 2); hold on;
    plot(0, 0, 'go', 'MarkerSize', 10, 'MarkerFaceColor', 'g');
    xlabel('East (m)'); ylabel('North (m)');
    title('Top-down trajectory');
    axis equal; grid on;

    % 2. Depth
    subplot(3,3,2);
    plot(t, S.eta(3,:), 'b-', 'LineWidth', 2); hold on;
    yline(z_des, 'r--', 'LineWidth', 1.5);
    set(gca, 'YDir', 'reverse');
    xlabel('Time (s)'); ylabel('z (m)');
    title('Depth z'); grid on;

    % 3. Heading
    subplot(3,3,3);
    plot(t, rad2deg(S.eta(6,:)), 'b-', 'LineWidth', 2); hold on;
    yline(rad2deg(psi_des), 'r--', 'LineWidth', 1.5);
    xlabel('Time (s)'); ylabel('Heading \psi (deg)');
    title('Heading'); grid on;

    % 4. Roll
    subplot(3,3,4);
    plot(t, rad2deg(S.eta(4,:)), 'b-', 'LineWidth', 2);
    xlabel('Time (s)'); ylabel('Roll \phi (deg)');
    title('Roll'); grid on;

    % 5. Pitch  (KEY for surge-coupling diagnosis)
    subplot(3,3,5);
    plot(t, rad2deg(S.eta(5,:)), 'b-', 'LineWidth', 2);
    xlabel('Time (s)'); ylabel('Pitch \theta (deg)');
    title('Pitch  (key — surge coupling indicator)'); grid on;

    % 6. Body linear velocities
    subplot(3,3,6);
    plot(t, S.nu(1,:), 'b-', 'LineWidth', 1.5); hold on;
    plot(t, S.nu(2,:), 'g-', 'LineWidth', 1.5);
    plot(t, S.nu(3,:), 'r-', 'LineWidth', 1.5);
    legend('u (surge)','v (sway)','w (heave)','Location','best');
    xlabel('Time (s)'); ylabel('Velocity (m/s)');
    title('Body linear velocities'); grid on;

    % 7. Body angular rates
    subplot(3,3,7);
    plot(t, S.nu(4,:), 'b-', 'LineWidth', 1.5); hold on;
    plot(t, S.nu(5,:), 'g-', 'LineWidth', 1.5);
    plot(t, S.nu(6,:), 'r-', 'LineWidth', 1.5);
    legend('p (roll)','q (pitch)','r (yaw)','Location','best');
    xlabel('Time (s)'); ylabel('Angular rate (rad/s)');
    title('Body angular rates'); grid on;

    % 8. Commanded wrench
    subplot(3,3,8);
    plot(tk, S.tau(1,:), 'b-', 'LineWidth', 1.5); hold on;
    plot(tk, S.tau(3,:), 'r-', 'LineWidth', 1.5);
    plot(tk, S.tau(6,:), 'g-', 'LineWidth', 1.5);
    legend('\tau_X (surge)','\tau_Z (heave)','\tau_N (yaw)','Location','best');
    xlabel('Time (s)'); ylabel('Force / Moment');
    title('Commanded wrench'); grid on;

    % 9. Restoring forces from g(eta)
    subplot(3,3,9);
    plot(tk, S.gv(3,:), 'r-', 'LineWidth', 1.5); hold on;
    plot(tk, S.gv(5,:), 'b-', 'LineWidth', 1.5);
    legend('g_Z (heave restoring)','g_M (pitch restoring)','Location','best');
    xlabel('Time (s)'); ylabel('Restoring force / moment');
    title('Restoring g(\eta)'); grid on;

    sgtitle(['Diagnostic — ', name], 'FontWeight', 'bold');
    saveas(f, save_path);
    fprintf('Saved: %s\n', save_path);
end

function s = tern(cond, a, b)
    if cond, s = a; else, s = b; end
end

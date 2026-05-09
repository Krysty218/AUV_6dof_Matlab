% =========================================================================
% main_phase5.m
% Phase 5 Entry Point — Thruster Model Validation
%
% PROJECT: 6-DoF Autonomous Underwater Vehicle Simulation Framework
% PHASE:   5 — Thruster Model (allocation, saturation)
%
% NEW IN PHASE 5:
%   thruster_allocation.m builds B (6x4) from geometry in p.
%   compute_thrust.m maps tau_cmd → saturated f → achievable tau.
%   dynamics.m now uses compute_thrust(p.tau_cmd, p) instead of zeros.
%
% THREE TEST SCENARIOS:
%   A — Surge step  (tau_cmd = [20;0;0;0;0;0] N)
%   B — Heave step  (tau_cmd = [0;0;10;0;0;0] N)
%   C — Surge+Yaw   (tau_cmd = [5;0;0;0;0;2]  N/N*m)
%   + Saturation test with over-requested surge
%
% HOW TO RUN:
%   Navigate to auv_project/, then: main_phase5
%
% OUTPUTS:
%   4 PNG files in plots/phase5_*.png
%   1 MAT file  in data/phase5_simulation.mat
% =========================================================================

clear; clc; close all;

fprintf('==============================================\n');
fprintf('  AUV Phase 5 — Thruster Model\n');
fprintf('==============================================\n\n');

script_dir = fileparts(mfilename('fullpath'));
addpath(fullfile(script_dir, 'scripts'));
addpath(fullfile(script_dir, 'functions'));

init_params;

% Print thruster allocation matrix for inspection
[B, ~] = thruster_allocation(p);
fprintf('Thruster allocation matrix B (6x%d):\n', size(B,2));
fprintf('  Rows: X  Y  Z  K  M  N\n');
disp(B);

% =========================================================================
%  COMMON SETUP
% =========================================================================

% All scenarios start from rest at 5 m depth, level attitude
eta0 = [0; 0; -5; 0; 0; 0];
nu0  = zeros(6, 1);
state0 = [eta0; nu0];

t_end  = 30;
opts   = odeset('RelTol', 1e-6, 'AbsTol', 1e-8, 'MaxStep', p.dt);

% =========================================================================
%  SCENARIO A — Surge Step  tau_X = 20 N
%  Expected steady-state: 10*u + 18*u^2 = 20  →  u_ss ≈ 0.88 m/s
% =========================================================================

p.tau_cmd = [20; 0; 0; 0; 0; 0];
tau_A_actual = compute_thrust(p.tau_cmd, p);
fprintf('Scenario A — tau_cmd = [20;0;0;0;0;0]\n');
fprintf('  Achievable tau_X = %.3f N  (saturation check: should equal 20)\n\n', tau_A_actual(1));

[t_A, stA] = ode45(@(t,s) auv_ode(t,s,p), [0, t_end], state0, opts);
stA = stA';
eta_A = stA(1:6,:);
nu_A  = stA(7:12,:);

u_ss_expected = (-10 + sqrt(100 + 4*18*20)) / (2*18);
fprintf('  u_ss expected ≈ %.3f m/s,  simulated final u = %.3f m/s\n\n', ...
    u_ss_expected, nu_A(1,end));

% =========================================================================
%  SCENARIO B — Heave Step  tau_Z = 10 N (downward)
%  Net vertical: tau_Z + (W-B)  →  AUV sinks when tau > buoyancy restoring
% =========================================================================

p.tau_cmd = [0; 0; 10; 0; 0; 0];
fprintf('Scenario B — tau_cmd = [0;0;10;0;0;0]\n\n');

[t_B, stB] = ode45(@(t,s) auv_ode(t,s,p), [0, t_end], state0, opts);
stB = stB';
eta_B = stB(1:6,:);
nu_B  = stB(7:12,:);

% =========================================================================
%  SCENARIO C — Surge + Yaw  tau_X=5 N, tau_N=2 N*m
% =========================================================================

p.tau_cmd = [5; 0; 0; 0; 0; 2];
fprintf('Scenario C — tau_cmd = [5;0;0;0;0;2]\n\n');

[t_C, stC] = ode45(@(t,s) auv_ode(t,s,p), [0, t_end], state0, opts);
stC = stC';
eta_C = stC(1:6,:);
nu_C  = stC(7:12,:);

% =========================================================================
%  SATURATION TEST — Request tau_X = 200 N (far above physical limit)
% =========================================================================

tau_sat_cmd    = [200; 0; 0; 0; 0; 0];
tau_sat_actual = compute_thrust(tau_sat_cmd, p);
fprintf('Saturation test — tau_cmd = [200;0;0;0;0;0]\n');
fprintf('  Achievable tau_X = %.1f N  (limit = 2 * F_max = %.0f N)\n\n', ...
    tau_sat_actual(1), 2*p.F_max);

p.tau_cmd = tau_sat_actual;   % feed back achievable, not requested
[t_sat, stsat] = ode45(@(t,s) auv_ode(t,s,p), [0, t_end], state0, opts);
stsat = stsat';
nu_sat = stsat(7:12,:);

% =========================================================================
%  SECTION 6: PLOTS
% =========================================================================

plots_dir = fullfile(script_dir, 'plots');

% ----- Figure 1: Scenario A — Surge ----------------------------------------

fig1 = figure(1);
fig1.Name = 'Phase 5 — Scenario A: Surge Step';
fig1.Position = [50, 500, 820, 460];

subplot(2, 1, 1);
plot(t_A, eta_A(1,:), 'b-', 'LineWidth', 2);
ylabel('x — North (m)');
title('Scenario A: Surge Step  \tau_X = 20 N  |  start from rest');
grid on;

subplot(2, 1, 2);
plot(t_A, nu_A(1,:), 'b-', 'LineWidth', 2);
hold on;
yline(u_ss_expected, 'r--', 'LineWidth', 1.5, ...
      'Label', sprintf('u_{ss} = %.2f m/s', u_ss_expected));
hold off;
ylabel('u — surge (m/s)');
xlabel('Time (s)');
grid on;

saveas(fig1, fullfile(plots_dir, 'phase5_surge.png'));
fprintf('Saved: plots/phase5_surge.png\n');

% ----- Figure 2: Scenario B — Heave ----------------------------------------

fig2 = figure(2);
fig2.Name = 'Phase 5 — Scenario B: Heave Step';
fig2.Position = [50, 50, 820, 460];

subplot(2, 1, 1);
plot(t_B, eta_B(3,:), 'b-', 'LineWidth', 2);
ylabel('z — Down (m)');
title('Scenario B: Heave Step  \tau_Z = 10 N  |  start from rest');
grid on;
set(gca, 'YDir', 'reverse');   % depth increases downward

subplot(2, 1, 2);
plot(t_B, nu_B(3,:), 'b-', 'LineWidth', 2);
ylabel('w — heave (m/s)');
xlabel('Time (s)');
grid on;

saveas(fig2, fullfile(plots_dir, 'phase5_heave.png'));
fprintf('Saved: plots/phase5_heave.png\n');

% ----- Figure 3: Scenario C — Surge + Yaw -----------------------------------

fig3 = figure(3);
fig3.Name = 'Phase 5 — Scenario C: Surge + Yaw';
fig3.Position = [900, 400, 820, 460];

subplot(2, 1, 1);
plot(t_C, rad2deg(eta_C(6,:)), 'b-', 'LineWidth', 2);
ylabel('\psi — Yaw (deg)');
title('Scenario C: Surge + Yaw  \tau_X = 5 N, \tau_N = 2 N·m  |  start from rest');
grid on;

subplot(2, 1, 2);
hold on;
plot(t_C, nu_C(1,:), 'b-',  'LineWidth', 1.8, 'DisplayName', 'u (surge, m/s)');
plot(t_C, nu_C(6,:), 'r--', 'LineWidth', 1.8, 'DisplayName', 'r (yaw rate, rad/s)');
hold off;
ylabel('Velocity');
xlabel('Time (s)');
legend('Location', 'southeast');
grid on;

saveas(fig3, fullfile(plots_dir, 'phase5_yaw.png'));
fprintf('Saved: plots/phase5_yaw.png\n');

% ----- Figure 4: Saturation Test --------------------------------------------

fig4 = figure(4);
fig4.Name = 'Phase 5 — Saturation Test';
fig4.Position = [900, 50, 820, 460];

subplot(2, 1, 1);
bar([tau_sat_cmd(1), tau_sat_actual(1)], 'FaceColor', [0.4 0.6 0.9]);
set(gca, 'XTickLabel', {'Requested \tau_X', 'Achievable \tau_X'});
ylabel('Force (N)');
title(sprintf('Saturation Test  |  F_{max} = %.0f N/thruster  |  2 thrusters → max %.0f N surge', ...
    p.F_max, 2*p.F_max));
grid on;

subplot(2, 1, 2);
plot(t_sat, nu_sat(1,:), 'b-', 'LineWidth', 2);
hold on;
u_ss_sat_expected = (-10 + sqrt(100 + 4*18*tau_sat_actual(1))) / (2*18);
yline(u_ss_sat_expected, 'r--', 'LineWidth', 1.5, ...
      'Label', sprintf('u_{ss} ≈ %.2f m/s (max thrust)', u_ss_sat_expected));
hold off;
ylabel('u — surge (m/s)');
xlabel('Time (s)');
grid on;

saveas(fig4, fullfile(plots_dir, 'phase5_saturation.png'));
fprintf('Saved: plots/phase5_saturation.png\n\n');

% =========================================================================
%  SECTION 7: SAVE DATA
% =========================================================================

data_dir  = fullfile(script_dir, 'data');
save_file = fullfile(data_dir, 'phase5_simulation.mat');
save(save_file, 't_A', 'eta_A', 'nu_A', 't_B', 'eta_B', 'nu_B', ...
                't_C', 'eta_C', 'nu_C', 't_sat', 'nu_sat', 'p');
fprintf('Simulation data saved to: data/phase5_simulation.mat\n\n');

fprintf('==============================================\n');
fprintf('  Phase 5 simulation complete!\n');
fprintf('  Next: Phase 6 — PID depth/heading/surge control\n');
fprintf('==============================================\n');

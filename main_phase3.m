% =========================================================================
% main_phase3.m
% Phase 3 Entry Point — 6-DoF Full Dynamic Model
%
% PROJECT: 6-DoF Autonomous Underwater Vehicle Simulation Framework
% PHASE:   3 — Full Equations of Motion (no thrust)
%
% NEW IN PHASE 3:
%   dynamics.m now implements the full equations of motion:
%     M * nu_dot = tau - C(nu)*nu - D(nu)*nu - g(eta)
%   Velocity plots will show exponential deceleration (drag) and
%   restoring oscillations (buoyancy/gravity). tau = 0 (no thrust yet).
%
% HOW TO RUN:
%   Navigate to auv_project/, then: main_phase3
%
% OUTPUTS:
%   4 PNG files in plots/phase3_*.png
%   1 MAT file  in data/phase3_simulation.mat
% =========================================================================

clear; clc; close all;

fprintf('==============================================\n');
fprintf('  AUV Phase 3 — Full Dynamic Model\n');
fprintf('==============================================\n\n');

script_dir = fileparts(mfilename('fullpath'));
addpath(fullfile(script_dir, 'scripts'));
addpath(fullfile(script_dir, 'functions'));

init_params;

% =========================================================================
%  SECTION 2: INITIAL CONDITIONS
% =========================================================================

eta0 = [0;       % x     — North [m]
        0;       % y     — East  [m]
       -5;       % z     — Down  [m]  (5 m depth)
        0;       % phi   — roll  [rad]
        0.1;     % theta — pitch [rad]
        pi/6];   % psi   — yaw   [rad]

nu0 = [1.00;     % u — surge [m/s]
       0.05;     % v — sway  [m/s]
       0.00;     % w — heave [m/s]
       0.00;     % p — roll rate  [rad/s]
       0.00;     % q — pitch rate [rad/s]
       0.05];    % r — yaw rate   [rad/s]

state0 = [eta0; nu0];

% =========================================================================
%  SECTION 3: ode45 SIMULATION
% =========================================================================

t_span = [p.t_start, p.t_end];

opts = odeset('RelTol', 1e-6, ...
              'AbsTol', 1e-8, ...
              'MaxStep', p.dt);

fprintf('Running ode45 simulation (%.0f s)...\n', p.t_end);
tic;
[t_ode, state_ode] = ode45(@(t, s) auv_ode(t, s, p), t_span, state0, opts);
elapsed = toc;
fprintf('ode45 complete in %.3f s  |  steps: %d\n\n', elapsed, length(t_ode));

state_ode = state_ode';
eta_ode   = state_ode(1:6,  :);
nu_ode    = state_ode(7:12, :);

fprintf('Final State:\n');
fprintf('  Position [x, y, z]        = [%.3f, %.3f, %.3f] m\n', ...
    eta_ode(1,end), eta_ode(2,end), eta_ode(3,end));
fprintf('  Euler    [phi, theta, psi] = [%.4f, %.4f, %.4f] rad\n', ...
    eta_ode(4,end), eta_ode(5,end), eta_ode(6,end));
fprintf('  Speed    [u, v, w]         = [%.4f, %.4f, %.4f] m/s\n\n', ...
    nu_ode(1,end), nu_ode(2,end), nu_ode(3,end));

% =========================================================================
%  SECTION 4: PLOTS
% =========================================================================

plots_dir = fullfile(script_dir, 'plots');

% ----- Figure 1: Position vs Time ----------------------------------------

fig1 = figure(1);
fig1.Name = 'Phase 3 — Position vs Time';
fig1.Position = [50, 500, 820, 520];

labels_pos = {'x — North (m)', 'y — East (m)', 'z — Down (m)'};
for i = 1:3
    subplot(3, 1, i);
    plot(t_ode, eta_ode(i,:), 'b-', 'LineWidth', 2);
    ylabel(labels_pos{i});
    if i == 1
        title('AUV Position vs Time  —  Phase 3 (full dynamics, no thrust)');
    end
    grid on;
end
xlabel('Time (s)');
saveas(fig1, fullfile(plots_dir, 'phase3_position_vs_time.png'));
fprintf('Saved: plots/phase3_position_vs_time.png\n');

% ----- Figure 2: Euler Angles vs Time ------------------------------------

fig2 = figure(2);
fig2.Name = 'Phase 3 — Euler Angles vs Time';
fig2.Position = [50, 50, 820, 520];

labels_ang = {'\phi — Roll (deg)', '\theta — Pitch (deg)', '\psi — Yaw (deg)'};
for i = 1:3
    subplot(3, 1, i);
    plot(t_ode, rad2deg(eta_ode(3+i,:)), 'b-', 'LineWidth', 2);
    ylabel(labels_ang{i});
    if i == 1
        title('AUV Euler Angles vs Time  —  Phase 3');
    end
    grid on;
end
xlabel('Time (s)');
saveas(fig2, fullfile(plots_dir, 'phase3_euler_angles_vs_time.png'));
fprintf('Saved: plots/phase3_euler_angles_vs_time.png\n');

% ----- Figure 3: 3D Trajectory -------------------------------------------

fig3 = figure(3);
fig3.Name = 'Phase 3 — 3D Trajectory';
fig3.Position = [900, 400, 720, 580];

x_ode = eta_ode(1,:);
y_ode = eta_ode(2,:);
z_ode = eta_ode(3,:);
N_ode = length(t_ode);

plot3(x_ode, y_ode, z_ode, 'b-', 'LineWidth', 2.5);
hold on;
plot3(x_ode(1),   y_ode(1),   z_ode(1),   'go', 'MarkerSize', 12, ...
      'MarkerFaceColor', 'g', 'DisplayName', 'Start');
plot3(x_ode(end), y_ode(end), z_ode(end), 'rx', 'MarkerSize', 14, ...
      'LineWidth', 3, 'DisplayName', 'End');

arrow_step  = max(1, round(N_ode / 10));
arrow_scale = 0.5;
for k = 1 : arrow_step : N_ode
    R_k = rotation_matrix(eta_ode(4,k), eta_ode(5,k), eta_ode(6,k));
    fwd = R_k * [1; 0; 0];
    quiver3(x_ode(k), y_ode(k), z_ode(k), ...
            arrow_scale*fwd(1), arrow_scale*fwd(2), arrow_scale*fwd(3), ...
            'k', 'LineWidth', 1.0, 'MaxHeadSize', 0.6, 'HandleVisibility', 'off');
end
hold off;

xlabel('x — North (m)');
ylabel('y — East (m)');
zlabel('z — Down (m)');
title('AUV 3D Trajectory  —  Phase 3 (decelerating, no thrust)');
legend('Location', 'best');
grid on;
view(45, 30);
set(gca, 'ZDir', 'reverse');

saveas(fig3, fullfile(plots_dir, 'phase3_3D_trajectory.png'));
fprintf('Saved: plots/phase3_3D_trajectory.png\n');

% ----- Figure 4: Velocities vs Time --------------------------------------
%  Drag causes exponential decay; restoring forces drive pitch oscillation.

fig4 = figure(4);
fig4.Name = 'Phase 3 — Body-Frame Velocities';
fig4.Position = [900, 50, 820, 480];

subplot(2, 1, 1);
hold on;
names_lin = {'u (surge)', 'v (sway)', 'w (heave)'};
for i = 1:3
    plot(t_ode, nu_ode(i,:), 'LineWidth', 1.5, 'DisplayName', names_lin{i});
end
hold off;
ylabel('Linear Velocity (m/s)');
title('Body-Frame Velocities vs Time  —  Phase 3 (drag + restoring forces active)');
legend('Location', 'northeast');
grid on;

subplot(2, 1, 2);
hold on;
names_ang = {'p (roll rate)', 'q (pitch rate)', 'r (yaw rate)'};
for i = 1:3
    plot(t_ode, nu_ode(3+i,:), 'LineWidth', 1.5, 'DisplayName', names_ang{i});
end
hold off;
ylabel('Angular Velocity (rad/s)');
xlabel('Time (s)');
legend('Location', 'northeast');
grid on;

saveas(fig4, fullfile(plots_dir, 'phase3_velocities_vs_time.png'));
fprintf('Saved: plots/phase3_velocities_vs_time.png\n\n');

% =========================================================================
%  SECTION 5: SAVE DATA
% =========================================================================

data_dir  = fullfile(script_dir, 'data');
save_file = fullfile(data_dir, 'phase3_simulation.mat');
save(save_file, 't_ode', 'eta_ode', 'nu_ode', 'p');
fprintf('Simulation data saved to: data/phase3_simulation.mat\n\n');

fprintf('==============================================\n');
fprintf('  Phase 3 simulation complete!\n');
fprintf('  Next: Phase 4 — quadratic drag coefficients\n');
fprintf('==============================================\n');

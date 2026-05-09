% =========================================================================
% main_phase4.m
% Phase 4 Entry Point — Quadratic Drag & Free-Decay Validation
%
% PROJECT: 6-DoF Autonomous Underwater Vehicle Simulation Framework
% PHASE:   4 — Hydrodynamic Modeling
%
% NEW IN PHASE 4:
%   damping_matrix.m now adds quadratic terms:
%     D(nu)*nu = (Xv + X|v|v*|v|)*v per channel
%   Faster deceleration at high speeds vs Phase 3 linear-only model.
%   Free-decay test validates drag coefficients against analytical solution.
%
% HOW TO RUN:
%   Navigate to auv_project/, then: main_phase4
%
% OUTPUTS:
%   5 PNG files in plots/phase4_*.png
%   1 MAT file  in data/phase4_simulation.mat
% =========================================================================

clear; clc; close all;

fprintf('==============================================\n');
fprintf('  AUV Phase 4 — Quadratic Drag + Free Decay\n');
fprintf('==============================================\n\n');

script_dir = fileparts(mfilename('fullpath'));
addpath(fullfile(script_dir, 'scripts'));
addpath(fullfile(script_dir, 'functions'));

init_params;

% =========================================================================
%  SECTION 2: INITIAL CONDITIONS  (same as Phase 3 for direct comparison)
% =========================================================================

eta0 = [0;       % x     — North [m]
        0;       % y     — East  [m]
       -5;       % z     — Down  [m]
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

opts = odeset('RelTol', 1e-6, 'AbsTol', 1e-8, 'MaxStep', p.dt);

% =========================================================================
%  SECTION 3: ode45 SIMULATION — Phase 4 (linear + quadratic drag)
% =========================================================================

t_span = [p.t_start, p.t_end];

fprintf('Running Phase 4 simulation (%.0f s, linear+quadratic drag)...\n', p.t_end);
tic;
[t_ode, state_ode] = ode45(@(t, s) auv_ode(t, s, p), t_span, state0, opts);
elapsed = toc;
fprintf('ode45 complete in %.3f s  |  steps: %d\n\n', elapsed, length(t_ode));

state_ode = state_ode';
eta_ode   = state_ode(1:6,  :);
nu_ode    = state_ode(7:12, :);

fprintf('Final State (Phase 4):\n');
fprintf('  Position [x, y, z]        = [%.3f, %.3f, %.3f] m\n', ...
    eta_ode(1,end), eta_ode(2,end), eta_ode(3,end));
fprintf('  Euler    [phi, theta, psi] = [%.4f, %.4f, %.4f] rad\n', ...
    eta_ode(4,end), eta_ode(5,end), eta_ode(6,end));
fprintf('  Speed    [u, v, w]         = [%.4f, %.4f, %.4f] m/s\n\n', ...
    nu_ode(1,end), nu_ode(2,end), nu_ode(3,end));

% =========================================================================
%  SECTION 4: Phase 3 COMPARISON — reload linear-only data
% =========================================================================

phase3_file = fullfile(script_dir, 'data', 'phase3_simulation.mat');
if isfile(phase3_file)
    ph3 = load(phase3_file, 't_ode', 'nu_ode');
    t3  = ph3.t_ode;
    nu3 = ph3.nu_ode;
    has_phase3 = true;
    fprintf('Phase 3 data loaded for comparison.\n\n');
else
    has_phase3 = false;
    fprintf('Phase 3 data not found — skipping overlay on comparison plot.\n\n');
end

% =========================================================================
%  SECTION 5: FREE-DECAY TEST — surge only, validate against analytical
% =========================================================================

u0_fd  = 2.0;
eta0_fd = zeros(6, 1);
nu0_fd  = [u0_fd; 0; 0; 0; 0; 0];
t_fd_end = 20;

fprintf('Running free-decay test (u0=%.1f m/s, %.0f s)...\n', u0_fd, t_fd_end);
[t_fd, state_fd] = ode45(@(t, s) auv_ode(t, s, p), [0, t_fd_end], ...
                         [eta0_fd; nu0_fd], opts);
nu_fd = state_fd(:, 7:12)';   % 6 x N
fprintf('Free-decay complete  |  steps: %d\n\n', length(t_fd));

% Analytical solutions for surge free-decay
m_eff = p.mass - p.Xudot;        % effective surge inertia (45 kg)
a = -p.Xu  / m_eff;              % linear decay rate  (positive)
b = -p.Xuu / m_eff;              % quadratic coefficient (positive)

t_anl    = linspace(0, t_fd_end, 2000)';
u_linear = u0_fd * exp(-a * t_anl);
u_exact  = (a * u0_fd) ./ (a * exp(a * t_anl) + b * u0_fd * (exp(a * t_anl) - 1));

% =========================================================================
%  SECTION 6: PLOTS
% =========================================================================

plots_dir = fullfile(script_dir, 'plots');

% ----- Figure 1: Position vs Time ----------------------------------------

fig1 = figure(1);
fig1.Name = 'Phase 4 — Position vs Time';
fig1.Position = [50, 500, 820, 520];

labels_pos = {'x — North (m)', 'y — East (m)', 'z — Down (m)'};
for i = 1:3
    subplot(3, 1, i);
    plot(t_ode, eta_ode(i,:), 'b-', 'LineWidth', 2);
    ylabel(labels_pos{i});
    if i == 1
        title('AUV Position vs Time  —  Phase 4 (linear + quadratic drag)');
    end
    grid on;
end
xlabel('Time (s)');
saveas(fig1, fullfile(plots_dir, 'phase4_position_vs_time.png'));
fprintf('Saved: plots/phase4_position_vs_time.png\n');

% ----- Figure 2: Euler Angles vs Time ------------------------------------

fig2 = figure(2);
fig2.Name = 'Phase 4 — Euler Angles vs Time';
fig2.Position = [50, 50, 820, 520];

labels_ang = {'\phi — Roll (deg)', '\theta — Pitch (deg)', '\psi — Yaw (deg)'};
for i = 1:3
    subplot(3, 1, i);
    plot(t_ode, rad2deg(eta_ode(3+i,:)), 'b-', 'LineWidth', 2);
    ylabel(labels_ang{i});
    if i == 1
        title('AUV Euler Angles vs Time  —  Phase 4');
    end
    grid on;
end
xlabel('Time (s)');
saveas(fig2, fullfile(plots_dir, 'phase4_euler_angles_vs_time.png'));
fprintf('Saved: plots/phase4_euler_angles_vs_time.png\n');

% ----- Figure 3: 3D Trajectory -------------------------------------------

fig3 = figure(3);
fig3.Name = 'Phase 4 — 3D Trajectory';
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
arrow_scale = 0.3;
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
title('AUV 3D Trajectory  —  Phase 4');
legend('Location', 'best');
grid on;
view(45, 30);
set(gca, 'ZDir', 'reverse');

saveas(fig3, fullfile(plots_dir, 'phase4_3D_trajectory.png'));
fprintf('Saved: plots/phase4_3D_trajectory.png\n');

% ----- Figure 4: Velocities comparison — Phase 3 vs Phase 4 -------------

fig4 = figure(4);
fig4.Name = 'Phase 4 — Velocity Comparison vs Phase 3';
fig4.Position = [900, 50, 820, 480];

subplot(2, 1, 1);
hold on;
plot(t_ode, nu_ode(1,:), 'b-',  'LineWidth', 2,   'DisplayName', 'Phase 4 u (lin+quad)');
if has_phase3
    plot(t3,   nu3(1,:),  'r--', 'LineWidth', 1.5, 'DisplayName', 'Phase 3 u (lin only)');
end
hold off;
ylabel('Surge u (m/s)');
title('Surge Velocity — Phase 3 (linear) vs Phase 4 (linear+quadratic)');
legend('Location', 'northeast');
grid on;

subplot(2, 1, 2);
hold on;
names_lin = {'u (surge)', 'v (sway)', 'w (heave)'};
for i = 1:3
    plot(t_ode, nu_ode(i,:), 'LineWidth', 1.5, 'DisplayName', names_lin{i});
end
hold off;
ylabel('Linear Velocity (m/s)');
xlabel('Time (s)');
legend('Location', 'northeast');
grid on;

saveas(fig4, fullfile(plots_dir, 'phase4_velocities_comparison.png'));
fprintf('Saved: plots/phase4_velocities_comparison.png\n');

% ----- Figure 5: Free-decay test -----------------------------------------

fig5 = figure(5);
fig5.Name = 'Phase 4 — Surge Free-Decay Test';
fig5.Position = [50, 200, 820, 480];

plot(t_fd,   nu_fd(1,:)',  'b-',  'LineWidth', 2.5, 'DisplayName', 'Phase 4 sim');
hold on;
plot(t_anl,  u_exact,      'r--', 'LineWidth', 2,   'DisplayName', 'Analytical: lin+quad (Bernoulli)');
plot(t_anl,  u_linear,     'k:',  'LineWidth', 1.5, 'DisplayName', 'Analytical: linear only');
hold off;

xlabel('Time (s)');
ylabel('Surge velocity u (m/s)');
title(sprintf('Surge Free-Decay  —  u_0 = %.1f m/s  |  m_{eff} = %.0f kg', u0_fd, m_eff));
legend('Location', 'northeast');
grid on;

% Annotate time constants
yline(u0_fd / exp(1), 'Color', [0.5 0.5 0.5], 'LineStyle', '-.', ...
      'Label', 'u_0/e  (linear \tau)', 'HandleVisibility', 'off');

saveas(fig5, fullfile(plots_dir, 'phase4_free_decay.png'));
fprintf('Saved: plots/phase4_free_decay.png\n\n');

% =========================================================================
%  SECTION 7: SAVE DATA
% =========================================================================

data_dir  = fullfile(script_dir, 'data');
save_file = fullfile(data_dir, 'phase4_simulation.mat');
save(save_file, 't_ode', 'eta_ode', 'nu_ode', 't_fd', 'nu_fd', 'p');
fprintf('Simulation data saved to: data/phase4_simulation.mat\n\n');

fprintf('==============================================\n');
fprintf('  Phase 4 simulation complete!\n');
fprintf('  Next: Phase 5 — thruster model\n');
fprintf('==============================================\n');

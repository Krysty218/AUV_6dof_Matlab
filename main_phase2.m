% =========================================================================
% main_phase2.m
% Phase 2 Entry Point — 6-DoF Kinematic Model (ode45 + Simulink)
%
% PROJECT: 6-DoF Autonomous Underwater Vehicle Simulation Framework
% PHASE:   2 — Rigid Body Kinematics (formalised)
%
% WHAT IS NEW IN PHASE 2 vs PHASE 1:
%   Phase 1 used simple forward-Euler integration (1st-order, fixed step).
%   Phase 2 introduces:
%     1. ode45  — adaptive Runge-Kutta 4(5) solver (higher accuracy)
%     2. Simulink kinematic model (auv_kinematics.slx)
%     3. Cross-validation: compare ode45 MATLAB vs Simulink outputs
%     4. Side-by-side visualisation of both results
%
% HOW TO RUN:
%   1. Open MATLAB, navigate to auv_project/ folder
%   2. Run: main_phase2
%
%   To also run the Simulink model and compare results:
%     run scripts/build_auv_kinematics_model.m  (once, to create the .slx)
%     run scripts/run_simulink_comparison.m
%
% EXPECTED OUTPUTS:
%   - 5 figure windows
%   - 5 PNG files saved to plots/
%   - 1 .mat file saved to data/
% =========================================================================

% =========================================================================
%  SECTION 1: SETUP
% =========================================================================

clear; clc; close all;

fprintf('==============================================\n');
fprintf('  AUV Phase 2 — Kinematic Model (ode45)\n');
fprintf('==============================================\n\n');

script_dir = fileparts(mfilename('fullpath'));
addpath(fullfile(script_dir, 'scripts'));
addpath(fullfile(script_dir, 'functions'));

init_params;   % loads parameter struct 'p'

% =========================================================================
%  SECTION 2: INITIAL CONDITIONS
%  (same as Phase 1 for direct comparison)
% =========================================================================

eta0 = [0;       % x     — North position [m]
        0;       % y     — East  position [m]
       -5;       % z     — Down  position [m]  (depth 5m)
        0;       % phi   — roll  [rad]
        0.1;     % theta — pitch [rad]  (~5.7 deg nose-up)
        pi/6];   % psi   — yaw   [rad]  (30 deg heading)

nu0 = [1.00;     % u — surge [m/s]
       0.05;     % v — sway  [m/s]  (slight drift)
       0.00;     % w — heave [m/s]
       0.00;     % p — roll rate  [rad/s]
       0.00;     % q — pitch rate [rad/s]
       0.05];    % r — yaw rate   [rad/s]  (slow turn)

state0 = [eta0; nu0];   % 12x1 combined initial state for ode45

% =========================================================================
%  SECTION 3: ode45 SIMULATION
%
%  ode45 requires a function of the form: f(t, state) → state_dot
%  We pass the parameter struct 'p' via an anonymous function closure.
%
%  ODE solver options:
%    RelTol  — relative tolerance (default 1e-3; we tighten to 1e-6)
%    AbsTol  — absolute tolerance (default 1e-6)
%    MaxStep — maximum step size (we cap at dt=0.01 s so output is dense
%              and comparable to Phase 1 Euler results)
%
%  The output t_ode is a variable-length column vector of time points
%  chosen by the adaptive solver. state_ode is (N x 12).
%  We transpose to get (12 x N) and then split into eta and nu histories.
% =========================================================================

t_span = [p.t_start, p.t_end];

opts = odeset('RelTol', 1e-6, ...
              'AbsTol', 1e-8, ...
              'MaxStep', p.dt);   % cap step for dense output

fprintf('Running ode45 simulation (%.0f s)...\n', p.t_end);
tic;
[t_ode, state_ode] = ode45(@(t, s) auv_ode(t, s, p), t_span, state0, opts);
elapsed = toc;
fprintf('ode45 complete in %.3f s. Steps taken: %d\n\n', elapsed, length(t_ode));

% Transpose: ode45 returns (N x 12), we want (12 x N) column-per-timestep
state_ode = state_ode';

eta_ode = state_ode(1:6,  :);   % 6 x N — pose history
nu_ode  = state_ode(7:12, :);   % 6 x N — velocity history

% Report final state
fprintf('Final State (ode45):\n');
fprintf('  Position [x, y, z]        = [%.3f, %.3f, %.3f] m\n', ...
    eta_ode(1,end), eta_ode(2,end), eta_ode(3,end));
fprintf('  Euler    [phi, theta, psi] = [%.4f, %.4f, %.4f] rad\n', ...
    eta_ode(4,end), eta_ode(5,end), eta_ode(6,end));
fprintf('  Final yaw (expected ~%.4f rad = pi/6 + r0*t_end): %.4f rad\n\n', ...
    pi/6 + nu0(6)*p.t_end, eta_ode(6,end));

% =========================================================================
%  SECTION 4: PHASE 1 EULER INTEGRATION (for comparison)
%
%  Re-run the Phase 1 Euler integrator so we can overlay both solutions
%  on the same plots and see the accuracy difference.
% =========================================================================

t_euler = p.t_start : p.dt : p.t_end;
N_euler = length(t_euler);

eta_euler = zeros(6, N_euler);
nu_euler  = zeros(6, N_euler);
eta_euler(:,1) = eta0;
nu_euler(:,1)  = nu0;

for k = 1 : N_euler - 1
    eta_euler(:, k+1) = eta_euler(:,k) + p.dt * kinematics(eta_euler(:,k), nu_euler(:,k));
    nu_euler(:,  k+1) = nu_euler(:,k)  + p.dt * dynamics(t_euler(k), eta_euler(:,k), nu_euler(:,k), p);
end

% =========================================================================
%  SECTION 5: PLOTS
% =========================================================================

plots_dir = fullfile(script_dir, 'plots');

% ----- Figure 1: Position vs Time (ode45) --------------------------------

fig1 = figure(1);
fig1.Name = 'Phase 2 — Position vs Time (ode45)';
fig1.Position = [50, 500, 820, 520];

labels_pos = {'x — North (m)', 'y — East (m)', 'z — Down (m)'};
for i = 1:3
    subplot(3,1,i);
    plot(t_ode, eta_ode(i,:), 'b-', 'LineWidth', 2, 'DisplayName', 'ode45');
    hold on;
    plot(t_euler, eta_euler(i,:), 'r--', 'LineWidth', 1.2, 'DisplayName', 'Euler (Phase 1)');
    hold off;
    ylabel(labels_pos{i});
    if i == 1
        title('AUV Position vs Time  —  Phase 2 (ode45 vs Euler comparison)');
        legend('Location', 'northwest');
    end
    grid on;
end
xlabel('Time (s)');
saveas(fig1, fullfile(plots_dir, 'phase2_position_vs_time.png'));
fprintf('Saved: plots/phase2_position_vs_time.png\n');

% ----- Figure 2: Euler Angles vs Time (ode45) ----------------------------

fig2 = figure(2);
fig2.Name = 'Phase 2 — Euler Angles vs Time';
fig2.Position = [50, 50, 820, 520];

labels_ang = {'\phi — Roll (deg)', '\theta — Pitch (deg)', '\psi — Yaw (deg)'};
for i = 1:3
    subplot(3,1,i);
    plot(t_ode,   rad2deg(eta_ode(3+i,:)),   'b-',  'LineWidth', 2,   'DisplayName', 'ode45');
    hold on;
    plot(t_euler, rad2deg(eta_euler(3+i,:)), 'r--', 'LineWidth', 1.2, 'DisplayName', 'Euler');
    hold off;
    ylabel(labels_ang{i});
    if i == 1
        title('AUV Euler Angles vs Time  —  Phase 2');
        legend('Location', 'northwest');
    end
    grid on;
end
xlabel('Time (s)');
saveas(fig2, fullfile(plots_dir, 'phase2_euler_angles_vs_time.png'));
fprintf('Saved: plots/phase2_euler_angles_vs_time.png\n');

% ----- Figure 3: 3D Trajectory -------------------------------------------

fig3 = figure(3);
fig3.Name = 'Phase 2 — 3D Trajectory';
fig3.Position = [900, 400, 720, 580];

x_ode = eta_ode(1,:);   y_ode = eta_ode(2,:);   z_ode = eta_ode(3,:);

plot3(x_ode, y_ode, z_ode, 'b-', 'LineWidth', 2.5, 'DisplayName', 'ode45');
hold on;
plot3(eta_euler(1,:), eta_euler(2,:), eta_euler(3,:), 'r--', 'LineWidth', 1.2, 'DisplayName', 'Euler');
plot3(x_ode(1),   y_ode(1),   z_ode(1),   'go', 'MarkerSize', 12, 'MarkerFaceColor', 'g', 'DisplayName', 'Start');
plot3(x_ode(end), y_ode(end), z_ode(end), 'rx', 'MarkerSize', 14, 'LineWidth', 3,           'DisplayName', 'End');

% Heading arrows (body x-axis direction at sampled time steps)
N_ode = length(t_ode);
arrow_step = max(1, round(N_ode / 10));
arrow_scale = 1.5;
for k = 1 : arrow_step : N_ode
    R_k = rotation_matrix(eta_ode(4,k), eta_ode(5,k), eta_ode(6,k));
    fwd = R_k * [1; 0; 0];
    quiver3(x_ode(k), y_ode(k), z_ode(k), ...
            arrow_scale*fwd(1), arrow_scale*fwd(2), arrow_scale*fwd(3), ...
            'k', 'LineWidth', 1.2, 'MaxHeadSize', 0.6, 'HandleVisibility', 'off');
end
hold off;

xlabel('x — North (m)');
ylabel('y — East (m)');
zlabel('z — Down (m)');
title('AUV 3D Trajectory  —  Phase 2 (ode45 vs Euler)');
legend('Location', 'best');
grid on;
view(45, 30);
set(gca, 'ZDir', 'reverse');   % depth increases downward on screen

saveas(fig3, fullfile(plots_dir, 'phase2_3D_trajectory.png'));
fprintf('Saved: plots/phase2_3D_trajectory.png\n');

% ----- Figure 4: Velocities vs Time (ode45) ------------------------------
%  Still flat lines — dynamics.m still returns zeros.
%  This is expected in Phase 2 (forces added in Phase 3).

fig4 = figure(4);
fig4.Name = 'Phase 2 — Body-Frame Velocities';
fig4.Position = [900, 50, 820, 400];

subplot(2,1,1);
hold on;
names_lin = {'u (surge)', 'v (sway)', 'w (heave)'};
for i = 1:3
    plot(t_ode, nu_ode(i,:), 'LineWidth', 1.5, 'DisplayName', names_lin{i});
end
hold off;
ylabel('Linear Velocity (m/s)');
title('Body-Frame Velocities vs Time  (Phase 2 — flat = no forces yet)');
legend('Location', 'east');
grid on;

subplot(2,1,2);
hold on;
names_ang2 = {'p (roll rate)', 'q (pitch rate)', 'r (yaw rate)'};
for i = 1:3
    plot(t_ode, nu_ode(3+i,:), 'LineWidth', 1.5, 'DisplayName', names_ang2{i});
end
hold off;
ylabel('Angular Velocity (rad/s)');
xlabel('Time (s)');
legend('Location', 'east');
grid on;

saveas(fig4, fullfile(plots_dir, 'phase2_velocities_vs_time.png'));
fprintf('Saved: plots/phase2_velocities_vs_time.png\n');

% ----- Figure 5: Integration Error (ode45 vs Euler) ----------------------
%
%  Compare the two solutions at matching time points to quantify the
%  Euler integration error. Since ode45 is significantly more accurate
%  (local error O(h^5) vs O(h^2)), we treat ode45 as the "true" solution.
%
%  We interpolate the ode45 result onto the uniform Euler time grid
%  for a fair point-by-point comparison.

fig5 = figure(5);
fig5.Name = 'Phase 2 — Integration Error: ode45 vs Euler';
fig5.Position = [50, 280, 820, 380];

% Interpolate ode45 onto the Euler time grid
eta_ode_interp = interp1(t_ode, eta_ode', t_euler)';   % 6 x N_euler

% Compute position error (Euclidean norm in 3D)
pos_error = sqrt(sum((eta_ode_interp(1:3,:) - eta_euler(1:3,:)).^2, 1));   % 1 x N_euler

subplot(1,2,1);
plot(t_euler, pos_error * 1000, 'r-', 'LineWidth', 1.5);
xlabel('Time (s)');
ylabel('Position Error (mm)');
title('3D Position Error: |ode45 - Euler|');
grid on;

% Yaw angle difference (most sensitive to integration accuracy)
yaw_error_deg = abs(rad2deg(eta_ode_interp(6,:) - eta_euler(6,:)));

subplot(1,2,2);
plot(t_euler, yaw_error_deg, 'b-', 'LineWidth', 1.5);
xlabel('Time (s)');
ylabel('Yaw Angle Error (deg)');
title('Yaw Angle Error: |ode45 - Euler|');
grid on;

sgtitle('Integration Accuracy Comparison  —  Phase 2');

saveas(fig5, fullfile(plots_dir, 'phase2_integration_error.png'));
fprintf('Saved: plots/phase2_integration_error.png\n\n');

% Print RMS errors
rms_pos = sqrt(mean(pos_error.^2)) * 1000;
rms_yaw = sqrt(mean(yaw_error_deg.^2));
fprintf('Integration Accuracy (ode45 vs Euler, dt=%.3f s):\n', p.dt);
fprintf('  RMS position error : %.4f mm\n', rms_pos);
fprintf('  RMS yaw error      : %.6f deg\n\n', rms_yaw);

% =========================================================================
%  SECTION 6: SAVE DATA
% =========================================================================

data_dir  = fullfile(script_dir, 'data');
save_file = fullfile(data_dir, 'phase2_simulation.mat');
save(save_file, 't_ode', 'eta_ode', 'nu_ode', 't_euler', 'eta_euler', 'nu_euler', 'p');
fprintf('Simulation data saved to: data/phase2_simulation.mat\n\n');

% =========================================================================
%  SECTION 7: KINEMATIC EQUATIONS SUMMARY
%
%  The complete kinematic model implemented in Phase 2:
%
%  State vectors:
%    eta = [x; y; z; phi; theta; psi]   (6x1, inertial NED frame)
%    nu  = [u; v; w; p; q; r]           (6x1, body frame)
%
%  Kinematic equation:
%    eta_dot = J(eta) * nu
%
%  Jacobian (6x6 block diagonal):
%    J(eta) = | R(phi,theta,psi)   0_{3x3}       |
%             | 0_{3x3}            T(phi,theta)   |
%
%  Rotation matrix R (body → inertial, ZYX Euler):
%    R = Rz(psi) * Ry(theta) * Rx(phi)   [SO(3), R*R'=I, det(R)=1]
%
%  Euler rate transform T:
%    T = [1,  sin(phi)*tan(theta),  cos(phi)*tan(theta) ]
%        [0,  cos(phi),            -sin(phi)             ]
%        [0,  sin(phi)/cos(theta),  cos(phi)/cos(theta)  ]
%    (undefined at theta = ±90 deg — gimbal lock)
%
%  NEXT: Run build_auv_kinematics_model.m to create the Simulink model,
%  then run_simulink_comparison.m to verify MATLAB and Simulink match.
% =========================================================================

fprintf('==============================================\n');
fprintf('  Phase 2 MATLAB simulation complete!\n');
fprintf('\n  Next steps:\n');
fprintf('  1. Check the 5 figure windows\n');
fprintf('  2. Run: scripts/build_auv_kinematics_model.m\n');
fprintf('     (creates simulink_models/auv_kinematics.slx)\n');
fprintf('  3. Run: scripts/run_simulink_comparison.m\n');
fprintf('     (validates MATLAB == Simulink)\n');
fprintf('  4. Confirm ready for Phase 3\n');
fprintf('==============================================\n');

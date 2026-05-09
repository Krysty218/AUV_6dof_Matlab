% =========================================================================
% main.m
% Phase 1 Entry Point — AUV Kinematic Simulation
%
% PROJECT: 6-DoF Autonomous Underwater Vehicle Simulation Framework
% PHASE:   1 — Project Structure and Basics
%
% PURPOSE:
%   This script ties together all Phase 1 components:
%     1. Load AUV parameters (init_params.m)
%     2. Define initial conditions
%     3. Run a pure kinematic simulation using Euler integration
%     4. Plot position, orientation, 3D trajectory, and velocities
%     5. Save simulation data
%
% HOW TO RUN:
%   1. Open MATLAB
%   2. Navigate to the auv_project/ folder in the Current Folder browser
%      (or use: cd('path/to/auv_project'))
%   3. Run this script: type 'main' in the Command Window, or press F5
%
% EXPECTED OUTPUTS:
%   - 4 figure windows
%   - 4 PNG files saved to plots/
%   - 1 .mat file saved to data/
%   - Console confirmation messages
%
% COORDINATE CONVENTIONS:
%   Inertial frame (NED):
%     x = North  (positive forward/North)
%     y = East   (positive right/East)
%     z = Down   (positive downward — so depth 5m = z = +5)
%
%   Body frame:
%     x = surge (forward along hull)
%     y = sway  (starboard/right)
%     z = heave (downward through hull)
%
% STATE VECTORS:
%   eta = [x; y; z; phi; theta; psi]  — pose in inertial frame
%   nu  = [u; v; w; p; q; r]          — velocity in body frame
% =========================================================================

% =========================================================================
%  SECTION 1: SETUP
% =========================================================================

clear;        % clear all workspace variables
clc;          % clear command window
close all;    % close all figure windows

fprintf('==============================================\n');
fprintf('  AUV Phase 1 Simulation — Kinematics\n');
fprintf('==============================================\n\n');

% Add function and script directories to MATLAB path.
% We use mfilename('fullpath') so this works regardless of what folder
% MATLAB's Current Directory is set to.
script_dir = fileparts(mfilename('fullpath'));
addpath(fullfile(script_dir, 'scripts'));
addpath(fullfile(script_dir, 'functions'));

% Load all AUV parameters into struct 'p'
init_params;

% =========================================================================
%  SECTION 2: INITIAL CONDITIONS
%
%  These values were chosen to produce a visually interesting 3D trajectory
%  that exercises all six degrees of freedom.
%
%  eta0: Starting pose in the NED inertial frame
%    x=0, y=0       — start at the origin (North=0, East=0)
%    z=-5           — starting at depth 5 m (z positive-down in NED,
%                     so z=-5 means 5 m above the datum — or think of it
%                     as 5 m depth with the convention that the datum is
%                     at the surface and z is positive downward)
%    phi=0          — level (no roll)
%    theta=0.1 rad  — slight nose-up pitch (~5.7 degrees)
%    psi=pi/6 rad   — initial heading 30 degrees (NNE direction)
%
%  nu0: Starting velocity in the body frame
%    u=1.0 m/s      — moving forward at 1 m/s (surge)
%    v=0.05 m/s     — slight starboard drift (sway)
%    w=0            — no vertical thruster activity (heave)
%    p=0, q=0       — no roll or pitch rate
%    r=0.05 rad/s   — slow clockwise yaw rate → AUV turns gradually
%                     (r=0.05 rad/s means ~2.86 deg/s, full circle in ~126 s)
% =========================================================================

x0     = 0;        % m   — initial North position
y0     = 0;        % m   — initial East position
z0     = -5;       % m   — initial depth (negative = upward from datum in NED sign)
phi0   = 0;        % rad — initial roll   (level)
theta0 = 0.1;      % rad — initial pitch  (~5.7 degrees nose up)
psi0   = pi / 6;   % rad — initial yaw    (30 degrees from North)

eta0 = [x0; y0; z0; phi0; theta0; psi0];   % 6x1 initial pose

u0 = 1.0;    % m/s   — surge velocity (forward)
v0 = 0.05;   % m/s   — sway velocity  (slight starboard drift)
w0 = 0.0;    % m/s   — heave velocity (no vertical motion)
p0 = 0.0;    % rad/s — roll rate
q0 = 0.0;    % rad/s — pitch rate
r0 = 0.05;   % rad/s — yaw rate (slow turn)

nu0 = [u0; v0; w0; p0; q0; r0];   % 6x1 initial body-frame velocity

fprintf('Initial Conditions:\n');
fprintf('  Position  [x, y, z]         = [%.2f, %.2f, %.2f] m\n', x0, y0, z0);
fprintf('  Euler     [phi, theta, psi]  = [%.3f, %.3f, %.3f] rad\n', phi0, theta0, psi0);
fprintf('  Lin. vel  [u, v, w]          = [%.2f, %.2f, %.2f] m/s\n', u0, v0, w0);
fprintf('  Ang. vel  [p, q, r]          = [%.3f, %.3f, %.3f] rad/s\n\n', p0, q0, r0);

% =========================================================================
%  SECTION 3: EULER INTEGRATION LOOP
%
%  Method: Explicit (Forward) Euler
%    eta(k+1) = eta(k) + dt * eta_dot(k)
%    nu(k+1)  = nu(k)  + dt * nu_dot(k)
%
%  Why Euler (not ode45) in Phase 1:
%    - dynamics.m returns zero acceleration → nu is constant
%    - ode45 adds no benefit for constant-velocity motion
%    - Euler integration is transparent and easy to follow
%    - Phase 3 will switch to ode45 when forces are added
%
%  Pre-allocation: we size the history arrays BEFORE the loop.
%  This is critical for performance — growing arrays inside a loop
%  causes MATLAB to repeatedly copy memory and can be 100x slower.
% =========================================================================

t_vec = p.t_start : p.dt : p.t_end;   % time vector [s]
N     = length(t_vec);                  % number of time steps

% Pre-allocate history arrays (6 rows = 6 DoF, N columns = N time steps)
eta_history = zeros(6, N);
nu_history  = zeros(6, N);

% Store initial conditions in first column
eta_history(:, 1) = eta0;
nu_history(:, 1)  = nu0;

fprintf('Running simulation: %.0f seconds at %.0f Hz (%d steps)...\n', ...
    p.t_end, 1/p.dt, N);

% Main integration loop
for k = 1 : N - 1

    eta_k = eta_history(:, k);   % current pose
    nu_k  = nu_history(:, k);    % current velocity

    % Compute kinematic derivative: eta_dot = J(eta) * nu
    eta_dot_k = kinematics(eta_k, nu_k);

    % Compute dynamic derivative: nu_dot (zeros in Phase 1)
    nu_dot_k = dynamics(t_vec(k), eta_k, nu_k, p);

    % Euler integration step
    eta_history(:, k+1) = eta_k + p.dt * eta_dot_k;
    nu_history(:, k+1)  = nu_k  + p.dt * nu_dot_k;

end

fprintf('Simulation complete.\n\n');

% Report final state
fprintf('Final State:\n');
fprintf('  Position  [x, y, z]         = [%.2f, %.2f, %.2f] m\n', ...
    eta_history(1,end), eta_history(2,end), eta_history(3,end));
fprintf('  Euler     [phi, theta, psi]  = [%.3f, %.3f, %.3f] rad\n\n', ...
    eta_history(4,end), eta_history(5,end), eta_history(6,end));

% =========================================================================
%  SECTION 4: PLOTS
%
%  We generate 4 figures:
%    Figure 1 — Position (x, y, z) vs time
%    Figure 2 — Euler angles (phi, theta, psi) vs time
%    Figure 3 — 3D trajectory
%    Figure 4 — Body-frame velocities vs time
%
%  All figures are saved as PNG files in the plots/ directory.
%  Note: angles are DISPLAYED in degrees for readability, but all
%  internal computations use radians.
% =========================================================================

plots_dir = fullfile(script_dir, 'plots');

% ----- Figure 1: Position vs Time ----------------------------------------

fig1 = figure(1);
fig1.Name = 'Position vs Time';
fig1.Position = [100, 500, 800, 500];

subplot(3, 1, 1);
plot(t_vec, eta_history(1, :), 'b-', 'LineWidth', 1.5);
ylabel('x — North (m)');
title('AUV Position vs Time  (Phase 1: Kinematic Simulation)');
grid on;

subplot(3, 1, 2);
plot(t_vec, eta_history(2, :), 'r-', 'LineWidth', 1.5);
ylabel('y — East (m)');
grid on;

subplot(3, 1, 3);
plot(t_vec, eta_history(3, :), 'k-', 'LineWidth', 1.5);
ylabel('z — Down (m)');
xlabel('Time (s)');
grid on;

saveas(fig1, fullfile(plots_dir, 'position_vs_time.png'));
fprintf('Saved: plots/position_vs_time.png\n');

% ----- Figure 2: Euler Angles vs Time ------------------------------------

fig2 = figure(2);
fig2.Name = 'Euler Angles vs Time';
fig2.Position = [100, 100, 800, 500];

subplot(3, 1, 1);
plot(t_vec, rad2deg(eta_history(4, :)), 'b-', 'LineWidth', 1.5);
ylabel('\phi — Roll (deg)');
title('AUV Euler Angles vs Time  (Phase 1)');
grid on;

subplot(3, 1, 2);
plot(t_vec, rad2deg(eta_history(5, :)), 'r-', 'LineWidth', 1.5);
ylabel('\theta — Pitch (deg)');
grid on;

subplot(3, 1, 3);
plot(t_vec, rad2deg(eta_history(6, :)), 'k-', 'LineWidth', 1.5);
ylabel('\psi — Yaw (deg)');
xlabel('Time (s)');
grid on;

saveas(fig2, fullfile(plots_dir, 'euler_angles_vs_time.png'));
fprintf('Saved: plots/euler_angles_vs_time.png\n');

% ----- Figure 3: 3D Trajectory -------------------------------------------

fig3 = figure(3);
fig3.Name = '3D Trajectory';
fig3.Position = [950, 300, 700, 550];

% Extract position history
x_hist = eta_history(1, :);
y_hist = eta_history(2, :);
z_hist = eta_history(3, :);

% Plot trajectory line
plot3(x_hist, y_hist, z_hist, 'b-', 'LineWidth', 2);
hold on;

% Mark start and end points
plot3(x_hist(1),   y_hist(1),   z_hist(1),   'go', 'MarkerSize', 12, ...
    'MarkerFaceColor', 'g', 'DisplayName', 'Start');
plot3(x_hist(end), y_hist(end), z_hist(end), 'rx', 'MarkerSize', 12, ...
    'LineWidth', 3, 'DisplayName', 'End');

% Add heading arrows at evenly spaced intervals using quiver3
% The arrow direction is the body x-axis (surge direction) in inertial frame
arrow_step = round(N / 12);   % show ~12 arrows along the trajectory
arrow_scale = 1.5;             % arrow length in metres

for k = 1 : arrow_step : N
    phi_k   = eta_history(4, k);
    theta_k = eta_history(5, k);
    psi_k   = eta_history(6, k);
    R_k     = rotation_matrix(phi_k, theta_k, psi_k);
    forward = R_k * [1; 0; 0];   % body x-axis in inertial frame
    quiver3(x_hist(k), y_hist(k), z_hist(k), ...
            arrow_scale * forward(1), arrow_scale * forward(2), arrow_scale * forward(3), ...
            'k', 'LineWidth', 1.2, 'MaxHeadSize', 0.5);
end

hold off;

xlabel('x — North (m)');
ylabel('y — East (m)');
zlabel('z — Down (m)');
title('AUV 3D Trajectory  (Phase 1: Kinematic Simulation)');
legend('Trajectory', 'Start', 'End', 'Location', 'best');
grid on;
view(45, 30);

% Flip z-axis so that depth increases downward (physically intuitive)
% In NED convention, positive z is down — this makes deeper = lower on screen
set(gca, 'ZDir', 'reverse');

saveas(fig3, fullfile(plots_dir, '3D_trajectory.png'));
fprintf('Saved: plots/3D_trajectory.png\n');

% ----- Figure 4: Body-Frame Velocities vs Time ---------------------------
%
%  NOTE: In Phase 1, all velocity plots will be FLAT LINES. This is
%  EXPECTED BEHAVIOUR — dynamics.m returns zero acceleration, so nu
%  stays constant. This confirms the dynamics placeholder is working.

fig4 = figure(4);
fig4.Name = 'Body-Frame Velocities vs Time';
fig4.Position = [950, 700, 800, 400];

subplot(2, 1, 1);
plot(t_vec, nu_history(1, :), 'b-',  'LineWidth', 1.5, 'DisplayName', 'u (surge)');
hold on;
plot(t_vec, nu_history(2, :), 'r-',  'LineWidth', 1.5, 'DisplayName', 'v (sway)');
plot(t_vec, nu_history(3, :), 'k-',  'LineWidth', 1.5, 'DisplayName', 'w (heave)');
hold off;
ylabel('Linear Velocity (m/s)');
title('Body-Frame Velocities vs Time  (Phase 1: flat = constant vel, no forces)');
legend('Location', 'east');
grid on;

subplot(2, 1, 2);
plot(t_vec, nu_history(4, :), 'b-',  'LineWidth', 1.5, 'DisplayName', 'p (roll rate)');
hold on;
plot(t_vec, nu_history(5, :), 'r-',  'LineWidth', 1.5, 'DisplayName', 'q (pitch rate)');
plot(t_vec, nu_history(6, :), 'k-',  'LineWidth', 1.5, 'DisplayName', 'r (yaw rate)');
hold off;
ylabel('Angular Velocity (rad/s)');
xlabel('Time (s)');
legend('Location', 'east');
grid on;

saveas(fig4, fullfile(plots_dir, 'velocities_vs_time.png'));
fprintf('Saved: plots/velocities_vs_time.png\n\n');

% =========================================================================
%  SECTION 5: SAVE SIMULATION DATA
% =========================================================================

data_dir  = fullfile(script_dir, 'data');
save_file = fullfile(data_dir, 'phase1_simulation.mat');
save(save_file, 't_vec', 'eta_history', 'nu_history', 'p');
fprintf('Simulation data saved to: data/phase1_simulation.mat\n\n');

% =========================================================================
%  SECTION 6: VALIDATION SUMMARY
%
%  Run these checks in the MATLAB Command Window to verify correctness:
%
%  Test 1: Rotation matrix identity at zero angles
%    R = rotation_matrix(0,0,0);
%    assert(norm(R - eye(3)) < 1e-10)
%
%  Test 2: Rotation matrix orthogonality
%    R = rotation_matrix(0.3, 0.1, 1.2);
%    assert(norm(R*R' - eye(3)) < 1e-10)
%    assert(abs(det(R) - 1) < 1e-10)
%
%  Test 3: Euler transform at zero angles = identity
%    T = euler_transform(0, 0);
%    assert(norm(T - eye(3)) < 1e-10)
%
%  Test 4: Pure surge pointing North → x_dot = 1
%    ed = kinematics([0;0;0;0;0;0], [1;0;0;0;0;0]);
%    assert(norm(ed - [1;0;0;0;0;0]) < 1e-10)
%
%  Test 5: Pure surge pointing East → y_dot = 1
%    ed = kinematics([0;0;0;0;0;pi/2], [1;0;0;0;0;0]);
%    assert(abs(ed(2) - 1) < 1e-10)
% =========================================================================

fprintf('==============================================\n');
fprintf('  Phase 1 Complete!\n');
fprintf('\n  Files created:\n');
fprintf('    auv_project/main.m\n');
fprintf('    auv_project/scripts/init_params.m\n');
fprintf('    auv_project/functions/rotation_matrix.m\n');
fprintf('    auv_project/functions/euler_transform.m\n');
fprintf('    auv_project/functions/kinematics.m\n');
fprintf('    auv_project/functions/dynamics.m\n');
fprintf('\n  Plots saved to:  auv_project/plots/\n');
fprintf('  Data  saved to:  auv_project/data/\n');
fprintf('\n  NEXT: Run validation tests in Command Window\n');
fprintf('        (see Section 6 comments in main.m)\n');
fprintf('        Then confirm ready for Phase 2.\n');
fprintf('==============================================\n');

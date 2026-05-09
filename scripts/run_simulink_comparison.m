% =========================================================================
% run_simulink_comparison.m
% Run the Simulink AUV Kinematics Model and Compare with MATLAB ode45
%
% PURPOSE:
%   1. Load the auv_kinematics.slx Simulink model (build it first if needed)
%   2. Run the Simulink simulation
%   3. Run the equivalent MATLAB ode45 simulation
%   4. Compare the two results numerically and graphically
%   5. Pass/fail the validation check
%
% VALIDATION CRITERION:
%   The maximum 3D position error between MATLAB ode45 and Simulink
%   must be less than 1 mm over a 30-second simulation.
%   Both use ode45 internally (Simulink default = ode45), so they should
%   produce virtually identical results.
%
% HOW TO RUN:
%   1. Run scripts/build_auv_kinematics_model.m first (once)
%   2. Navigate to auv_project/
%   3. Run: scripts/run_simulink_comparison
% =========================================================================

fprintf('==============================================\n');
fprintf('  Phase 2 — Simulink vs MATLAB Comparison\n');
fprintf('==============================================\n\n');

% -------------------------------------------------------------------------
%  Setup paths
% -------------------------------------------------------------------------

script_dir    = fileparts(mfilename('fullpath'));
project_dir   = fileparts(script_dir);
addpath(fullfile(project_dir, 'functions'));
addpath(fullfile(project_dir, 'scripts'));

% Load AUV parameters
init_params;

% -------------------------------------------------------------------------
%  Initial conditions (must match model initial conditions in build script)
% -------------------------------------------------------------------------

eta0 = [0; 0; -5; 0; 0.1; pi/6];
nu0  = [1.0; 0.05; 0.0; 0.0; 0.0; 0.05];

% =========================================================================
%  PART 1: RUN SIMULINK MODEL
% =========================================================================

model_name = 'auv_kinematics';
model_path = fullfile(project_dir, 'simulink_models', [model_name '.slx']);

% Build the model if it doesn't exist
if ~exist(model_path, 'file')
    fprintf('Model not found. Building it now...\n');
    run(fullfile(script_dir, 'build_auv_kinematics_model.m'));
end

% Load the model (but don't open it visually)
load_system(model_path);
fprintf('Loaded Simulink model: %s\n', model_name);

% Run the simulation
% sim() runs the model and returns a SimulationOutput object.
% Variables logged via "To Workspace" blocks appear in the output struct.
fprintf('Running Simulink simulation...\n');
tic;
sim_out = sim(model_name, ...
    'StopTime',   '30',   ...
    'Solver',     'ode45',...
    'RelTol',     '1e-6', ...
    'AbsTol',     '1e-8', ...
    'MaxStep',    '0.01');
elapsed_sim = toc;
fprintf('Simulink simulation complete in %.3f s.\n\n', elapsed_sim);

% Extract results from SimulationOutput object
% The To Workspace blocks save: eta_sim (Nx6), nu_sim (Nx6), t_sim (Nx1)
eta_sim = sim_out.eta_sim';   % transpose to 6 x N
nu_sim  = sim_out.nu_sim';    % transpose to 6 x N
t_sim   = sim_out.t_sim;      % N x 1

close_system(model_name, 0);

% =========================================================================
%  PART 2: RUN MATLAB ode45 SIMULATION (same IC and settings)
% =========================================================================

fprintf('Running MATLAB ode45 simulation...\n');
state0 = [eta0; nu0];
opts   = odeset('RelTol', 1e-6, 'AbsTol', 1e-8, 'MaxStep', 0.01);

tic;
[t_ode, state_ode] = ode45(@(t, s) auv_ode(t, s, p), [0, 30], state0, opts);
elapsed_ode = toc;
fprintf('MATLAB ode45 complete in %.3f s.\n\n', elapsed_ode);

eta_ode_raw = state_ode(:, 1:6)';   % 6 x N_ode
t_ode_raw   = t_ode;

% =========================================================================
%  PART 3: COMPARE RESULTS
%
%  Interpolate the ode45 MATLAB solution onto the Simulink time grid
%  so we can do a point-by-point comparison.
% =========================================================================

fprintf('Comparing MATLAB ode45 vs Simulink...\n\n');

% Interpolate MATLAB ode45 onto Simulink time grid
eta_ode_interp = interp1(t_ode_raw, eta_ode_raw', t_sim)';   % 6 x length(t_sim)

% Position error (3D Euclidean)
pos_error_m  = sqrt(sum((eta_sim(1:3,:) - eta_ode_interp(1:3,:)).^2, 1));   % 1 x N
max_pos_err  = max(pos_error_m) * 1000;    % mm
rms_pos_err  = sqrt(mean(pos_error_m.^2)) * 1000;

% Yaw angle error
yaw_error_deg = abs(rad2deg(eta_sim(6,:) - eta_ode_interp(6,:)));
max_yaw_err   = max(yaw_error_deg);
rms_yaw_err   = sqrt(mean(yaw_error_deg.^2));

fprintf('Comparison Results:\n');
fprintf('  Max 3D position error : %.6f mm\n', max_pos_err);
fprintf('  RMS 3D position error : %.6f mm\n', rms_pos_err);
fprintf('  Max yaw angle error   : %.8f deg\n', max_yaw_err);
fprintf('  RMS yaw angle error   : %.8f deg\n\n', rms_yaw_err);

% Validation pass/fail
tolerance_mm = 1.0;   % 1 mm position tolerance
if max_pos_err < tolerance_mm
    fprintf('VALIDATION PASSED: Max position error %.4f mm < %.1f mm threshold.\n', ...
        max_pos_err, tolerance_mm);
    fprintf('  MATLAB ode45 and Simulink produce equivalent results.\n\n');
else
    fprintf('VALIDATION FAILED: Max position error %.4f mm > %.1f mm threshold.\n', ...
        max_pos_err, tolerance_mm);
    fprintf('  Check that Simulink IC and solver settings match MATLAB.\n\n');
end

% =========================================================================
%  PART 4: COMPARISON PLOTS
% =========================================================================

plots_dir = fullfile(project_dir, 'plots');

% ----- Figure 6: MATLAB vs Simulink — Position ---------------------------

fig6 = figure(6);
fig6.Name = 'Phase 2 — MATLAB vs Simulink: Position';
fig6.Position = [100, 500, 900, 500];

labels_pos = {'x — North (m)', 'y — East (m)', 'z — Down (m)'};
for i = 1:3
    subplot(3, 1, i);
    plot(t_sim,     eta_sim(i,:),          'b-',  'LineWidth', 2,   'DisplayName', 'Simulink');
    hold on;
    plot(t_ode_raw, eta_ode_raw(i,:),      'r--', 'LineWidth', 1.5, 'DisplayName', 'MATLAB ode45');
    hold off;
    ylabel(labels_pos{i});
    if i == 1
        title('MATLAB ode45 vs Simulink: Position  —  Phase 2');
        legend('Location', 'northwest');
    end
    grid on;
end
xlabel('Time (s)');
saveas(fig6, fullfile(plots_dir, 'phase2_matlab_vs_simulink_position.png'));
fprintf('Saved: plots/phase2_matlab_vs_simulink_position.png\n');

% ----- Figure 7: Comparison Error ----------------------------------------

fig7 = figure(7);
fig7.Name = 'Phase 2 — MATLAB vs Simulink: Numerical Error';
fig7.Position = [100, 50, 900, 350];

subplot(1, 2, 1);
plot(t_sim, pos_error_m * 1000, 'r-', 'LineWidth', 1.5);
xlabel('Time (s)');
ylabel('Error (mm)');
title('3D Position Difference');
grid on;

subplot(1, 2, 2);
plot(t_sim, yaw_error_deg, 'b-', 'LineWidth', 1.5);
xlabel('Time (s)');
ylabel('Error (deg)');
title('Yaw Angle Difference');
grid on;

sgtitle('Simulink vs MATLAB ode45 Numerical Difference  —  Phase 2');
saveas(fig7, fullfile(plots_dir, 'phase2_simulink_error.png'));
fprintf('Saved: plots/phase2_simulink_error.png\n\n');

% ----- Figure 8: 3D Trajectory Overlay -----------------------------------

fig8 = figure(8);
fig8.Name = 'Phase 2 — 3D Trajectory Comparison';
fig8.Position = [1050, 300, 700, 560];

plot3(eta_sim(1,:),     eta_sim(2,:),     eta_sim(3,:),     ...
      'b-',  'LineWidth', 3,   'DisplayName', 'Simulink');
hold on;
plot3(eta_ode_raw(1,:), eta_ode_raw(2,:), eta_ode_raw(3,:), ...
      'r--', 'LineWidth', 1.5, 'DisplayName', 'MATLAB ode45');
plot3(eta_sim(1,1),   eta_sim(2,1),   eta_sim(3,1),   ...
      'go', 'MarkerSize', 12, 'MarkerFaceColor', 'g', 'DisplayName', 'Start');
plot3(eta_sim(1,end), eta_sim(2,end), eta_sim(3,end), ...
      'rx', 'MarkerSize', 14, 'LineWidth', 3, 'DisplayName', 'End');
hold off;

xlabel('x — North (m)');
ylabel('y — East (m)');
zlabel('z — Down (m)');
title('3D Trajectory: MATLAB ode45 vs Simulink  —  Phase 2');
legend('Location', 'best');
grid on;
view(45, 30);
set(gca, 'ZDir', 'reverse');

saveas(fig8, fullfile(plots_dir, 'phase2_3D_comparison.png'));
fprintf('Saved: plots/phase2_3D_comparison.png\n\n');

% =========================================================================
%  SAVE COMBINED DATA
% =========================================================================

data_dir  = fullfile(project_dir, 'data');
save_file = fullfile(data_dir, 'phase2_simulink_comparison.mat');
save(save_file, 'eta_sim', 'nu_sim', 't_sim', ...
     'eta_ode_raw', 't_ode_raw', 'p', ...
     'max_pos_err', 'rms_pos_err', 'max_yaw_err');
fprintf('Comparison data saved to: data/phase2_simulink_comparison.mat\n\n');

fprintf('==============================================\n');
fprintf('  Phase 2 Simulink comparison complete!\n');
fprintf('  Confirm validation PASSED then proceed to Phase 3.\n');
fprintf('==============================================\n');

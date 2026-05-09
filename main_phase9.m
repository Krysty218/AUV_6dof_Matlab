% =========================================================================
% main_phase9.m
% Phase 9 Entry Point — 3D Trajectory Animation
%
% PROJECT: 6-DoF Autonomous Underwater Vehicle Simulation Framework
% PHASE:   9 — 3D Visualization
%
% PURPOSE:
%   Animate the AUV moving along its Phase 7 trajectory, with body-fixed
%   coordinate axes (red=forward, green=starboard, blue=down) and a
%   translucent ellipsoid hull. Saves a shareable GIF.
%
% INPUT DATA:
%   data/phase7_simulation.mat  (run main_phase7 first if missing)
%
% OUTPUTS:
%   plots/phase9_animation.gif  shareable animation
%   Live MATLAB figure          plays during rendering
%
% CONFIG (top of script):
%   FRAME_STEP   sample stride; 1 = every tick, 5 = every 5th tick
%   GIF_FPS      playback frame rate of the saved GIF
%   TRAIL_LEN    number of recent samples shown as a fading trail
%
% PLOT CONVENTIONS (consistent with Phase 7):
%   x-axis = East,  y-axis = North,  z-axis = Depth (ZDir reversed)
%   Vehicle pose drawn from eta = [N; E; z; phi; theta; psi] in NED.
% =========================================================================

clear; clc; close all;

fprintf('==============================================\n');
fprintf('  AUV Phase 9 — 3D Trajectory Animation\n');
fprintf('==============================================\n\n');

script_dir = fileparts(mfilename('fullpath'));
addpath(fullfile(script_dir, 'scripts'));
addpath(fullfile(script_dir, 'functions'));
addpath(fullfile(script_dir, 'visualization'));

% -------------------------------------------------------------------------
%  CONFIG
% -------------------------------------------------------------------------

FRAME_STEP = 5;       % decimation: every Nth sample (10 Hz data → 2 Hz frames)
GIF_FPS    = 20;      % playback rate of the saved GIF (≈10× real time)
TRAIL_LEN  = 80;      % samples of trailing path shown behind the vehicle
AXIS_LEN   = 1.2;     % m  — body-axis arrow length

% -------------------------------------------------------------------------
%  LOAD PHASE 7 DATA
% -------------------------------------------------------------------------

data_file = fullfile(script_dir, 'data', 'phase7_simulation.mat');
if ~exist(data_file, 'file')
    error('Phase 7 data not found at %s\nRun main_phase7 first.', data_file);
end
S = load(data_file);

n_total = size(S.eta_hist, 2);
fprintf('Loaded: %d samples, mission duration %.1f s\n', n_total, S.t_hist(end));

% Decimated frame indices
idx      = 1:FRAME_STEP:n_total;
n_frames = numel(idx);
fprintf('Animation: %d frames at %d fps (%.1f s GIF)\n\n', ...
        n_frames, GIF_FPS, n_frames / GIF_FPS);

% -------------------------------------------------------------------------
%  FIGURE SETUP
% -------------------------------------------------------------------------

fig = figure('Name', 'Phase 9 — AUV 3D Animation', ...
             'Position', [100, 100, 1000, 800], 'Color', 'w');
ax = axes('Parent', fig);
hold(ax, 'on'); grid(ax, 'on');
set(ax, 'ZDir', 'reverse');
xlabel(ax, 'East (m)');
ylabel(ax, 'North (m)');
zlabel(ax, 'Depth (m)');
view(ax, 35, 25);

% Static elements: waypoints, planned route, faint full trajectory
plot3(ax, S.waypoints(2,:), S.waypoints(1,:), S.waypoints(3,:), ...
      'rs--', 'LineWidth', 1.5, 'MarkerSize', 12, 'MarkerFaceColor', 'r', ...
      'DisplayName', 'Waypoints');
for i = 1:size(S.waypoints, 2)
    text(ax, S.waypoints(2,i)+0.5, S.waypoints(1,i)+0.5, S.waypoints(3,i), ...
         sprintf(' WP%d', i), 'FontSize', 11, 'FontWeight', 'bold');
end
plot3(ax, S.eta_hist(2,:), S.eta_hist(1,:), S.eta_hist(3,:), ...
      'Color', [0.75 0.85 1.0], 'LineWidth', 0.8, ...
      'DisplayName', 'Full path');

% Vehicle handles (ellipsoid + 3 quivers) — shared with Simulink animation
h = auv_anim_init(ax, S.p, AXIS_LEN);

% Active trail (recent positions, opaque blue)
h_trail = plot3(ax, NaN, NaN, NaN, 'b-', 'LineWidth', 2.5, ...
                'DisplayName', 'Trail');

% Telemetry title
h_title = title(ax, '', 'FontSize', 12, 'FontWeight', 'normal');

legend(ax, 'Location', 'northeast');

% Axis limits with padding (computed from full trajectory)
pad = 4;
xlim(ax, [min(S.eta_hist(2,:))-pad, max(S.eta_hist(2,:))+pad]);
ylim(ax, [min(S.eta_hist(1,:))-pad, max(S.eta_hist(1,:))+pad]);
zlim(ax, [min(S.eta_hist(3,:))-pad, max(S.eta_hist(3,:))+pad]);
daspect(ax, [1 1 1]);   % equal scaling without auto-fitting axes

% -------------------------------------------------------------------------
%  ANIMATION LOOP
% -------------------------------------------------------------------------

plots_dir = fullfile(script_dir, 'plots', 'phase9');
if ~exist(plots_dir, 'dir'), mkdir(plots_dir); end
gif_path  = fullfile(plots_dir, 'phase9_animation.gif');
delay_t   = 1 / GIF_FPS;

fprintf('Rendering animation...\n');
t_start_render = tic;

for fi = 1:n_frames
    k   = idx(fi);
    eta = S.eta_hist(:, k);

    % --- Update vehicle pose ---
    auv_anim_update(h, eta);

    % --- Update active trail (last TRAIL_LEN samples up to k) ---
    trail_start = max(1, k - TRAIL_LEN * FRAME_STEP);
    set(h_trail, ...
        'XData', S.eta_hist(2, trail_start:k), ...
        'YData', S.eta_hist(1, trail_start:k), ...
        'ZData', S.eta_hist(3, trail_start:k));

    % --- Telemetry title ---
    set(h_title, 'String', sprintf( ...
        't = %5.1f s   |   N = %6.2f m   E = %6.2f m   z = %6.2f m   |   roll = %5.1f°   pitch = %5.1f°   hdg = %5.1f°', ...
        S.t_hist(k), eta(1), eta(2), eta(3), ...
        rad2deg(eta(4)), rad2deg(eta(5)), rad2deg(eta(6))));

    drawnow limitrate;

    % --- Capture frame for GIF ---
    frame = getframe(fig);
    [A, map] = rgb2ind(frame2im(frame), 256);
    if fi == 1
        imwrite(A, map, gif_path, 'gif', ...
                'LoopCount', Inf, 'DelayTime', delay_t);
    else
        imwrite(A, map, gif_path, 'gif', ...
                'WriteMode', 'append', 'DelayTime', delay_t);
    end

    if mod(fi, 25) == 0
        fprintf('  frame %3d / %3d  (t = %.1f s)\n', fi, n_frames, S.t_hist(k));
    end
end

t_render = toc(t_start_render);

fprintf('\nRendering complete in %.1f s\n', t_render);
fprintf('Saved: %s\n', gif_path);
fprintf('==============================================\n');
fprintf('  Phase 9 complete!\n');
fprintf('  Next: Phase 10 — Performance analysis\n');
fprintf('==============================================\n');

% Shared helpers `auv_anim_init.m` and `auv_anim_update.m` live in
% visualization/ and are reused by the Simulink animation in
% scripts/run_simulink_animation.m.

% =========================================================================
% run_simulink_animation.m
% Phase 9 (Simulink) — load Phase 7 data, build/run the animation model,
% record video.
%
% WORKFLOW:
%   1. Load data/phase7_simulation.mat
%   2. Build the AUV pose timeseries; stage waypoints, full path, p,
%      sim duration, and video target in the BASE workspace.
%   3. Always rebuild simulink_models/auv_animation.slx (cheap, avoids
%      stale-model problems).
%   4. load_system with the full path so sim() can always find the model.
%   5. sim('auv_animation') — figure pops up, MP4/AVI recorded to plots/.
%
% PREREQUISITE:
%   Run main_phase7 at least once so data/phase7_simulation.mat exists.
%
% TUNING:
%   ANIM_FPS         playback frame rate of the saved video file
%   ANIM_VIDEO_NAME  output filename stem (saved to plots/)
% =========================================================================

clear; clc; close all;

fprintf('==============================================\n');
fprintf('  AUV Phase 9 (Simulink) — 3D Animation\n');
fprintf('==============================================\n\n');

% --- Tunables ---
ANIM_FPS        = 20;
ANIM_VIDEO_NAME = 'phase9_simulink_animation';   % extension chosen at runtime

% --- Path setup ---
script_dir  = fileparts(mfilename('fullpath'));
project_dir = fileparts(script_dir);
addpath(fullfile(project_dir, 'scripts'));
addpath(fullfile(project_dir, 'functions'));
addpath(fullfile(project_dir, 'visualization'));
addpath(fullfile(project_dir, 'simulink_models'));   % so sim() can find .slx

% --- Load Phase 7 data ---
data_file = fullfile(project_dir, 'data', 'phase7_simulation.mat');
if ~exist(data_file, 'file')
    error(['Phase 7 data not found at\n  %s\n', ...
           'Run main_phase7 first.'], data_file);
end
S = load(data_file);
fprintf('Loaded: %d samples, %.1f s mission duration\n', ...
        size(S.eta_hist, 2), S.t_hist(end));

% --- Stage variables Simulink expects in the base workspace ---
% Use the [time, data] matrix format for From Workspace — most robust
% format across Simulink versions, no auto-detection guesswork.
phase7_eta_data = [S.t_hist(:), S.eta_hist'];        % N×7 = [t, x, y, z, phi, theta, psi]
sim_waypoints   = S.waypoints;
sim_eta_full    = S.eta_hist;
sim_p           = S.p;
t_anim_end      = S.t_hist(end);

if t_anim_end < 1
    error('Phase 7 mission is too short (%.2f s). Re-run main_phase7.', t_anim_end);
end
fprintf('Mission duration: %.1f s, %d data rows\n', t_anim_end, size(phase7_eta_data, 1));

% Video target (extension may be swapped to .avi inside auv_animate_step
% if MPEG-4 is unavailable on this platform)
plots_dir         = fullfile(project_dir, 'plots', 'phase9');
if ~exist(plots_dir, 'dir'), mkdir(plots_dir); end
sim_anim_vid_path = fullfile(plots_dir, [ANIM_VIDEO_NAME, '.mp4']);
sim_anim_vid_fps  = ANIM_FPS;

assignin('base', 'phase7_eta_data',   phase7_eta_data);
assignin('base', 'sim_waypoints',     sim_waypoints);
assignin('base', 'sim_eta_full',      sim_eta_full);
assignin('base', 'sim_p',             sim_p);
assignin('base', 't_anim_end',        t_anim_end);
assignin('base', 'sim_anim_vid_path', sim_anim_vid_path);
assignin('base', 'sim_anim_vid_fps',  sim_anim_vid_fps);

% Clear any persistent state in the animation function so the figure +
% video reinitialise cleanly on this run.
clear auv_animate_step;
if evalin('base', 'exist(''sim_anim_vid'', ''var'')')
    try
        evalin('base', 'close(sim_anim_vid); clear sim_anim_vid;');
    catch
        evalin('base', 'clear sim_anim_vid;');
    end
end

% --- Always rebuild model (avoids stale-cache headaches) ---
fprintf('Building Simulink animation model...\n');
build_auv_animation_model;

% --- Load explicitly with full path so sim() always finds it ---
model_path = fullfile(project_dir, 'simulink_models', 'auv_animation.slx');
if ~bdIsLoaded('auv_animation')
    load_system(model_path);
end

% --- Run ---
fprintf('Running Simulink animation (mission length = %.1f s)\n', t_anim_end);
fprintf('Avoid clicking other windows while it records — getframe needs the\n');
fprintf('Simulink figure to be visible.\n\n');

sim('auv_animation');   % StopFcn (auv_animate_close) closes the video file

fprintf('==============================================\n');
fprintf('  Phase 9 Simulink animation complete.\n');
fprintf('==============================================\n');

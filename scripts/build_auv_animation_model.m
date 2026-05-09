% =========================================================================
% build_auv_animation_model.m
% Programmatically build simulink_models/auv_animation.slx
%
% MODEL STRUCTURE:
%
%   [Clock] ─────────────────────►┐
%                                  ├─► [Mux 2→1, 7×1] ─► [Interp. MATLAB Fcn:
%   [From Workspace: phase7_eta] ─►┘                       auv_animate_step] ─► [Term]
%
% The From Workspace block reads a timeseries 'phase7_eta_ts' (6×N over
% time) from the base workspace. Mux combines [t; eta] into a 7×1 signal
% the animation function can unpack.
%
% Solver: FixedStepDiscrete, dt = 0.1 s, StopTime = t_anim_end (workspace var)
%
% Following the Phase 2 lesson: ONLY the Interpreted MATLAB Function block
% is used for custom MATLAB hooks (no S-Functions, no MATLAB Function blocks
% with Stateflow API).
%
% USAGE:
%   build_auv_animation_model;
%   % then:
%   run_simulink_animation;
% =========================================================================

script_dir  = fileparts(mfilename('fullpath'));
project_dir = fileparts(script_dir);
model_dir   = fullfile(project_dir, 'simulink_models');
if ~exist(model_dir, 'dir')
    mkdir(model_dir);
end

model_name = 'auv_animation';
model_path = fullfile(model_dir, [model_name, '.slx']);

% Close + delete any prior copy so the build is reproducible
if bdIsLoaded(model_name)
    close_system(model_name, 0);
end
if exist(model_path, 'file')
    delete(model_path);
end

% --- Create blank system ---
new_system(model_name);
open_system(model_name);

% --- Sources ---
add_block('simulink/Sources/Clock', [model_name, '/Clock']);
set_param([model_name, '/Clock'], 'Position', [40, 40, 75, 75]);

add_block('simulink/Sources/From Workspace', ...
          [model_name, '/Eta_FromWorkspace']);
set_param([model_name, '/Eta_FromWorkspace'], ...
          'VariableName',          'phase7_eta_data', ...
          'OutputAfterFinalValue', 'Holding final value', ...
          'Interpolate',           'on', ...
          'SampleTime',            '0.1', ...
          'Position', [40, 110, 175, 150]);

% --- Mux: combine [t; eta(6)] ---
add_block('simulink/Signal Routing/Mux', [model_name, '/Mux']);
set_param([model_name, '/Mux'], ...
          'Inputs', '2', ...
          'Position', [240, 50, 260, 140]);

% --- Interpreted MATLAB Function — the animation hook ---
add_block('simulink/User-Defined Functions/Interpreted MATLAB Function', ...
          [model_name, '/AUV Animation']);
set_param([model_name, '/AUV Animation'], ...
          'MATLABFcn',        'auv_animate_step', ...
          'OutputDimensions', '1', ...
          'OutputSignalType', 'real', ...
          'Position', [320, 70, 480, 120]);

% --- Terminator on the dummy output ---
add_block('simulink/Sinks/Terminator', [model_name, '/Term']);
set_param([model_name, '/Term'], 'Position', [530, 80, 565, 110]);

% --- Wiring ---
add_line(model_name, 'Clock/1',              'Mux/1', 'autorouting', 'on');
add_line(model_name, 'Eta_FromWorkspace/1',  'Mux/2', 'autorouting', 'on');
add_line(model_name, 'Mux/1',                'AUV Animation/1', 'autorouting', 'on');
add_line(model_name, 'AUV Animation/1',      'Term/1', 'autorouting', 'on');

% --- Solver settings ---
% Hardcode StopTime so Simulink doesn't have to evaluate a workspace
% variable at sim time (avoids "StopTime = 0" silent failures).
try
    t_end_val = evalin('base', 't_anim_end');
catch
    t_end_val = 60;
end
if isempty(t_end_val) || ~isfinite(t_end_val) || t_end_val <= 0
    t_end_val = 60;
end

set_param(model_name, 'Solver',          'FixedStepDiscrete');
set_param(model_name, 'FixedStep',       '0.1');
set_param(model_name, 'StopTime',        sprintf('%.6f', t_end_val));
set_param(model_name, 'SaveTime',        'off');
set_param(model_name, 'SaveOutput',      'off');

fprintf('Model StopTime hardcoded to %.2f s\n', t_end_val);

% --- Callbacks ---
%   StopFcn closes the VideoWriter started by auv_animate_step.m so the
%   .mp4 / .avi file is properly finalized at the end of the simulation.
set_param(model_name, 'StopFcn', 'auv_animate_close');

% --- Save ---
save_system(model_name, model_path);
fprintf('Built Simulink model: %s\n', model_path);

% =========================================================================
% build_auv_kinematics_model.m
% Programmatically Build the AUV Kinematics Simulink Model
%
% PURPOSE:
%   Create simulink_models/auv_kinematics.slx from scratch using only
%   standard Simulink blocks configured via set_param. No Stateflow API,
%   no Script injection, no S-Function API tricks.
%
% APPROACH — Interpreted MATLAB Function block:
%   The kinematics computation (eta_dot = J(eta)*nu) is implemented via
%   an "Interpreted MATLAB Function" block pointing to kinematics_simulink_fcn.m.
%   That block accepts a single packed input vector [eta; nu] (12x1) and
%   returns eta_dot (6x1). A Mux combines the two signals before the block.
%
% MODEL STRUCTURE:
%
%   [Constant: nu (6x1)] ──────────────────────────► [Mux 2-input]
%   [Integrator: eta (6x1, IC=eta0)] ──────────────► [Mux 2-input]
%          ▲                                                │
%          │                                               ▼ (12x1)
%          │                              [Interpreted MATLAB Fcn:
%          │                               kinematics_simulink_fcn]
%          │                                               │ (6x1 eta_dot)
%          └───────────────────────────────────────────────┘
%
%   [Clock] ──► [To Workspace: t_sim]
%   [Integrator output] ──► [To Workspace: eta_sim]
%   [Constant: nu]      ──► [To Workspace: nu_sim]
%
% HOW TO RUN:
%   Navigate to auv_project/ in MATLAB Current Folder, then:
%     scripts/build_auv_kinematics_model
% =========================================================================

fprintf('Building Simulink kinematic model...\n');

% -------------------------------------------------------------------------
%  Paths
% -------------------------------------------------------------------------

script_dir    = fileparts(mfilename('fullpath'));
project_dir   = fileparts(script_dir);
sim_model_dir = fullfile(project_dir, 'simulink_models');

addpath(fullfile(project_dir, 'functions'));
addpath(fullfile(project_dir, 'scripts'));

model_name = 'auv_kinematics';
model_path = fullfile(sim_model_dir, [model_name '.slx']);

% -------------------------------------------------------------------------
%  Close / delete any existing version
% -------------------------------------------------------------------------

if bdIsLoaded(model_name)
    close_system(model_name, 0);
end
if exist(model_path, 'file')
    delete(model_path);
    fprintf('  Deleted existing model.\n');
end

% =========================================================================
%  CREATE MODEL + SOLVER SETTINGS
% =========================================================================

new_system(model_name);
set_param(model_name, 'StopTime',   '30');
set_param(model_name, 'Solver',     'ode45');
set_param(model_name, 'SolverType', 'Variable-step');
set_param(model_name, 'RelTol',     '1e-6');
set_param(model_name, 'AbsTol',     '1e-8');
set_param(model_name, 'MaxStep',    '0.01');

% =========================================================================
%  ADD BLOCKS
%  Positions: [left, top, right, bottom] in pixels
% =========================================================================

% ---- 1. Constant: nu (6x1 body-frame velocity) --------------------------
add_block('simulink/Sources/Constant', [model_name '/nu_input']);
set_param([model_name '/nu_input'], ...
    'Value',          '[1.0; 0.05; 0.0; 0.0; 0.0; 0.05]', ...
    'VectorParams1D', 'off', ...
    'Position',       [30, 230, 130, 270]);

% ---- 2. Integrator: integrates eta_dot → eta (6 states) -----------------
%  Initial condition eta0 = [x;y;z;phi;theta;psi] = [0;0;-5;0;0.1;pi/6]
add_block('simulink/Continuous/Integrator', [model_name '/eta_Integrator']);
set_param([model_name '/eta_Integrator'], ...
    'InitialCondition', '[0; 0; -5; 0; 0.1; pi/6]', ...
    'Position',         [500, 140, 600, 230]);

% ---- 3. Mux: packs [eta (6); nu (6)] → 12x1 vector ----------------------
%  The Interpreted MATLAB Function block takes one vector input, so we
%  must combine eta and nu before passing them to it.
add_block('simulink/Signal Routing/Mux', [model_name '/State_Mux']);
set_param([model_name '/State_Mux'], ...
    'Inputs',   '2', ...
    'Position', [230, 155, 260, 250]);

% ---- 4. Interpreted MATLAB Function: kinematics -------------------------
%  Points to kinematics_simulink_fcn.m (must be on MATLAB path at sim time).
%  Takes 12x1 [eta;nu] input, returns 6x1 eta_dot output.
%  OutputDimensions tells Simulink the output size so it can size the signal.
add_block('simulink/User-Defined Functions/Interpreted MATLAB Function', ...
          [model_name '/Kinematics_Block']);
set_param([model_name '/Kinematics_Block'], ...
    'MATLABFcn',        'kinematics_simulink_fcn', ...
    'OutputDimensions',  '6',  ...
    'OutputSignalType',  'real', ...
    'Position',          [310, 165, 460, 225]);

% ---- 5. Clock + To Workspace: t_sim -------------------------------------
add_block('simulink/Sources/Clock', [model_name '/Clock']);
set_param([model_name '/Clock'], 'Position', [30, 50, 100, 90]);

add_block('simulink/Sinks/To Workspace', [model_name '/t_sim']);
set_param([model_name '/t_sim'], ...
    'VariableName', 't_sim', ...
    'MaxDataPoints','inf',   ...
    'SaveFormat',   'Array', ...
    'Position',     [160, 50, 260, 80]);

% ---- 6. To Workspace: eta_sim -------------------------------------------
add_block('simulink/Sinks/To Workspace', [model_name '/eta_sim']);
set_param([model_name '/eta_sim'], ...
    'VariableName', 'eta_sim', ...
    'MaxDataPoints','inf',     ...
    'SaveFormat',   'Array',   ...
    'Position',     [660, 145, 770, 175]);

% ---- 7. To Workspace: nu_sim --------------------------------------------
add_block('simulink/Sinks/To Workspace', [model_name '/nu_sim']);
set_param([model_name '/nu_sim'], ...
    'VariableName', 'nu_sim', ...
    'MaxDataPoints','inf',    ...
    'SaveFormat',   'Array',  ...
    'Position',     [660, 240, 770, 270]);

% =========================================================================
%  CONNECT BLOCKS
% =========================================================================

% Time logging
add_line(model_name, 'Clock/1',         't_sim/1');

% Feedback: integrator output (eta) → Mux port 1
add_line(model_name, 'eta_Integrator/1', 'State_Mux/1', 'autorouting', 'on');

% nu input → Mux port 2
add_line(model_name, 'nu_input/1',       'State_Mux/2', 'autorouting', 'on');

% Mux (packed 12x1) → Kinematics block input
add_line(model_name, 'State_Mux/1',      'Kinematics_Block/1', 'autorouting', 'on');

% Kinematics output (eta_dot) → Integrator input
add_line(model_name, 'Kinematics_Block/1', 'eta_Integrator/1', 'autorouting', 'on');

% Integrator output (eta) → logging
add_line(model_name, 'eta_Integrator/1', 'eta_sim/1', 'autorouting', 'on');

% nu → logging
add_line(model_name, 'nu_input/1',       'nu_sim/1',  'autorouting', 'on');

fprintf('  Block connections wired.\n');

% =========================================================================
%  SAVE
% =========================================================================

save_system(model_name, model_path);
close_system(model_name, 0);

fprintf('  Model saved: %s\n', model_path);
fprintf('\nSimulink model built successfully.\n');
fprintf('Next step: run scripts/run_simulink_comparison\n\n');

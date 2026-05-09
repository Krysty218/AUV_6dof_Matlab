% =========================================================================
% auv_kinematics_sfun.m
% Level-2 MATLAB S-Function — AUV 6-DoF Kinematics Block
%
% PURPOSE:
%   Implements the kinematic equation  eta_dot = J(eta) * nu  as a
%   Simulink S-Function block. This is used inside auv_kinematics.slx.
%
%   Using a Level-2 S-Function (rather than a MATLAB Function block)
%   avoids Stateflow/Script API issues when building models programmatically.
%   The block behaviour is defined entirely in this plain .m file.
%
% BLOCK INTERFACE:
%   Input  port 1 — eta  (6x1): [x; y; z; phi; theta; psi]
%   Input  port 2 — nu   (6x1): [u; v; w; p; q; r]
%   Output port 1 — eta_dot (6x1): time derivative of pose
%
% SAMPLE TIME:
%   Continuous (inherited by ode45 solver).
%
% USAGE IN BUILD SCRIPT:
%   add_block('simulink/User-Defined Functions/S-Function', [mdl '/Kinematics_Block']);
%   set_param([mdl '/Kinematics_Block'], 'FunctionName', 'auv_kinematics_sfun');
%
% DEPENDENCIES:
%   rotation_matrix.m, euler_transform.m, kinematics.m
%   (all must be on the MATLAB path when simulation runs)
% =========================================================================

function auv_kinematics_sfun(block)
    setup(block);
end

% -------------------------------------------------------------------------
function setup(block)
% Declare block dimensions, sample time, and register callbacks.

    % --- Input ports ---
    block.NumInputPorts = 2;

    % Port 1: eta — current pose (6x1)
    block.InputPort(1).Dimensions        = 6;
    block.InputPort(1).DatatypeID        = 0;   % double
    block.InputPort(1).Complexity        = 'Real';
    block.InputPort(1).DirectFeedthrough = true;

    % Port 2: nu — body-frame velocity (6x1)
    block.InputPort(2).Dimensions        = 6;
    block.InputPort(2).DatatypeID        = 0;   % double
    block.InputPort(2).Complexity        = 'Real';
    block.InputPort(2).DirectFeedthrough = true;

    % --- Output ports ---
    block.NumOutputPorts = 1;

    % Port 1: eta_dot — pose derivative (6x1)
    block.OutputPort(1).Dimensions = 6;
    block.OutputPort(1).DatatypeID = 0;   % double
    block.OutputPort(1).Complexity = 'Real';

    % --- No states (pure feedthrough computation) ---
    block.NumContStates  = 0;
    block.NumDiscStates  = 0;
    block.NumDworks      = 0;

    % --- Continuous sample time ---
    block.SampleTimes = [0 0];

    % --- Register output callback ---
    block.RegBlockMethod('Outputs', @Outputs);

end

% -------------------------------------------------------------------------
function Outputs(block)
% Compute eta_dot = J(eta) * nu at each solver step.

    eta = block.InputPort(1).Data;   % 6x1 pose vector
    nu  = block.InputPort(2).Data;   % 6x1 velocity vector

    % Delegate to the shared kinematics function (same one used in MATLAB sim)
    block.OutputPort(1).Data = kinematics(eta, nu);

end

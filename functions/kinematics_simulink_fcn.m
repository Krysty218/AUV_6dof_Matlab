% =========================================================================
% kinematics_simulink_fcn.m
% Wrapper for Simulink Interpreted MATLAB Function block
%
% PURPOSE:
%   The Interpreted MATLAB Function block passes a single vector input.
%   This wrapper unpacks [eta; nu] from that vector, calls kinematics(),
%   and returns eta_dot.
%
% INPUT:
%   input_vec  — 12x1 vector: [eta (6x1); nu (6x1)]
%
% OUTPUT:
%   eta_dot    — 6x1 vector
% =========================================================================

function eta_dot = kinematics_simulink_fcn(input_vec)
    eta     = input_vec(1:6);
    nu      = input_vec(7:12);
    eta_dot = kinematics(eta, nu);
end

% =========================================================================
% kinematics.m
% 6-DoF Rigid Body Kinematics
%
% PURPOSE:
%   Compute the time derivative of the pose vector eta given the current
%   pose eta and the body-frame velocity vector nu.
%
%   This is the core kinematic equation used to propagate position and
%   orientation forward in time during numerical integration.
%
% INPUTS:
%   eta  —  6x1 pose vector in the inertial frame:
%             eta = [x; y; z; phi; theta; psi]
%             x, y, z     : position in NED frame [m]
%             phi          : roll angle  [rad]
%             theta        : pitch angle [rad]
%             psi          : yaw angle   [rad]
%
%   nu   —  6x1 velocity vector in the body frame:
%             nu = [u; v; w; p; q; r]
%             u, v, w : linear velocities  [m/s]   (surge, sway, heave)
%             p, q, r : angular velocities [rad/s] (roll, pitch, yaw rates)
%
% OUTPUT:
%   eta_dot  —  6x1 time derivative of pose:
%                eta_dot = [x_dot; y_dot; z_dot; phi_dot; theta_dot; psi_dot]
%
% KINEMATIC EQUATION:
%   eta_dot = J(eta) * nu
%
%   where J(eta) is the 6x6 kinematic transformation (Jacobian):
%
%       J(eta) = [ R(phi, theta, psi),   0_{3x3}        ]
%                [ 0_{3x3},              T(phi, theta)  ]
%
%   Top half (position rates):
%     [x_dot; y_dot; z_dot] = R(phi,theta,psi) * [u; v; w]
%     → converts body-frame linear velocity to inertial-frame velocity
%
%   Bottom half (angle rates):
%     [phi_dot; theta_dot; psi_dot] = T(phi,theta) * [p; q; r]
%     → converts body-frame angular velocity to Euler angle rates
%
% PHYSICAL INTERPRETATION:
%   If the AUV moves forward at 1 m/s (u=1) while heading North (psi=0):
%     x_dot = 1, y_dot = 0  → position moves North at 1 m/s. Correct.
%
%   If the AUV moves forward at 1 m/s while heading East (psi=pi/2):
%     x_dot = 0, y_dot = 1  → position moves East at 1 m/s. Correct.
%
% DEPENDENCIES:
%   rotation_matrix.m   — builds R from (phi, theta, psi)
%   euler_transform.m   — builds T from (phi, theta)
%
% REFERENCE:
%   Fossen (2011), Equation 2.51, page 28
% =========================================================================

function eta_dot = kinematics(eta, nu)

    % ---------------------------------------------------------------------
    %  Extract Euler angles from pose vector
    % ---------------------------------------------------------------------

    phi   = eta(4);   % roll angle   [rad]
    theta = eta(5);   % pitch angle  [rad]
    psi   = eta(6);   % yaw angle    [rad]

    % ---------------------------------------------------------------------
    %  Extract velocity components from body-frame velocity vector
    % ---------------------------------------------------------------------

    v_linear  = nu(1:3);   % [u; v; w] — body-frame linear velocities  [m/s]
    v_angular = nu(4:6);   % [p; q; r] — body-frame angular velocities [rad/s]

    % ---------------------------------------------------------------------
    %  Build the rotation matrix R (3x3, body frame → inertial frame)
    %
    %  R converts the linear velocity from the body frame (where it is
    %  measured) to the inertial NED frame (where it must be integrated
    %  to update position).
    % ---------------------------------------------------------------------

    R = rotation_matrix(phi, theta, psi);   % 3x3 SO(3) matrix

    % ---------------------------------------------------------------------
    %  Build the Euler angle rate transform T (3x3)
    %
    %  T converts body angular velocities [p; q; r] to Euler angle rates
    %  [phi_dot; theta_dot; psi_dot].
    % ---------------------------------------------------------------------

    T = euler_transform(phi, theta);        % 3x3 transformation matrix

    % ---------------------------------------------------------------------
    %  Assemble the 6x6 kinematic Jacobian J(eta)
    %
    %  J is block-diagonal: position and orientation are decoupled.
    %    Upper-left  3x3 block: R  (maps linear  velocities)
    %    Lower-right 3x3 block: T  (maps angular velocities)
    %    Off-diagonal blocks:   0  (no cross coupling in kinematics)
    % ---------------------------------------------------------------------

    J = [ R,           zeros(3, 3) ;
          zeros(3, 3), T           ];

    % ---------------------------------------------------------------------
    %  Compute eta_dot = J(eta) * nu
    % ---------------------------------------------------------------------

    eta_dot = J * nu;

    % (Optional diagnostic decomposition — comment out for production use)
    % pos_dot   = eta_dot(1:3);   % [x_dot; y_dot; z_dot]  in inertial frame
    % angle_dot = eta_dot(4:6);   % [phi_dot; theta_dot; psi_dot]

end

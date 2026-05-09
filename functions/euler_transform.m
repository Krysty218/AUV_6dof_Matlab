% =========================================================================
% euler_transform.m
% Euler Angle Rate Transformation Matrix T
%
% PURPOSE:
%   Build the 3x3 matrix T that converts body-frame angular velocity
%   [p; q; r] into Euler angle rates [phi_dot; theta_dot; psi_dot].
%
%   This is needed because the angular velocity vector [p, q, r] measured
%   by gyroscopes on the vehicle is expressed in the body frame, but the
%   Euler angle rates are NOT the same as [p, q, r] — except when the
%   vehicle is perfectly level.
%
% INPUTS:
%   phi    — current roll angle   [radians]
%   theta  — current pitch angle  [radians]
%            (psi does NOT appear in T — yaw cancels out in the derivation)
%
% OUTPUT:
%   T  —  3x3 Euler angle rate transformation matrix  [dimensionless]
%         Returns NaN matrix if theta is near ±90° (singularity warning).
%
% MATHEMATICAL DERIVATION:
%   The body angular velocity vector omega = [p; q; r] is related to
%   Euler angle rates by decomposing each Euler rate as a rotation axis:
%
%     phi_dot   contributes along the body x-axis (after zero rotations)
%     theta_dot contributes along the body y-axis (after yaw rotation)
%     psi_dot   contributes along the body z-axis (after yaw+pitch rotations)
%
%   Stacking these contributions:
%     [p]   [1,    0,       -sin(theta)         ] [phi_dot  ]
%     [q] = [0,  cos(phi),  sin(phi)*cos(theta) ] [theta_dot]
%     [r]   [0, -sin(phi),  cos(phi)*cos(theta) ] [psi_dot  ]
%
%   This is:  omega = B * eta_dot_angles
%   Invert B to get:  eta_dot_angles = T * omega
%
%   Inverting analytically (using B's structure):
%
%     T = [1,  sin(phi)*tan(theta),  cos(phi)*tan(theta) ]
%         [0,       cos(phi),            -sin(phi)        ]
%         [0,  sin(phi)/cos(theta),  cos(phi)/cos(theta)  ]
%
% SINGULARITY (GIMBAL LOCK):
%   T is undefined when cos(theta) = 0, i.e., theta = ±90 degrees.
%   At this angle, the pitch axis aligns with the yaw axis — one degree
%   of freedom is lost. This is called "gimbal lock".
%
%   For most AUV operations (near horizontal), theta stays well below 90°.
%   If large pitch angles are needed, quaternion kinematics (Phase 2+)
%   should be used instead of Euler angles.
%
% REFERENCE:
%   Fossen (2011), Equation 2.41, page 26
% =========================================================================

function T = euler_transform(phi, theta)

    % ---------------------------------------------------------------------
    %  Singularity guard: clamp cos(theta) to avoid division by zero.
    %  Returns a finite (but stiff) T near ±90° instead of NaN, so the
    %  ODE solver can continue integrating.  auv_ode.m applies a soft-wall
    %  on theta before this function is reached in normal operation.
    % ---------------------------------------------------------------------

    SING_TOL = 1e-3;   % ≈ 89.9° — below this magnitude, clamp
    ct = cos(theta);
    if abs(ct) < SING_TOL
        warning('euler_transform:nearSingularity', ...
            'theta = %.4f rad is near gimbal-lock (±90 deg). Clamping cos(theta).', theta);
        ct = SING_TOL * sign(ct + eps);
    end

    % ---------------------------------------------------------------------
    %  Precompute trigonometric values
    % ---------------------------------------------------------------------

    cphi = cos(phi);
    sphi = sin(phi);
    ttheta   = sin(theta) / ct;
    sectheta = 1 / ct;

    % ---------------------------------------------------------------------
    %  Euler angle rate transformation matrix T
    %
    %  Row 1: phi_dot   = p + q*sin(phi)*tan(theta) + r*cos(phi)*tan(theta)
    %  Row 2: theta_dot =     q*cos(phi)            - r*sin(phi)
    %  Row 3: psi_dot   =     q*sin(phi)/cos(theta) + r*cos(phi)/cos(theta)
    %
    %  Physical check at phi=0, theta=0 (level vehicle):
    %    T = eye(3)
    %    → phi_dot = p, theta_dot = q, psi_dot = r
    %    → Euler rates equal body rates when vehicle is level. Correct!
    % ---------------------------------------------------------------------

    T = [ 1,  sphi * ttheta,   cphi * ttheta  ;
          0,      cphi,           -sphi        ;
          0,  sphi * sectheta, cphi * sectheta ];

end

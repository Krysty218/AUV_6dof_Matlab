% =========================================================================
% rotation_matrix.m
% SO(3) Rotation Matrix — Body Frame to Inertial Frame
%
% PURPOSE:
%   Build the 3x3 rotation matrix R that converts a vector expressed in
%   the body frame into the same vector expressed in the inertial (NED) frame.
%
%   This is a fundamental operation in all 6-DoF vehicle simulations:
%   the AUV's velocity is measured in the body frame but must be
%   integrated in the inertial frame to get its position.
%
% INPUTS:
%   phi    — roll angle   (rotation about body x-axis) [radians]
%   theta  — pitch angle  (rotation about body y-axis) [radians]
%   psi    — yaw angle    (rotation about body z-axis) [radians]
%
% OUTPUT:
%   R  —  3x3 rotation matrix, body-to-inertial  [dimensionless]
%
% MATHEMATICAL DERIVATION:
%   The orientation of the body frame relative to the inertial frame is
%   described by three successive elementary rotations (ZYX convention):
%
%     Step 1: Rotate the inertial frame about its Z-axis by psi (yaw)
%             → aligns X with the vehicle's projected heading
%     Step 2: Rotate the result about the new Y-axis by theta (pitch)
%             → tilts the frame nose-up or nose-down
%     Step 3: Rotate the result about the new X-axis by phi (roll)
%             → rolls the frame about the forward axis
%
%   The combined rotation is:
%     R = Rz(psi) * Ry(theta) * Rx(phi)
%
%   Each row of R is a unit vector: the i-th inertial axis expressed
%   in body coordinates. Each column of R is a unit vector: the i-th
%   body axis expressed in inertial coordinates.
%
% PROPERTIES OF R:
%   - R belongs to the Special Orthogonal group SO(3)
%   - R' = R^{-1}  (transpose equals inverse)
%   - det(R) = +1  (no reflection, pure rotation)
%   - R * R' = I   (orthogonality: columns are orthonormal)
%
% REFERENCE:
%   Fossen (2011), Table 2.1, page 22
% =========================================================================

function R = rotation_matrix(phi, theta, psi)

    % ---------------------------------------------------------------------
    %  Precompute trigonometric values (improves readability)
    % ---------------------------------------------------------------------

    cphi   = cos(phi);     sphi   = sin(phi);
    ctheta = cos(theta);   stheta = sin(theta);
    cpsi   = cos(psi);     spsi   = sin(psi);

    % ---------------------------------------------------------------------
    %  Elementary Rotation 1: Rx(phi)  — rotation about body x-axis (roll)
    %
    %  Physical meaning: tilts the y and z axes while x stays fixed.
    %  Positive phi = right-wing-down (starboard down).
    % ---------------------------------------------------------------------

    Rx = [ 1,     0,      0   ;
           0,   cphi,  -sphi  ;
           0,   sphi,   cphi ];

    % ---------------------------------------------------------------------
    %  Elementary Rotation 2: Ry(theta) — rotation about body y-axis (pitch)
    %
    %  Physical meaning: tilts the x and z axes while y stays fixed.
    %  Positive theta = nose up.
    % ---------------------------------------------------------------------

    Ry = [ ctheta,  0,  stheta ;
              0,    1,     0   ;
          -stheta,  0,  ctheta ];

    % ---------------------------------------------------------------------
    %  Elementary Rotation 3: Rz(psi) — rotation about body z-axis (yaw)
    %
    %  Physical meaning: rotates the x and y axes while z stays fixed.
    %  Positive psi = nose turns clockwise when viewed from above (NED).
    %  psi = 0 means pointing North, psi = pi/2 means pointing East.
    % ---------------------------------------------------------------------

    Rz = [ cpsi, -spsi,  0 ;
           spsi,  cpsi,  0 ;
             0,     0,   1 ];

    % ---------------------------------------------------------------------
    %  Combined ZYX Rotation: R = Rz * Ry * Rx
    %
    %  Reading right-to-left: first apply Rx (roll), then Ry (pitch),
    %  then Rz (yaw). This matches the ZYX Euler convention used in
    %  marine, aerospace, and most robotics literature.
    %
    %  The full expanded matrix is:
    %
    %  R = [ cpsi*ctheta,   cpsi*stheta*sphi - spsi*cphi,   cpsi*stheta*cphi + spsi*sphi ]
    %      [ spsi*ctheta,   spsi*stheta*sphi + cpsi*cphi,   spsi*stheta*cphi - cpsi*sphi ]
    %      [   -stheta,             ctheta*sphi,                     ctheta*cphi         ]
    % ---------------------------------------------------------------------

    R = Rz * Ry * Rx;

end

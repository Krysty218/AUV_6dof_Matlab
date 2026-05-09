% =========================================================================
% coriolis_matrix.m
% Total 6x6 Coriolis-Centripetal Matrix  C(nu) = C_RB(nu) + C_A(nu)
%
% Uses Fossen's general parameterization: for a mass matrix M partitioned
% as [M11, M12; M21, M22], the Coriolis matrix is:
%   C = [ 0,              -S(M11*v1 + M12*v2) ]
%       [ -S(M11*v1+M12*v2), -S(M21*v1 + M22*v2) ]
% This guarantees C + C' = 0 (skew-symmetry), ensuring Coriolis forces
% do no work: nu' * C(nu) * nu = 0 for all nu.
%
% INPUTS:
%   nu  —  6x1 velocity vector [u; v; w; p; q; r]
%   p   —  parameter struct from init_params.m
%
% OUTPUT:
%   C   —  6x6 skew-symmetric Coriolis-centripetal matrix
%
% REFERENCE:
%   Fossen (2011), Equation 3.46 (C_RB) and Equation 6.43 (C_A)
% =========================================================================

function C = coriolis_matrix(nu, p)

    v1 = nu(1:3);   % linear  velocity [u; v; w]
    v2 = nu(4:6);   % angular velocity [p; q; r]

    % --- Rigid body Coriolis ---
    m    = p.mass;
    I_b  = diag([p.Ixx, p.Iyy, p.Izz]);
    S_rG = skew(p.r_G);

    a1 = m*v1 - m*(S_rG*v2);       % M_RB11*v1 + M_RB12*v2
    a2 = m*(S_rG*v1) + I_b*v2;     % M_RB21*v1 + M_RB22*v2

    C_RB = [  zeros(3),  -skew(a1) ;
             -skew(a1),  -skew(a2) ];

    % --- Added mass Coriolis (diagonal M_A → off-diagonal blocks are zero) ---
    M_A11 = -diag([p.Xudot, p.Yvdot, p.Zwdot]);
    M_A22 = -diag([p.Kpdot, p.Mqdot, p.Nrdot]);

    b1 = M_A11 * v1;
    b2 = M_A22 * v2;

    C_A = [  zeros(3),  -skew(b1) ;
            -skew(b1),  -skew(b2) ];

    C = C_RB + C_A;

end

% -------------------------------------------------------------------------
%  Local helper: 3x3 skew-symmetric matrix S(r) such that S(r)*v = r x v
% -------------------------------------------------------------------------

function S = skew(r)
    S = [    0,  -r(3),   r(2) ;
           r(3),     0,  -r(1) ;
          -r(2),   r(1),     0 ];
end

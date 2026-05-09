% =========================================================================
% rigid_body_mass_matrix.m
% Total 6x6 Inertia Matrix  M = M_RB + M_A
%
% INPUTS:
%   p  —  parameter struct from init_params.m
%
% OUTPUT:
%   M  —  6x6 symmetric positive-definite inertia matrix
%
% REFERENCE:
%   Fossen (2011), Equations 3.40–3.44 (M_RB) and 6.42 (M_A)
% =========================================================================

function M = rigid_body_mass_matrix(p)

    m   = p.mass;
    I_b = diag([p.Ixx, p.Iyy, p.Izz]);

    S_rG = [         0,  -p.r_G(3),   p.r_G(2) ;
              p.r_G(3),          0,  -p.r_G(1) ;
             -p.r_G(2),   p.r_G(1),          0 ];

    M_RB = [  m*eye(3),  -m*S_rG ;
              m*S_rG,     I_b    ];

    M_A  = -diag([p.Xudot, p.Yvdot, p.Zwdot, p.Kpdot, p.Mqdot, p.Nrdot]);

    M = M_RB + M_A;

end

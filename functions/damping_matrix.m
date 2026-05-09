% =========================================================================
% damping_matrix.m
% 6x6 Hydrodynamic Damping Matrix  D(nu)
%
% Total damping = linear + quadratic:
%   D(nu)*nu gives (Xv + X|v|v*|v|)*v per channel
%
% INPUTS:
%   nu  —  6x1 velocity vector [u; v; w; p; q; r]
%   p   —  parameter struct from init_params.m
%
% OUTPUT:
%   D   —  6x6 positive-definite damping matrix
%
% REFERENCE:
%   Fossen (2011), Section 6.3
% =========================================================================

function D = damping_matrix(nu, p)

    D_lin  = -diag([p.Xu,              p.Yv,              p.Zw, ...
                    p.Kp,              p.Mq,              p.Nr             ]);

    D_quad = -diag([p.Xuu*abs(nu(1)),  p.Yvv*abs(nu(2)),  p.Zww*abs(nu(3)), ...
                    p.Kpp*abs(nu(4)),  p.Mqq*abs(nu(5)),  p.Nrr*abs(nu(6)) ]);

    D = D_lin + D_quad;

end

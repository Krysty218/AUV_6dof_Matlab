% =========================================================================
% restoring_forces.m
% 6x1 Gravitational and Buoyancy Restoring Force Vector  g(eta)
%
% Combines weight W (acting at r_G) and buoyancy B (acting at r_B),
% projected into the body frame via the current roll and pitch angles.
%
% INPUTS:
%   eta  —  6x1 pose vector [x; y; z; phi; theta; psi]
%   p    —  parameter struct from init_params.m
%
% OUTPUT:
%   gv   —  6x1 restoring force and moment vector [N; N; N; N*m; N*m; N*m]
%
% REFERENCE:
%   Fossen (2011), Equation 6.28
% =========================================================================

function gv = restoring_forces(eta, p)

    phi   = eta(4);
    theta = eta(5);

    W  = p.W;    B  = p.B;
    rG = p.r_G;  rB = p.r_B;

    sphi   = sin(phi);    cphi   = cos(phi);
    stheta = sin(theta);  ctheta = cos(theta);

    gv = [ (W - B) * stheta;
          -(W - B) * ctheta * sphi;
          -(W - B) * ctheta * cphi;
          -(rG(2)*W - rB(2)*B)*ctheta*cphi + (rG(3)*W - rB(3)*B)*ctheta*sphi;
           (rG(3)*W - rB(3)*B)*stheta      + (rG(1)*W - rB(1)*B)*ctheta*cphi;
          -(rG(1)*W - rB(1)*B)*ctheta*sphi - (rG(2)*W - rB(2)*B)*stheta     ];

end

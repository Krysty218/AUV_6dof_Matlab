% =========================================================================
% dynamics.m
% 6-DoF AUV Rigid Body Dynamics — Phase 3
%
% PURPOSE:
%   Compute nu_dot from the full equations of motion (Fossen 2011, Eq. 8.1):
%     M * nu_dot = tau - C(nu)*nu - D(nu)*nu - g(eta)
%
% INPUTS:
%   t    —  current simulation time [s]  (ode45 compatibility; unused)
%   eta  —  6x1 pose vector [x; y; z; phi; theta; psi]
%   nu   —  6x1 velocity vector [u; v; w; p; q; r]
%   p    —  parameter struct from init_params.m
%
% OUTPUT:
%   nu_dot  —  6x1 body-frame acceleration vector
%
% REFERENCE:
%   Fossen (2011), Equation 8.1
% =========================================================================

function nu_dot = dynamics(t, eta, nu, p)   %#ok<INUSL>

    M  = rigid_body_mass_matrix(p);
    C  = coriolis_matrix(nu, p);
    D  = damping_matrix(nu, p);
    gv = restoring_forces(eta, p);

    tau = compute_thrust(p.tau_cmd, p);

    nu_dot = M \ (tau - C*nu - D*nu - gv);

end

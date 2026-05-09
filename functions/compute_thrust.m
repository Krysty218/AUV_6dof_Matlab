% =========================================================================
% compute_thrust.m
% Map Desired Wrench to Achievable Wrench via Thruster Allocation
%
% Steps:
%   1. Compute minimum-norm thruster forces: f = pinv(B) * tau_cmd
%   2. Saturate per thruster:               f = clamp(f, -F_max, F_max)
%   3. Recompute achievable wrench:         tau = B * f
%
% INPUTS:
%   tau_cmd  —  6x1 desired wrench [X; Y; Z; K; M; N] (N and N*m)
%   p        —  parameter struct (uses thruster_pos, thruster_dir, F_max)
%
% OUTPUT:
%   tau  —  6x1 achievable wrench after saturation
% =========================================================================

function tau = compute_thrust(tau_cmd, p)

    [B, B_pinv] = thruster_allocation(p);

    f   = B_pinv * tau_cmd;
    f   = max(-p.F_max, min(p.F_max, f));

    tau = B * f;

end

% =========================================================================
% thruster_allocation.m
% Build 6xN Thruster Allocation Matrix B and its Pseudo-Inverse
%
% tau = B * f,  where f is the Nx1 vector of individual thruster forces.
% Wrench column for thruster i: [d_i; r_i x d_i]
%
% INPUTS:
%   p  —  parameter struct (uses p.thruster_pos 3xN, p.thruster_dir 3xN)
%
% OUTPUTS:
%   B      —  6xN allocation matrix
%   B_pinv —  Nx6 Moore-Penrose pseudo-inverse of B
% =========================================================================

function [B, B_pinv] = thruster_allocation(p)

    n = size(p.thruster_pos, 2);
    B = zeros(6, n);

    for i = 1:n
        d       = p.thruster_dir(:, i);
        r       = p.thruster_pos(:, i);
        B(:, i) = [d; cross(r, d)];
    end

    B_pinv = pinv(B);

end

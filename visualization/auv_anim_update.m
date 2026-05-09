% =========================================================================
% auv_anim_update.m
% Update the AUV body handles to reflect a new pose.
%
% INPUTS:
%   h    — handle struct returned by auv_anim_init
%   eta  — 6×1 pose [x_North; y_East; z_Down; phi; theta; psi]  (NED)
%
% PLOT FRAME:
%   x-axis = East, y-axis = North, z-axis = Depth (ZDir reversed).
%   This function maps NED vectors to plot vectors by swapping the first
%   two components.
%
% Used by: main_phase9.m, auv_animate_step.m
% =========================================================================

function auv_anim_update(h, eta)

    R = rotation_matrix(eta(4), eta(5), eta(6));   % body→NED, ZYX

    % --- Hull ellipsoid ---
    pts_body = [h.Xe_body(:), h.Ye_body(:), h.Ze_body(:)]';   % 3×N
    pts_NED  = R * pts_body;
    N_world  = pts_NED(1, :) + eta(1);
    E_world  = pts_NED(2, :) + eta(2);
    D_world  = pts_NED(3, :) + eta(3);

    set(h.ellipsoid, ...
        'XData', reshape(E_world, size(h.Xe_body)), ...
        'YData', reshape(N_world, size(h.Xe_body)), ...
        'ZData', reshape(D_world, size(h.Xe_body)));

    % --- Body axes ---
    L      = h.axis_len;
    fx_NED = R(:, 1) * L;
    fy_NED = R(:, 2) * L;
    fz_NED = R(:, 3) * L;

    pE = eta(2);  pN = eta(1);  pD = eta(3);

    set(h.quiver_x, 'XData', pE, 'YData', pN, 'ZData', pD, ...
                    'UData', fx_NED(2), 'VData', fx_NED(1), 'WData', fx_NED(3));
    set(h.quiver_y, 'XData', pE, 'YData', pN, 'ZData', pD, ...
                    'UData', fy_NED(2), 'VData', fy_NED(1), 'WData', fy_NED(3));
    set(h.quiver_z, 'XData', pE, 'YData', pN, 'ZData', pD, ...
                    'UData', fz_NED(2), 'VData', fz_NED(1), 'WData', fz_NED(3));
end

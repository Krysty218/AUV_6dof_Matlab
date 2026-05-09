% =========================================================================
% auv_anim_init.m
% Build the surf and quiver handles representing the AUV body in a 3D axes.
%
% INPUTS:
%   ax        — target axes handle
%   p         — AUV parameter struct (uses p.length, p.width, p.height)
%   axis_len  — scalar, body-axis arrow length [m]
%
% OUTPUT:
%   h         — struct of handles + body-frame ellipsoid template:
%                 h.Xe_body / h.Ye_body / h.Ze_body  (body-frame surface points)
%                 h.ellipsoid                       (surf handle)
%                 h.quiver_x / quiver_y / quiver_z  (axis arrows)
%                 h.axis_len                        (cached length)
%
% Used by: main_phase9.m, auv_animate_step.m
% =========================================================================

function h = auv_anim_init(ax, p, axis_len)

    % Body-frame ellipsoid template (centred at body origin)
    [Xe, Ye, Ze] = ellipsoid(0, 0, 0, ...
        p.length/2, p.width/2, p.height/2, 18);
    h.Xe_body  = Xe;
    h.Ye_body  = Ye;
    h.Ze_body  = Ze;
    h.axis_len = axis_len;

    h.ellipsoid = surf(ax, Xe, Ye, Ze, ...
        'FaceColor', [1.0 0.55 0.0], ...
        'EdgeColor', [0.4 0.2 0.0], ...
        'FaceAlpha', 0.55, ...
        'EdgeAlpha', 0.3, ...
        'HandleVisibility', 'off');

    common = {'LineWidth', 3, 'MaxHeadSize', 0.6, 'AutoScale', 'off'};
    h.quiver_x = quiver3(ax, 0, 0, 0, 0, 0, 0, 'Color', 'r', common{:}, ...
                         'DisplayName', 'Body x (forward)');
    h.quiver_y = quiver3(ax, 0, 0, 0, 0, 0, 0, 'Color', 'g', common{:}, ...
                         'DisplayName', 'Body y (starboard)');
    h.quiver_z = quiver3(ax, 0, 0, 0, 0, 0, 0, 'Color', 'b', common{:}, ...
                         'DisplayName', 'Body z (down)');
end

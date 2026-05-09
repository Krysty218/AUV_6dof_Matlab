% =========================================================================
% auv_animate_step.m
% Simulink Interpreted MATLAB Function wrapper for live 3D AUV animation.
%
% INPUT (from Mux):
%   in  — 7×1 = [t; x_North; y_East; z_Down; phi; theta; psi]
%
% OUTPUT:
%   out — scalar 0 (Interpreted MATLAB Function block requires a numeric
%         output; we Terminator it on the model).
%
% SIDE EFFECTS:
%   1. Maintains a persistent figure that is updated each Simulink step.
%   2. If `sim_anim_vid_path` exists in the base workspace, opens a
%      VideoWriter on first call and writes one frame per Simulink tick.
%      The file is finalised by `auv_animate_close.m` (StopFcn callback).
%   3. Calls `pause(SIM_FRAME_DELAY)` each tick so the user can actually see
%      motion (otherwise the simulation finishes in well under a second).
%
% BASE-WORKSPACE INPUTS (all optional):
%   sim_waypoints       3×n_wp planned route (drawn as red dashed)
%   sim_eta_full        6×N    full Phase 7 trajectory (drawn faint)
%   sim_p               AUV parameter struct
%   sim_anim_vid_path   string filepath for video output
%   sim_anim_vid_fps    integer frame rate of the saved video
% =========================================================================

function out = auv_animate_step(in)

    persistent h fig last_t vid call_count

    SIM_FRAME_DELAY = 0.02;   % s — pacing pause; raise for slower playback

    t   = in(1);
    eta = in(2:7);

    % First call OR figure closed OR sim was restarted (t went backwards)
    need_init = isempty(fig) || ~isvalid(fig) || ...
                (~isempty(last_t) && t + 1e-6 < last_t);

    if need_init
        h        = build_animation_figure();
        fig      = h.fig;
        vid      = open_video_writer();
        call_count = 0;
    end

    call_count = call_count + 1;
    if call_count <= 3 || mod(call_count, 100) == 0
        fprintf('  animate call %4d  t=%6.2f  eta=[%.2f %.2f %.2f  %.2f %.2f %.2f]\n', ...
                call_count, t, eta(1), eta(2), eta(3), eta(4), eta(5), eta(6));
    end

    auv_anim_update(h, eta);
    set(h.title, 'String', sprintf( ...
        'Simulink  t = %5.1f s   |   N = %6.2f   E = %6.2f   z = %6.2f m   |   roll = %5.1f°   pitch = %5.1f°   hdg = %5.1f°', ...
        t, eta(1), eta(2), eta(3), ...
        rad2deg(eta(4)), rad2deg(eta(5)), rad2deg(eta(6))));

    drawnow;                  % force render so getframe sees the new pose

    if ~isempty(vid)
        try
            writeVideo(vid, getframe(fig));
        catch ME
            warning('auv_animate_step:videoWrite', ...
                    'Video frame write failed: %s. Disabling capture.', ME.message);
            vid = [];
        end
    end

    pause(SIM_FRAME_DELAY);   % let the user actually see motion

    last_t = t;
    out    = 0;
end

% =========================================================================
%  Local helpers
% =========================================================================

function h = build_animation_figure()
% Build the figure, axes, static elements, and AUV body handles.

    wpts     = try_evalin('sim_waypoints', []);
    eta_full = try_evalin('sim_eta_full', []);
    p        = try_evalin('sim_p', struct('length', 1.5, 'width', 0.3, 'height', 0.3));

    fig = figure('Name', 'Simulink — AUV 3D Animation', ...
                 'Position', [120, 120, 950, 750], 'Color', 'w');
    ax = axes('Parent', fig);
    hold(ax, 'on'); grid(ax, 'on');
    set(ax, 'ZDir', 'reverse');
    xlabel(ax, 'East (m)');
    ylabel(ax, 'North (m)');
    zlabel(ax, 'Depth (m)');
    view(ax, 35, 25);
    daspect(ax, [1 1 1]);

    if ~isempty(eta_full)
        plot3(ax, eta_full(2,:), eta_full(1,:), eta_full(3,:), ...
              'Color', [0.75 0.85 1.0], 'LineWidth', 0.8, ...
              'DisplayName', 'Full path');
    end

    if ~isempty(wpts)
        plot3(ax, wpts(2,:), wpts(1,:), wpts(3,:), ...
              'rs--', 'LineWidth', 1.5, 'MarkerSize', 12, ...
              'MarkerFaceColor', 'r', 'DisplayName', 'Waypoints');
        for i = 1:size(wpts, 2)
            text(ax, wpts(2,i)+0.5, wpts(1,i)+0.5, wpts(3,i), ...
                 sprintf(' WP%d', i), 'FontSize', 11, 'FontWeight', 'bold');
        end
        pad = 5;
        xlim(ax, [min(wpts(2,:))-pad, max(wpts(2,:))+pad]);
        ylim(ax, [min(wpts(1,:))-pad, max(wpts(1,:))+pad]);
        zlim(ax, [min(wpts(3,:))-pad, max(wpts(3,:))+pad]);
    end

    h        = auv_anim_init(ax, p, 1.2);   % returns Xe_body, ellipsoid, quiver_*
    h.fig    = fig;
    h.title  = title(ax, '', 'FontSize', 12);
    legend(ax, 'Location', 'northeast');
end

function vid = open_video_writer()
% Open a VideoWriter if a target path was staged in the base workspace.
% Returns [] if no path was set.

    vid_path = try_evalin('sim_anim_vid_path', '');
    if isempty(vid_path)
        vid = [];
        return;
    end

    fps = try_evalin('sim_anim_vid_fps', 20);

    % Prefer MPEG-4; fall back to Motion JPEG AVI on platforms without it.
    profiles = {VideoWriter.getProfiles().Name};
    if any(strcmp(profiles, 'MPEG-4'))
        vid = VideoWriter(vid_path, 'MPEG-4');
    else
        [pth, name, ~] = fileparts(vid_path);
        vid_path = fullfile(pth, [name '.avi']);
        vid = VideoWriter(vid_path, 'Motion JPEG AVI');
        assignin('base', 'sim_anim_vid_path', vid_path);
    end
    vid.FrameRate = fps;
    open(vid);
    assignin('base', 'sim_anim_vid', vid);
    fprintf('Recording: %s @ %d fps\n', vid_path, fps);
end

function v = try_evalin(name, default_val)
% Read `name` from base workspace, or return default_val if it's missing.
    try
        v = evalin('base', name);
    catch
        v = default_val;
    end
end

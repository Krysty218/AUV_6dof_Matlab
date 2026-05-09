% =========================================================================
% auv_animate_close.m
% Simulink StopFcn callback — finalize the animation video file.
%
% Reads the VideoWriter object from the base workspace variable
% `sim_anim_vid` (created by auv_animate_step.m) and closes it. After
% closing, the variable is cleared from the base workspace.
%
% Wired into the model in build_auv_animation_model.m via:
%   set_param(model, 'StopFcn', 'auv_animate_close');
% =========================================================================

function auv_animate_close()
    try
        vid = evalin('base', 'sim_anim_vid');
        if isa(vid, 'VideoWriter')
            fname = vid.Filename;
            close(vid);
            fprintf('\nVideo saved: %s\n', fname);
        end
        evalin('base', 'clear sim_anim_vid');
    catch
        % no recording was active — nothing to do
    end
end

% =========================================================================
% pid_controller.m
% Discrete-Time PID Controller with Integral Anti-Windup
%
% PURPOSE:
%   Implements a standard discrete PID control law:
%     u(k) = Kp*e(k)  +  Ki*sum(e)*dt  +  Kd*(e(k)-e(k-1))/dt
%
%   This is called once per control time step. The controller state
%   (integral accumulator and previous error) is stored in a struct
%   between calls so that it persists across loop iterations.
%
% INPUTS:
%   error   —  current scalar error: setpoint - measurement
%   pid_s   —  controller state struct with fields:
%                 .integral   : accumulated integral of error
%                 .prev_error : error at the previous time step
%   gains   —  struct with fields:
%                 .Kp     : proportional gain
%                 .Ki     : integral gain
%                 .Kd     : derivative gain
%                 .u_min  : lower output saturation limit
%                 .u_max  : upper output saturation limit
%   dt      —  control time step [s]
%
% OUTPUTS:
%   u_out   —  saturated control output
%   pid_s   —  updated controller state (pass back into next call)
%
% ANTI-WINDUP:
%   Integrator is frozen when the output is saturated AND the new error
%   would deepen the saturation (conditional integration).
%   This prevents the integrator from winding up when actuator limits
%   are reached, which would cause large overshoots on recovery.
%
% USAGE:
%   % Initialise state before the control loop:
%     pid_s.integral   = 0;
%     pid_s.prev_error = 0;
%
%   % Inside the loop at each time step:
%     [tau_z, pid_s] = pid_controller(e_z, pid_s, p.pid_z, dt_ctrl);
%
% REFERENCE:
%   Fossen (2011), Chapter 13 — PID motion control for marine vehicles
% =========================================================================

function [u_out, pid_s] = pid_controller(error, pid_s, gains, dt)

    % ---------------------------------------------------------------
    %  Derivative term — backward difference
    %  Rate of change of the error signal.
    %  For velocity setpoints (inner-loop) Kd is typically set to zero
    %  to avoid amplifying measurement noise on velocity signals.
    % ---------------------------------------------------------------

    deriv = (error - pid_s.prev_error) / dt;

    % ---------------------------------------------------------------
    %  Unsaturated (raw) control output
    %    u_raw = Kp*e  +  Ki*integral  +  Kd*de/dt
    % ---------------------------------------------------------------

    u_raw = gains.Kp * error ...
          + gains.Ki * pid_s.integral ...
          + gains.Kd * deriv;

    % ---------------------------------------------------------------
    %  Output saturation
    %  Clamp to actuator limits. compute_thrust also saturates, but
    %  clamping here keeps the integral from accumulating beyond what
    %  the actuators can physically deliver.
    % ---------------------------------------------------------------

    u_out = max(gains.u_min, min(gains.u_max, u_raw));

    % ---------------------------------------------------------------
    %  Conditional integration (anti-windup)
    %  Only integrate if we are NOT in a saturated state that the new
    %  error would worsen. Specifically, freeze integration when:
    %    - output hit the upper limit  AND  error is positive (pushing higher)
    %    - output hit the lower limit  AND  error is negative (pushing lower)
    %
    %  This is the simplest and most transparent anti-windup method.
    % ---------------------------------------------------------------

    at_upper = (u_out >= gains.u_max) && (error > 0);
    at_lower = (u_out <= gains.u_min) && (error < 0);

    if ~at_upper && ~at_lower
        pid_s.integral = pid_s.integral + error * dt;
    end

    % ---------------------------------------------------------------
    %  Update previous-error register for next derivative calculation
    % ---------------------------------------------------------------

    pid_s.prev_error = error;

end

% =========================================================================
% auv_ode.m
% Combined 6-DoF AUV State Derivative Function for ode45
%
% PURPOSE:
%   Provide a single ODE function that ode45 (or other MATLAB ODE solvers)
%   can call at each time step to get the full 12-dimensional state derivative.
%
%   This is the standard form required by MATLAB's ode45:
%     [t, state] = ode45(@(t,s) auv_ode(t,s,p), t_span, state0);
%
%   The combined state vector is:
%     state = [eta; nu]   (12x1)
%     eta = [x; y; z; phi; theta; psi]    positions and Euler angles
%     nu  = [u; v; w; p; q; r]            body-frame velocities
%
%   The combined derivative is:
%     state_dot = [eta_dot; nu_dot]   (12x1)
%     eta_dot = kinematics(eta, nu)   = J(eta) * nu
%     nu_dot  = dynamics(t, eta, nu, p) = zeros(6,1) in Phase 1 and 2
%
% INPUTS:
%   t      —  current time [s]  (passed by ode45, needed for non-autonomous systems)
%   state  —  12x1 combined state vector [eta; nu]
%   p      —  parameter struct from init_params.m
%
% OUTPUT:
%   state_dot  —  12x1 combined state derivative [eta_dot; nu_dot]
%
% USAGE:
%   % Define initial combined state
%   state0 = [eta0; nu0];
%
%   % Set time span
%   t_span = [0, 30];
%
%   % Run ode45 (p is passed via anonymous function closure)
%   [t_out, state_out] = ode45(@(t, s) auv_ode(t, s, p), t_span, state0);
%
%   % Extract results
%   eta_history = state_out(:, 1:6)';    % 6 x N  (transpose for column-per-DoF)
%   nu_history  = state_out(:, 7:12)';   % 6 x N
%
% WHY ode45 OVER EULER INTEGRATION?
%   Phase 1 used explicit (Forward) Euler integration:
%     state(k+1) = state(k) + dt * state_dot(k)
%   This is a 1st-order method — its local error is O(dt^2) per step.
%
%   ode45 uses the Dormand-Prince Runge-Kutta 4(5) method:
%     - 4th-order accurate with 5th-order error estimator
%     - Adaptive step size: the solver automatically shortens the step
%       when the solution changes rapidly and lengthens it when smooth
%     - Much more accurate for curved trajectories with the same effort
%     - Output is dense (can specify exact output times with t_span)
%
%   For Phase 2 kinematics (constant velocity), both methods give very
%   similar results. The difference becomes important in Phase 3 when
%   forces cause rapidly changing accelerations.
%
% DEPENDENCIES:
%   kinematics.m   — computes eta_dot
%   dynamics.m     — computes nu_dot
% =========================================================================

function state_dot = auv_ode(t, state, p)

    % ---------------------------------------------------------------------
    %  Unpack the 12x1 combined state vector
    % ---------------------------------------------------------------------

    eta = state(1:6);    % pose:     [x; y; z; phi; theta; psi]
    nu  = state(7:12);   % velocity: [u; v; w; p; q; r]

    % ---------------------------------------------------------------------
    %  Euler angle normalisation
    %  phi and psi are periodic — wrap to (-π, π] so sin/cos stay correct
    %  and the displayed angles don't accumulate without bound.
    %  theta is limited to ±85° (soft wall): beyond this the Euler ZYX
    %  representation is near-singular and the scenario is unphysical for
    %  a horizontal-cruise AUV.
    % ---------------------------------------------------------------------

    eta(4) = wrapToPi(eta(4));              % phi  ∈ (-π, π]
    eta(6) = wrapToPi(eta(6));              % psi  ∈ (-π, π]
    THETA_LIM = pi/2 - deg2rad(5);         % 85 deg hard limit
    eta(5) = max(-THETA_LIM, min(THETA_LIM, eta(5)));

    % ---------------------------------------------------------------------
    %  Kinematic derivative:  eta_dot = J(eta) * nu
    %
    %  Converts body-frame velocity to inertial-frame rate of change.
    %  This is where orientation (phi, theta, psi) matters.
    % ---------------------------------------------------------------------

    eta_dot = kinematics(eta, nu);

    % ---------------------------------------------------------------------
    %  Dynamic derivative:  nu_dot = M^{-1} * (tau - C*nu - D*nu - g)
    %
    %  Phase 1 and 2: returns zeros (constant velocity, no forces).
    %  Phase 3 onwards: will implement the full equation of motion.
    % ---------------------------------------------------------------------

    nu_dot = dynamics(t, eta, nu, p);

    % ---------------------------------------------------------------------
    %  Pack derivatives back into a single 12x1 column vector
    % ---------------------------------------------------------------------

    state_dot = [eta_dot; nu_dot];

end

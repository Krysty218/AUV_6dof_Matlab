% =========================================================================
% init_params.m
% AUV Parameter Initialization Script
%
% PURPOSE:
%   Define all physical and simulation parameters for the 6-DoF AUV.
%   Parameters are stored in a struct 'p' to keep the workspace clean
%   and to make passing parameters to functions simple.
%
% OUTPUT:
%   p  -  struct containing all AUV parameters, organized by category
%
% USAGE:
%   Run this script from main.m (or directly) before any simulation.
%   After running, 'p' is available in the base workspace.
%
% REFERENCE:
%   Fossen, T.I. (2011). Handbook of Marine Craft Hydrodynamics and
%   Motion Control. Wiley.
%
% CONVENTIONS:
%   - NED (North-East-Down) inertial frame
%   - Body frame: x = forward (surge), y = starboard (sway), z = down (heave)
%   - All angles in radians
%   - All forces in Newtons, moments in Newton-metres
% =========================================================================

fprintf('Loading AUV parameters...\n');

% -------------------------------------------------------------------------
%  SECTION 1: Physical Properties
%  These describe the vehicle geometry and mass distribution.
% -------------------------------------------------------------------------

p.mass   = 30;      % kg  — total vehicle mass (hull + internal components)
p.length = 1.5;     % m   — vehicle length (bow to stern)
p.width  = 0.3;     % m   — vehicle width (diameter for cylindrical hull)
p.height = 0.3;     % m   — vehicle height

% -------------------------------------------------------------------------
%  SECTION 2: Inertia Tensor (Rigid Body)
%
%  For a uniform cylinder:
%    Ixx ~ (1/12)*m*(3r^2 + l^2) evaluated differently due to hollow structure
%    Iyy = Izz ~ (1/12)*m*(3r^2 + l^2) — large because mass extends along length
%
%  We assume a diagonal inertia tensor (port-starboard and top-bottom symmetry).
%  Off-diagonal (product of inertia) terms are zero for a symmetric vehicle.
% -------------------------------------------------------------------------

p.Ixx = 0.177;   % kg*m^2 — roll inertia  (small: thin cross-section)
p.Iyy = 3.45;    % kg*m^2 — pitch inertia (large: long vehicle)
p.Izz = 3.45;    % kg*m^2 — yaw inertia   (same as pitch for axisymmetric hull)
p.Ixy = 0;       % kg*m^2 — product of inertia (zero by symmetry)
p.Ixz = 0;       % kg*m^2 — product of inertia (zero by symmetry)
p.Iyz = 0;       % kg*m^2 — product of inertia (zero by symmetry)

% -------------------------------------------------------------------------
%  SECTION 3: Center of Gravity (CG) and Center of Buoyancy (CB)
%
%  In the body frame (x forward, y starboard, z down):
%    - CG is slightly BELOW the geometric center for stability.
%      Positive z (downward) means CG is below the waterline center.
%    - CB is slightly ABOVE the geometric center (buoyancy acts upward).
%      Negative z means CB is above (upward in NED convention).
%
%  This arrangement creates a METACENTRIC RIGHTING MOMENT:
%  if the vehicle rolls/pitches, gravity and buoyancy create a restoring
%  moment that pushes it back to level — like a pendulum.
% -------------------------------------------------------------------------

p.r_G = [0;  0;  0.02];   % m — center of gravity in body frame [x; y; z]
p.r_B = [0;  0; -0.02];   % m — center of buoyancy in body frame [x; y; z]

% -------------------------------------------------------------------------
%  SECTION 4: Gravitational and Buoyancy Forces
%
%  Weight:    W = m * g  (acts downward at CG)
%  Buoyancy:  B = rho * g * Volume  (acts upward at CB)
%
%  Here we set B = 1.01 * W (1% positive buoyancy) — a common AUV design
%  choice so the vehicle floats to the surface if power is lost.
% -------------------------------------------------------------------------

p.g   = 9.81;              % m/s^2 — gravitational acceleration
p.rho = 1025;              % kg/m^3 — seawater density (saltwater ~1025, freshwater ~1000)
p.W   = p.mass * p.g;      % N — weight force
p.B   = p.W * 1.01;        % N — buoyancy force (1% positive buoyancy)

% -------------------------------------------------------------------------
%  SECTION 5: Added Mass Coefficients
%
%  When an underwater vehicle accelerates, it must also accelerate a
%  volume of surrounding water. This requires extra force — modeled as
%  "added mass" terms that augment the vehicle's inertia.
%
%  Physical intuition:
%    - Axial (surge) added mass is SMALL (~5% of mass): the water easily
%      flows around the streamlined nose of the AUV.
%    - Lateral (sway/heave) added mass is LARGE (~100% of mass): the flat
%      sides of the hull must push a wide column of water sideways.
%
%  Fossen's convention: these coefficients are NEGATIVE (the derivative
%  of force with respect to acceleration, which is negative by physics).
%  The added mass matrix M_A uses these negated: M_A = -diag([Xudot,...])
%
%  These are RESERVED for Phase 3 (dynamics). Stored here for completeness.
% -------------------------------------------------------------------------

p.Xudot = -0.5  * p.mass;   % kg       — surge added mass
p.Yvdot = -30.0;             % kg       — sway added mass (large for cylinder)
p.Zwdot = -30.0;             % kg       — heave added mass
p.Kpdot = -0.05 * p.Ixx;    % kg*m^2   — roll added inertia
p.Mqdot = -0.5  * p.Iyy;    % kg*m^2   — pitch added inertia
p.Nrdot = -0.5  * p.Izz;    % kg*m^2   — yaw added inertia

% -------------------------------------------------------------------------
%  SECTION 6: Linear Hydrodynamic Damping Coefficients
%
%  Damping forces oppose motion and are proportional to velocity (linear)
%  or velocity-squared (quadratic). For low-speed AUVs, linear damping
%  often dominates.
%
%  Convention (Fossen): derivatives of force with respect to velocity.
%    Xu = dX/du < 0  means surge damping force opposes surge velocity.
%
%  These are RESERVED for Phase 3 and 4. Stored here for completeness.
% -------------------------------------------------------------------------

p.Xu = -10;   % N/(m/s)   — linear surge damping
p.Yv = -20;   % N/(m/s)   — linear sway damping
p.Zw = -20;   % N/(m/s)   — linear heave damping
p.Kp =  -3;   % N*m/s     — linear roll damping
p.Mq =  -5;   % N*m/s     — linear pitch damping
p.Nr =  -5;   % N*m/s     — linear yaw damping

% -------------------------------------------------------------------------
%  SECTION 7: Quadratic Hydrodynamic Damping Coefficients
%
%  At higher speeds drag grows as v^2. Total damping force per DOF:
%    F_damp = Xv*v + X|v|v*|v|*v
%  Convention: negative (force opposes motion). Typical AUV values.
% -------------------------------------------------------------------------

p.Xuu = -18;   % N/(m/s)^2     — quadratic surge drag
p.Yvv = -50;   % N/(m/s)^2     — quadratic sway drag
p.Zww = -50;   % N/(m/s)^2     — quadratic heave drag
p.Kpp =  -6;   % N*m/(rad/s)^2 — quadratic roll drag
p.Mqq = -10;   % N*m/(rad/s)^2 — quadratic pitch drag
p.Nrr = -10;   % N*m/(rad/s)^2 — quadratic yaw drag

% -------------------------------------------------------------------------
%  SECTION 8: Simulation Settings
% -------------------------------------------------------------------------

p.t_start = 0;      % s   — simulation start time
p.t_end   = 30;     % s   — simulation end time
p.dt      = 0.01;   % s   — integration time step (100 Hz update rate)

% -------------------------------------------------------------------------
%  SECTION 9: Thruster Configuration
%
%  4-thruster arrangement (body frame, positions relative to CoG):
%    T1 — port-aft  horizontal  (surge + yaw+)
%    T2 — stbd-aft  horizontal  (surge + yaw-)
%    T3 — fore      vertical    (heave + pitch-)
%    T4 — aft       vertical    (heave + pitch+)
%
%  thruster_allocation.m builds B (6x4) from these fields.
%  compute_thrust.m applies pinv(B) + per-thruster saturation.
% -------------------------------------------------------------------------

p.thruster_pos = [[-0.5; -0.15; 0], [-0.5; 0.15; 0], [0.4; 0; 0], [-0.4; 0; 0]];
p.thruster_dir = [[1; 0; 0], [1; 0; 0], [0; 0; 1], [0; 0; 1]];
p.F_max   = 50;          % N     — max thrust per thruster
p.tau_cmd = zeros(6, 1); % N/N*m — desired wrench; set by caller before ode45

% -------------------------------------------------------------------------
%  SECTION 10: PID Controller Gains  (Phase 6)
%
%  Three independent PID loops — one per controlled degree of freedom:
%
%    1. DEPTH  (z, heave position)   →  tau_Z command  (N)
%    2. HEADING (psi, yaw angle)     →  tau_N command  (N*m)
%    3. SURGE  (u, surge velocity)   →  tau_X command  (N)
%
%  Gains derived from linearised plant models (Butterworth pole placement):
%
%  Depth plant (2nd-order position):
%    G_z(s) = 1 / (m_eff_Z * s^2 + |Zw| * s)
%    m_eff_Z = mass - Zwdot = 30 + 30 = 60 kg
%    Butterworth ωn = 0.5 rad/s  →  rise time ≈ 4 s
%
%  Heading plant (2nd-order angle):
%    G_ψ(s) = 1 / (Iz_eff * s^2 + |Nr| * s)
%    Iz_eff  = Izz - Nrdot = 3.45 + 1.725 = 5.175 kg·m²
%    Butterworth ωn = 1.0 rad/s  →  rise time ≈ 2 s
%
%  Surge plant (1st-order velocity):
%    G_u(s) = 1 / (m_eff_X * s + |Xu|)
%    m_eff_X = mass - Xudot = 30 + 15 = 45 kg
%    Butterworth ωn = 0.5 rad/s  →  rise time ≈ 2 s
% -------------------------------------------------------------------------

% --- Depth (z) PID --- output = tau_Z [N] ---
p.pid_z.Kp    =  30;    % N/m          — proportional gain
p.pid_z.Ki    =   7.5;  % N/(m*s)      — integral gain  (offsets W-B buoyancy bias)
p.pid_z.Kd    =  40;    % N*s/m        — derivative gain (damps heave oscillation)
p.pid_z.u_min = -100;   % N            — lower saturation (2 × 50 N thrusters)
p.pid_z.u_max =  100;   % N            — upper saturation

% --- Heading (psi) PID --- output = tau_N [N*m] ---
p.pid_psi.Kp    =  10;  % N*m/rad      — proportional gain
p.pid_psi.Ki    =   5;  % N*m/(rad*s)  — integral gain
p.pid_psi.Kd    =   5;  % N*m*s/rad    — derivative gain
p.pid_psi.u_min = -15;  % N*m          — yaw moment limit (lever arm 0.15 m × 2 × 50 N)
p.pid_psi.u_max =  15;  % N*m

% --- Pitch (theta) PID --- output = tau_M [N*m] ---
% Pitch plant: G_theta(s) = 1 / (Iy_eff * s^2 + |Mq| * s)
%   Iy_eff = Iyy - Mqdot = 3.45 + 1.725 = 5.175 kg·m²    (same as heading)
%   Butterworth ωn = 1.0 rad/s
% Required because surge thrust at body z=0 couples into pitch via the
% CG offset (r_G = [0;0;0.02]) through the M_RB off-diagonal block.
% Without this loop, even modest surge causes uncontrolled pitch divergence.
p.pid_pitch.Kp    =   5;   % N*m/rad
p.pid_pitch.Ki    =   1;   % N*m/(rad*s)
p.pid_pitch.Kd    =   5;   % N*m*s/rad   (raised from 2.5 — kills the corkscrew oscillation)
p.pid_pitch.u_min = -10;   % N*m   (T3/T4 differential lever arm 0.4 m;
p.pid_pitch.u_max =  10;   % N*m    leaves headroom for tau_Z on shared thrusters)

% --- Surge velocity (u) PID --- output = tau_X [N] ---
p.pid_u.Kp    =  22;    % N/(m/s)      — proportional gain
p.pid_u.Ki    =  10;    % N/(m/s*s)    — integral gain (overcomes quadratic drag bias)
p.pid_u.Kd    =   0;    % N*s^2/m      — zero derivative (avoids noise on velocity signal)
p.pid_u.u_min = -100;   % N
p.pid_u.u_max =  100;   % N

% -------------------------------------------------------------------------
%  CONFIRMATION OUTPUT
% -------------------------------------------------------------------------

fprintf('  Vehicle mass        : %.1f kg\n',   p.mass);
fprintf('  Vehicle length      : %.2f m\n',    p.length);
fprintf('  Weight              : %.2f N\n',    p.W);
fprintf('  Buoyancy            : %.2f N\n',    p.B);
fprintf('  Sim duration        : %.0f s at %.0f Hz\n', p.t_end, 1/p.dt);
fprintf('AUV parameters loaded successfully.\n\n');

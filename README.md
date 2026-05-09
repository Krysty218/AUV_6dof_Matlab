# 6-DoF Autonomous Underwater Vehicle Simulation

A MATLAB / Simulink simulation framework for a 6-degree-of-freedom AUV,
built incrementally across 11 phases. All conventions follow Fossen (2011),
*Handbook of Marine Craft Hydrodynamics and Motion Control*.

## Conventions

- NED inertial frame: x = North, y = East, z = Down
- Body frame: x = forward (surge), y = starboard (sway), z = down (heave)
- ZYX Euler angles
- State: `eta = [x; y; z; phi; theta; psi]`
- Velocity: `nu = [u; v; w; p; q; r]`
- **Project-specific:** `z` negative = deeper (inverted from standard NED).
  This is consistent throughout dynamics, restoring forces, and the depth PID.

## Phase Status

| Phase | Description | Entry point | State |
|-------|-------------|-------------|-------|
| 1 | Project structure, kinematics | `main.m` | done |
| 2 | ode45 + programmatic Simulink model | `main_phase2.m` | done |
| 3 | Full dynamic model (M, C, D, g) | `main_phase3.m` | done |
| 4 | Quadratic drag + free-decay validation | `main_phase4.m` | done |
| 5 | Thruster allocation + saturation | `main_phase5.m` | done |
| 6 | PID control (depth, heading, surge, pitch) | `main_phase6.m` | done |
| 7 | Pure Pursuit waypoint navigation | `main_phase7.m` | done |
| 8 | Ocean current disturbances | — | deferred |
| 9 | 3D animation (MATLAB + Simulink) | `main_phase9.m`, `scripts/run_simulink_animation.m` | done |
| 10 | Performance analysis | — | pending |
| 11 | Optional extensions (EKF, RL, etc.) | — | pending |

## Quick Start

In MATLAB, from `auv_project/`:

```matlab
% Run the full Phase 7 mission (Pure Pursuit + 4 waypoints)
main_phase7

% Render a GIF animation from the recorded run
main_phase9

% Or: Simulink-driven animation that saves MP4
addpath scripts
run_simulink_animation
```

Each `main_phaseN.m` writes its plots to `plots/phaseN/` and its data to
`data/phaseN_simulation.mat`.

## Directory Structure

```
auv_project/
├── main_phaseN.m            entry point per phase
├── test_yaw_dynamics.m      subsystem isolation diagnostic
├── PROJECT_CONTEXT.md       running phase-by-phase notes
├── README.md                this file
├── CLAUDE.md                agent context (auto-generated)
├── .gitignore
├── scripts/                 init_params, build/run helpers
│   ├── init_params.m
│   ├── build_auv_kinematics_model.m
│   ├── build_auv_animation_model.m
│   ├── run_simulink_comparison.m
│   └── run_simulink_animation.m
├── functions/               dynamics & kinematics primitives
│   ├── rotation_matrix.m, euler_transform.m, kinematics.m
│   ├── rigid_body_mass_matrix.m, coriolis_matrix.m
│   ├── damping_matrix.m, restoring_forces.m
│   ├── thruster_allocation.m, compute_thrust.m
│   ├── dynamics.m, auv_ode.m
│   ├── auv_animate_step.m, auv_animate_close.m
│   └── kinematics_simulink_fcn.m
├── controllers/             closed-loop control laws
│   ├── pid_controller.m
│   ├── los_guidance.m
│   └── pure_pursuit_guidance.m
├── visualization/           3D animation helpers (shared MATLAB ↔ Simulink)
│   ├── auv_anim_init.m
│   └── auv_anim_update.m
├── simulink_models/         programmatically-built .slx files
│   ├── auv_kinematics.slx
│   └── auv_animation.slx
├── plots/                   plot outputs, organised by phase
│   ├── phase1/ … phase9/
│   └── diagnostics/         test_yaw_dynamics output
└── data/                    *.mat per-phase simulation outputs
```

## Diagnostic Tools

- **`test_yaw_dynamics.m`** — runs two scenarios (no surge / with surge)
  with constant setpoints and compares them. Used to localize the
  surge → pitch coupling that motivated adding a pitch PID in Phase 7.

## Key Design Decisions

- **Pitch PID added in Phase 7.** Surge thrust is applied at body z=0
  while the CG offset is `r_G = [0; 0; 0.02]`. The M_RB off-diagonal
  block couples surge acceleration into pitch acceleration. Without a
  pitch loop the vehicle tumbles uncontrollably under any forward motion.
  Diagnosed via `test_yaw_dynamics.m`.
- **Pure Pursuit over LOS** for waypoint guidance: smoother heading
  commands at switches, no aggressive corner-cutting. Implemented in
  `controllers/pure_pursuit_guidance.m`.
- **Surge gating during turns:** cruise speed drops from 1.0 m/s to
  0.5 m/s when `|heading error|` exceeds 30° to keep yaw moment from
  saturating against high yaw inertia.
- **Look-ahead distance = 8 m** — chosen empirically as a sweet spot
  between tight track-following and smooth corner geometry.
- **Programmatic Simulink builds.** Every `.slx` is built from a script
  in `scripts/`. Only `Interpreted MATLAB Function` blocks are used for
  custom MATLAB hooks — `S-Function` and `MATLAB Function` blocks proved
  unreliable across Simulink versions during Phase 2.

## Reproducibility

To regenerate every artifact from scratch:

```matlab
main_phase1     % …or main.m
main_phase2; build_auv_kinematics_model; run_simulink_comparison
main_phase3
main_phase4
main_phase5
main_phase6
main_phase7
main_phase9
run_simulink_animation
```

`init_params.m` is auto-loaded by every `main_*.m`, so runs are
self-contained.

## Reference

Fossen, T.I. (2011). *Handbook of Marine Craft Hydrodynamics and Motion
Control*. Wiley.

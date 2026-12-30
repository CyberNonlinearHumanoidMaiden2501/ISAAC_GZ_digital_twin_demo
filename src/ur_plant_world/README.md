# ur_plant_world

Gazebo Harmonic worlds and gz-sim system plugins for the UR plant simulation
(see `docs/plan_realistic_ur_plant.md` and `docs/plan_stage2_realism.md` in
the workspace root).

## Worlds

- `worlds/ur_plant_world.sdf` — pinned DART physics (0.1 ms step, RTF 0.5,
  10 kHz update rate — the PWM switching frequency, 2026-12-10), ground
  plane + sun, plus the sensor systems the
  plant description needs (`gz-sim-imu-system`, `gz-sim-forcetorque-system`).
  Added in Stage 1.

## Plugins

- `actuator_dynamics` (`ur_plant_world::ActuatorDynamics`, lib
  `ur_plant_world_actuator_dynamics`) — the L2 actuator cascade, ported from
  the Octave reference in `octave/actuator/` (Stage 2, steps 2.1–2.3). Per
  joint:

  - PMSM d-q electrical stage — PI current loop with decoupling and a
    one-sample compute delay, back-EMF, the V_dc/√3 voltage ceiling,
  - inverter — dead-time offset in d-q, one shared 48 V bus with the 55 V
    regen clamp (C56A),
  - current measurement — midpoint-sampled average + 12-bit ADC + bias
    (optional statistics-correct ripple injection),
  - two-mass flexspline — rotor ODE plus the stiffening spring
    k(φ) = k₀·φ + k₂·φ³, Gnad joint friction in physical Nm, a Stribeck
    stiction stick regime, and NaN/non-finite guards.

  The plugin integrates once per world step — the world runs at the PWM
  switching frequency (10 kHz, 2026-12-10), so each PreUpdate performs one
  100 µs electrical + rotor step (the earlier 1 kHz world + 10 internal
  sub-steps is gone) and exchanges the resolved joint torque with DART at
  that rate — DART owns the link side (inertia, gravity, contacts). It is
  model-attached (gz_ros2_control was removed in the true fix), so
  PreUpdate sees the freshest effort command and overwrites
  `JointForceCmd` with the resolved torque.

  Parameters come from the `actuator:` table in
  `ur_plant_description/config/plant_config.yaml` (found via the ament
  index); the URDF `<actuator_model>` element takes precedence over the
  yaml `model:` field. `l1` (two-mass, no electrical stage) and `l0`
  (passthrough) remain config fallbacks; all six joints run L2 (the wrists
  returned to L2 on 2026-12-11; the per-joint `model:` override stays
  available).

  Gazebo topics (10 kHz, under `/plant/actuator/`, bridged to ROS by
  `ur_plant_bringup/config/bridges.yaml`):

  | Topic | Type | Content |
  |---|---|---|
  | `<joint>/motor_current` | Vector3d | x = i_d, y = i_q (measured: ADC + bias) |
  | `<joint>/torque` | Vector3d | x = τ_em, y = τ_fs, z = resolved joint torque |
  | `<joint>/windup` | Double | flexspline windup φ |
  | `<joint>/motor_velocity` | Double | rotor speed ω_m |
  | `<joint>/joint_position` | Double | joint-side position, ECM truth (true-fix T1) |
  | `<joint>/joint_velocity` | Double | joint-side velocity, EMA-differentiated from ECM position (T6.1) |
  | `bus_voltage` | Double | shared DC bus V_dc |
  | `<joint>/motor_torque_override` (sub) | Double | commanded **motor-shaft** torque (servo output, Nm) / open-loop hook — NaN = fall back to `JointForceCmd` (joint-side, reflected `/N`); `l0` applies the motor command through an ideal gear (`* N`); bridged to ROS as `<joint>/motor_torque_command` |

- `fault_injection` — **planned, not yet implemented** (Stage 2, step 3):
  mechanical/electrical faults (`gearbox_wear`, `joint_jam`, `brake_drag`,
  `torque_derate`, `payload_misconfig`, `collision_push`, `voltage_sag`,
  `joint_overheat`) injectable at runtime through a
  `/plant/mechanical_faults` service (`SetFault.srv`, each fault carrying a
  `severity` field). The voltage-sag and current-limit hooks it needs are
  already config-exposed on the actuator.

## True-fix status (in-plant servo)

- **Done (T1, 2026-11-29):** the plugin publishes
  `/plant/actuator/<joint>/joint_position` and `joint_velocity` at the
  world rate (10 kHz since 2026-12-10) in
  every actuator model — the feedback the in-plant `plant_servo` node
  consumes. Originally verified at 1000 Hz, 2026-11-29.
- **Done (T2, 2026-11-30):** `plant_servo` (now in `ur_plant_controller` since
  2026-12-14) runs in
  monitor mode alongside gz_ros2_control — debug `/plant/servo/joint_states`
  at 500 Hz (matches the JSB stream), `/plant/servo/controller_state` at
  100 Hz, NaN effort passthrough. Gate-verified; hop latency mean 1.0 ms.
- **Done (T3, 2026-12-02):** the servo runs active and gz_ros2_control is
  deleted entirely (URDF block, spawners, controllers yaml); the plant
  starts at the all-zero pose by design (no initial-pose reset) — see the
  true-fix section of `docs/plan_stage2_realism.md`.

## Environment hooks

Sourcing the workspace prepends `GZ_SIM_RESOURCE_PATH` (the `worlds/`
directory) and `GZ_SIM_SYSTEM_PLUGIN_PATH` (the plugin library directory).

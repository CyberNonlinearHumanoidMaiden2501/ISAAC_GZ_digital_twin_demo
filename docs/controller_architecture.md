# Robot servo architecture — the servo / plant split

> Status: design note, rev 2026-12-14. Scope narrowed to the **robot-side
> servo** and the **joint / drive** model — the two layers we build.
> MoveIt and the UR driver (the trajectory controller, the hardware
> interface and the RTDE transport) are established upstream packages and
> are taken as given; only the boundary they present is fixed here.
>
> Supersedes the motor-side velocity-damping proposal in
> [`handoff_2026-12-12.md`](handoff_2026-12-12.md) §4, which modeled the
> real UR servo as a motor-side velocity loop. The documented UR design
> is torque-based. Working plan:
> [`plan_stage2_realism.md`](plan_stage2_realism.md); history:
> [`wrist_joint_saga.md`](wrist_joint_saga.md).
>
> This note is deliberately architectural: it fixes **what belongs where**
> and **what flows between the layers**. Gains, parameters, rates, topic
> names and code live in the plan and the implementation.

## 1. Scope and the boundary

The real external-control stack has established layers above the joints:
MoveIt plans a timed joint trajectory; the driver's trajectory controller
interpolates it, applies tolerances and speed scaling; the driver streams
**joint positions** to the robot at the servo rate (the `servoj` interface,
500 Hz on e-Series). The robot's servo then does the actual joint control.

We reproduce the last two layers only:

- **Robot servo** — a ROS 2 node on the robot side (`ur_plant_controller`).
  It consumes the position setpoint stream and the joint / motor state, and
  produces a **motor torque reference**.
- **Joint / drive** — the actuator plugin. It owns the current loop, the
  inverter and bus, the motor, the rotor and the flexspline.

The boundary is exactly where the real one is: **joint positions in,
motor torque out**. The servo receives no action goal, no trajectory and
no velocity/acceleration references — only the 500 Hz position stream.
Everything above that boundary is out of scope here.

## 2. Why this structure

- **UR's own torque-control patent application** (Danish App.
  PA/2019/00470, applicant Universal Robots A/S), reproduced as Appendix B
  of the Madsen thesis in `sources/literature/`: the robot controller
  holds a motion planner, an adaptive friction module, a transmission
  torque module, a feed-forward controller, a torque-feedback controller,
  a motion-feedback controller and the motor current controller. The
  controller's output is a desired **motor torque**; the innermost loop is
  the current loop.
- **The UR5e control paper** in the same thesis (Madsen, Rosenlund,
  Brandt et al., *Mechanism and Machine Theory* 155 (2021) 104109)
  describes the implemented law as **computed-torque control with adaptive
  feedforward friction compensation**, validated on the UR5e. Feedforward
  and PID feedback are combined, with the feedback gains scaled by the
  inertia matrix.
- **The external interface is position-only.** The driver sends `servoj`
  setpoints, not velocities or torques, so the servo must construct its
  own smooth reference and its derivatives. That is the job of the
  reference filter (the `lookahead_time` / `gain` pair the driver can set);
  it is not a planner and it does not re-plan the trajectory.
- **Open-source practice corroborates the split**: `ros2_control`
  controllers run outside the hardware component and the drive owns the
  inner loops; Franka's control unit runs the joint controller and sends
  torques to the joints. The velocity loop does not appear in the
  documented UR design — the motor encoder is used for commutation,
  measurement and the alternative torque estimate.

Provenance: the patent and the paper are UR-authored evidence of the
control *structure*; they are not a product specification, and the exact
production implementation is not published. What follows is the structure
we adopt, not a claim about UR's source code.

## 3. System diagram

```
         upstream: MoveIt + driver (established, out of scope)
                        │  servoj: q_d[6] @ 500 Hz (positions only)
┌───────────────────────▼──────────────────────────────────────────────┐
│  ROBOT SERVO  (ROS 2 node)                                           │
│                                                                      │
│   reference filter  (lookahead + gain → q_ref, q̇_ref, q̈_ref)       │
│   inverse-dynamics + friction feedforward                            │
│   transmission-torque estimate ──► torque feedback                   │
│   motion feedback                                                    │
│                                                                      │
│   output: motor torque reference                                     │
└───────────────────────┬──────────────────────────────────────────────┘
                        │  motor torque reference
┌───────────────────────▼──────────────────────────────────────────────┐
│  JOINT / DRIVE  (actuator plugin)                                    │
│                                                                      │
│   current loop ─► inverter/bus ─► PMSM ─► rotor ─► flexspline ─► link│
│                                                                      │
│   measurements: encoders, current, bus, temperature                  │
└───────────────────────┬──────────────────────────────────────────────┘
                        │
                        └──────────► back to the servo
```

Read the servo as three contributions summed in series: the reference
filter produces a smooth C² reference from the position stream; the
feedforward produces the desired transmission torque for that reference;
the torque feedback corrects it against the estimated transmission torque;
the motion feedback trims the result. The joint turns the resulting motor
torque into a joint torque through the current loop, the motor and the
flexspline.

## 4. The servo blocks

- **Reference filter.** Turns the 500 Hz position stream into a C²
  reference `(q_ref, q̇_ref, q̈_ref)`. This is where `lookahead_time` and
  `gain` act: a short lookahead buffer plus smoothing, so a stream of
  positions yields usable derivatives. It is not a planner — it does not
  change the shape of the motion, only renders it differentiable.
- **Inverse-dynamics feedforward.** Evaluates the robot's dynamic model
  at the reference — inertia, Coriolis/centripetal, gravity — and sums it
  with the friction estimate from the friction observer to form the
  desired transmission torque. This is the block that carries the load, so
  the feedback loops only have to correct model error. It is evaluated at
  the reference, not at the measured state (the patent's desired motion).
- **Friction observer.** Produces the friction estimate that the
  feedforward sums in — the observer estimates, the feedforward
  aggregates, so the term is added exactly once. Its defining property is
  that it is allowed to adapt online: friction changes with wear and
  temperature, so a time-invariant table is a starting point, not the
  design.
- **Transmission-torque estimate.** Reconstructs the torque through the
  gearbox from the compliance model and the two encoders (motor and
  output). It is the servo's belief, computed with the servo's stiffness
  model — not a value read from the plant.
- **Torque feedback.** Corrects the desired transmission torque against
  the estimate. This is the damping path: it acts on the torque through
  the flexspline, which is what a real controller can observe and what our
  joint-side position loop could not.
- **Motion feedback.** Position/velocity correction on the joint (or
  motor) state, with gains scaled by the inertia estimate. It trims the
  feedforward; it does not carry the load and it is not the element that
  holds a gravity-loaded joint at rest.

## 5. The joint / drive blocks

Unchanged from the L2 plant: current loop, inverter and DC bus, PMSM,
rotor, flexspline, joint-side friction, link. The joint exposes the
measurements the servo needs — motor and output position, motor and joint
velocity, current, bus voltage, temperature. It does not accept a velocity
reference and it does not expose an internal controller.

## 6. Interfaces, conceptually

| Direction | Signal | Meaning |
|---|---|---|
| upstream → servo | joint position setpoint, 500 Hz | the `servoj`-style stream — positions only |
| servo → joint | motor torque reference | the only command the joint accepts |
| joint → servo | joint position, joint velocity | motion feedback and the transmission-torque estimate |
| joint → servo | motor position, motor velocity | the second encoder of the estimate |
| joint → servo | current, bus voltage, temperature | observability |

There is deliberately **no velocity-reference interface**, no action
goal and no trajectory inside the servo. Adding any of them would
reinstate a control structure the UR design does not have.

## 7. Velocity limiting

With the driver and MoveIt upstream, normal speed limiting happens
before the servo. The layers:

| Layer | Mechanism | Job |
|---|---|---|
| upstream (out of scope) | trajectory velocity clamp (MoveIt / driver) | normal operation — the UR-faithful limit |
| servo | reference filter bounds the reference rate/acceleration | smooth, differentiable setpoints |
| joint physics | current limit, bus voltage / back-EMF ceiling | the real torque-versus-speed envelope |
| safety | monitor joint speed, report a violation, optionally stop | the fault layer — a safety event, not a torque |
| numerical guard | a wide, smooth, rate-limited torque envelope (only if needed) | keeps the solver sane in free-fall / open-loop experiments |

The rule that follows from the wrist saga: no layer may mutate joint
state, and no layer may use a discontinuous law on the light links. Any
guard that remains is continuous, lives on the torque reference, and is
documented as a numerical guard — never as "the UR velocity limit".

## 8. What this note changes, and what it does not

Changes:

- The scope is the robot servo and the joint/drive only. MoveIt and the
  driver's trajectory controller are upstream and are not designed here.
- The servo is a **position-stream follower with a torque-based control
  law**, not an action server and not a planner. In the current code the
  JTC and the servo are conflated in `plant_servo`; the target split is
  the driver-side JTC (out of scope) and this servo (the node redesigned
  here).
- The previously proposed velocity-reference architecture is withdrawn.
- The handoff's "motor-side velocity loop" diagnosis is superseded: the
  mechanism behind the damping is torque feedback on the estimated
  transmission torque.
- The friction feedforward is not an optional add-on; it is part of the
  feedforward block, with online adaptation as the longer-term form.

Does not change:

- The action contract, the trajectory interpolation/tolerances and the
  ground-truth `/joint_states` republish — they stay on the driver side.
- The L2 actuator model, its parameters and the joint/drive layer.

## 9. Open items (design-level only)

- The reference filter's form and how `lookahead_time` / `gain` map onto
  it.
- The dynamic model source and its believed payload/inertials.
- The compliance model used by the torque estimate, and how its
  parameters relate to the plant's identified stiffness.
- The friction observer's adaptation law (the patent's GMS route).
- How the motion-feedback gains are scaled by the inertia estimate.
- The joint speed monitor's severity semantics in the fault layer.
- The setpoint topic itself (the `servoj` analogue) and the motor-position
  measurement the servo needs.

Each of these is a plan/implementation decision, not an architecture one.

## 10. Implementation to-dos (recorded 2026-12-22)

Decisions still open before the servo node is built:

- **Q1 — Node split, action ownership, and the setpoint stream.** Decide
  whether the existing `FollowJointTrajectory` action + quintic spline +
  tolerances stays in a distinct driver-side JTC node that emits the 500 Hz
  position-only `servoj` stream, or whether one process hosts both the
  driver-side JTC and the servo behind an internal boundary. Define the
  `servoj` analogue topic name and contract (positions only, 500 Hz, sim
  clock). The action name
  `/scaled_joint_trajectory_controller/follow_joint_trajectory` must stay
  compatible with existing clients (`joint_step.py`, `example_move.py`,
  `test_gz.py`).
- **Q3 — Prerequisites.**
  - **gz-transport resubscribe watchdog (open):** the servo starts before
    the robot model spawns; gz-transport subscriptions created before their
    publishers exist can silently fail to connect for a random subset of
    joints. Port the per-joint `Unsubscribe` + `Subscribe` retry watchdog
    for still-`!fresh` joints (present on the `monolithic-coupling` branch,
    not on `main`).
  - **Residual wrist Coulomb chatter (open):** current plant still shows a
    Nyquist sign-flip oscillation on `wrist_3` (raw ECM velocity std
    ≈0.87 rad/s, τ_J ≈±4.5 Nm, position ≈5e-5 rad; `eps = 1e-2` tested — no
    effect). It contaminates the raw encoder positions used by the
    transmission-torque estimate (`k₀·φ` Nm scale). Decide: fix the plant
    friction law (semi-implicit Coulomb / stick-state hysteresis — mechanics
    recorded in the finding) or accept and filter it in the servo estimate.
    See
    [`finding_split_coupling_instability.md`](finding_split_coupling_instability.md)
    §8 "Re-check 2026-12-22" and "Fix mechanics".
  - **Sensor model (new prerequisite, 2026-12-22):** implement the
    measurement layer the servo consumes — dual encoders (joint/output and
    motor positions with quantization, noise, bias drift), respective
    velocities, plus current, bus-voltage and temperature sensing. The
    plugin currently exports clean `joint_position`/`joint_velocity`,
    `motor_velocity`, `motor_current` (ADC + bias) and `bus_voltage`;
    `motor_position` and encoder noise/quantization are missing, and the
    thermal/temperature model is not built yet. Also decide where the
    encoder model lives (plugin vs `ur_plant_sensors`) and which topics the
    servo reads (noisy measurement stream) vs. clean ground truth
    (`/joint_states`, twin validation only).
  - *(Resolved 2026-12-22: the servo/action timers and staleness use the
    sim clock; `motor_torque_override` motor-shaft command boundary is
    implemented; PID backup reflected `/N`.)*
- **Q4 — Servo model beliefs and dynamic-model implementation.** Decide
  whether the servo's inverse-dynamics / friction / compliance models start
  from plant-config truth (URDF inertials, Gnad friction, k₀/k₂) or from a
  separate belief table with deliberate identification errors (as the
  plugin's `id_err` does for R/L/Kt). Choose the dynamics implementation:
  Pinocchio (not installed), KDL (`orocos_kdl`/`kdl_parser` already
  available in Jazzy), or a hand-rolled URDF/config model.
- **Q2 — Command boundary (resolved 2026-12-22).** The actuator plugin now
  takes a motor-shaft torque reference on
  `/plant/actuator/<joint>/motor_torque_override`; the PID backup converts
  its joint-side torque with `/N` before publishing. The new servo must
  publish its motor torque reference in the same units/topic.

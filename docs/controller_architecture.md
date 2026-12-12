# Controller architecture — the controller / plant split

> Status: design note, 2026-12-12. Fixes the controller structure for the
> post-2026-12-11 plant (all six joints on L2 at the 10 kHz world step).
> It supersedes the motor-side velocity-damping proposal in
> [`handoff_2026-12-12.md`](handoff_2026-12-12.md) §4, which modeled the
> real UR servo as a motor-side velocity loop. The documented UR design
> is torque-based. Working plan:
> [`plan_stage2_realism.md`](plan_stage2_realism.md); history:
> [`wrist_joint_saga.md`](wrist_joint_saga.md).
>
> This note is deliberately architectural: it fixes **what belongs where**
> and **what flows between the layers**. Gains, parameters, rates, topic
> names and code live in the plan and the implementation.

## 1. The decision

The plant is two layers, matching the real robot:

- **Controller** — a ROS 2 node (`plant_servo`). It owns the trajectory,
  the model-based feedforward, the joint-torque feedback and the motion
  feedback. It emits a **motor torque reference**.
- **Joint / drive** — the actuator plugin. It owns the current loop, the
  inverter and bus, the motor, the rotor and the flexspline. It applies
  the resulting joint torque to the physics.

The boundary is physical, not a convenience: the controller is the robot
control box, the joint is the joint. Nothing above the current loop lives
in the joint model, and nothing below it lives in the controller.

The controller is a **torque-based flexible-joint controller**: trajectory
feedforward around a compliance model, with motion feedback as a trim
loop. It is not a velocity servo, and it does not receive a velocity
reference from anything.

## 2. Why this structure

- **UR's own torque-control patent application** (Danish App.
  PA/2019/00470, applicant Universal Robots A/S), reproduced as Appendix B
  of the Madsen thesis in `sources/literature/`: the robot controller
  holds the motion planner, an adaptive friction module, a transmission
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
- **Open-source practice corroborates the split**, not the loops: in
  `ros2_control` the controllers run in ROS at the controller-manager rate
  and the hardware component owns the drive; Franka's control unit runs
  the joint controller and sends torques to the joints. The velocity loop
  does not appear in the documented UR design — the motor encoder is used
  for commutation, measurement and the alternative torque estimate.

Provenance: the patent and the paper are UR-authored evidence of the
control *structure*; they are not a product specification, and the exact
production implementation is not published. What follows is the structure
we adopt, not a claim about UR's source code.

## 3. System diagram

```
                       goal / trajectory action
                                  │
┌─────────────────────────────────▼─────────────────────────────────────┐
│  CONTROLLER  (ROS 2 node)                                             │
│                                                                       │
│   trajectory planner                                                  │
│   inverse-dynamics + friction feedforward  (model-based)              │
│   transmission-torque estimate ──► torque feedback                    │
│   motion feedback                                                     │
│                                                                       │
│   output: motor torque reference                                      │
└─────────────────────────────────┬─────────────────────────────────────┘
                                  │  motor torque reference
┌─────────────────────────────────▼─────────────────────────────────────┐
│  JOINT / DRIVE  (actuator plugin)                                     │
│                                                                       │
│   current loop ─► inverter/bus ─► PMSM ─► rotor ─► flexspline ─► link │
│                                                                       │
│   measurements: encoders, current, bus, temperature                   │
└─────────────────────────────────┬─────────────────────────────────────┘
                                  │
                                  └──────────► back to the controller
```

Read the controller as three sums in series: the feedforward produces the
desired transmission torque; the torque feedback corrects it against the
estimated transmission torque; the motion feedback trims the result. The
joint turns the resulting motor torque into a joint torque through the
current loop, the motor and the flexspline.

## 4. The controller blocks

- **Planner.** Produces the desired motion of the output axles: position,
  velocity and acceleration. It is also where the commanded velocity is
  bounded in normal operation.
- **Inverse-dynamics feedforward.** Evaluates the robot's dynamic model
  at the desired motion — inertia, Coriolis/centripetal, gravity — and
  adds a friction/load term. This is the block that carries the load, so
  the feedback loops only have to correct model error.
- **Friction / load observer.** Provides the friction term. Its defining
  property is that it is allowed to adapt online: friction changes with
  wear and temperature, so a time-invariant table is a starting point, not
  the design.
- **Transmission-torque estimate.** Reconstructs the torque through the
  gearbox from the compliance model and the two encoders (motor and
  output). It is the controller's belief, computed with the controller's
  stiffness model — not a value read from the plant.
- **Torque feedback.** Corrects the desired transmission torque against
  the estimate. This is the damping path: it acts on the torque through
  the flexspline, which is what a real controller can observe and what our
  joint-side position loop could not.
- **Motion feedback.** Position/velocity correction on the joint (or motor)
  state, with gains scaled by the inertia estimate. In the target design
  it trims the feedforward; it does not carry the load and it is not the
  element that holds a gravity-loaded joint at rest.

## 5. The joint / drive blocks

Unchanged from the L2 plant: current loop, inverter and DC bus, PMSM,
rotor, flexspline, joint-side friction, link. The joint exposes the
measurements the controller needs — motor and output position, motor and
joint velocity, current, bus voltage, temperature — and nothing else. It
does not accept a velocity reference and it does not expose an internal
controller.

## 6. Interfaces, conceptually

| Direction | Signal | Meaning |
|---|---|---|
| controller → joint | motor torque reference | the only command the joint accepts |
| joint → controller | motor position, joint position | the two encoders — the basis of the transmission-torque estimate |
| joint → controller | motor/joint velocity, current, bus, temperature | feedback and observability |

There is deliberately **no velocity-reference interface**. Adding one
would reinstate the loop the UR design does not have.

## 7. Velocity limiting

Four layers, each with a different job — this replaces the old
speed-enforcement experiments (the DART state clamp, the joint-side hard
brake, the derating/field-weakening switch), which were disabled on
2026-12-10 and removed from the plugin on 2026-12-12:

| Layer | Mechanism | Job |
|---|---|---|
| controller | clamp the commanded velocity | normal operation — the UR-faithful limit |
| joint physics | current limit, bus voltage / back-EMF ceiling | the real torque-versus-speed envelope |
| safety | monitor joint speed, report a violation, optionally stop | the fault layer — a safety event, not a torque |
| numerical guard | a wide, smooth, rate-limited torque envelope (only if needed) | keeps the solver sane in free-fall / open-loop experiments |

The rule that follows from the wrist saga: no layer may mutate joint
state, and no layer may use a discontinuous law on the light links. Any
guard that remains is continuous, lives on the torque reference, and is
documented as a numerical guard — never as "the UR velocity limit".

## 8. What this note changes, and what it does not

Changes:

- The previously proposed velocity-reference architecture is withdrawn.
- The handoff's "motor-side velocity loop" diagnosis is superseded: the
  mechanism behind the damping is torque feedback on the estimated
  transmission torque.
- The friction feedforward is not an optional add-on; it is part of the
  feedforward block, with online adaptation as the longer-term form.

Does not change:

- The controller stays a ROS 2 node; the drive stays the actuator plugin.
- The action contract, the trajectory interpolation and the ground-truth
  `/joint_states` republish.
- The L2 actuator model and its parameters.

## 9. Open items (design-level only)

- The dynamic model source and its believed payload/inertials.
- The compliance model used by the torque estimate, and how its
  parameters relate to the plant's identified stiffness.
- The friction/load observer's adaptation law (the patent's GMS route).
- How the motion-feedback gains are scaled by the inertia estimate.
- The joint speed monitor's severity semantics in the fault layer.

Each of these is a plan/implementation decision, not an architecture one.

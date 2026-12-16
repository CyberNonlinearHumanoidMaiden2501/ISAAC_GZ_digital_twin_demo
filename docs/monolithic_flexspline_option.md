# Option: monolithic flexspline coupling (flexspline in DART)

> Status: documented option, 2026-12-16. **Not the active path.** The plant
> keeps the plugin-side two-mass model with the EMA-differentiated joint
> velocity; the 2026-12-15 verification showed the old ±π limiter junk is
> gone (URDF velocity limits are 1e6) but the raw ECM `JointVelocity`
> still carries high-frequency link jitter on the wrists
> (`wrist_3`: std 1.64 / max 4.59 rad/s vs EMA 0.094 / 0.32 at hold on
> 2026-12-15), so the EMA-differentiated stream is the usable one today.
> This note records the alternative architecture for when the raw joint
> state must be clean or the flexspline should be a true physical
> element.
>
> Working plan: [`plan_stage2_realism.md`](plan_stage2_realism.md);
> servo architecture: [`controller_architecture.md`](controller_architecture.md);
> history: [`wrist_joint_saga.md`](wrist_joint_saga.md).

## 1. Why the option exists

Currently the two masses of every joint live in two different integrators.
The plugin's PreUpdate runs in two stages:

- **StepJoint** (rotor + electrical) integrates the rotor (`thM`, `wM`,
  `i_d`, `i_q`) with the link state (`thJ`, `wJObs` — the EMA-
  differentiated velocity) **frozen** at the start of the tick;
- **resolved torque** computes `τ_fs = k₀φ + k₂φ³ + d·φ̇` from the **new**
  rotor state and the **old** link state, and writes `τ_J = τ_fs − fric`
  to DART as a constant joint torque for the tick;
- DART integrates the link under that constant torque.

That is a Gauss-Seidel ordering: the rotor sees the old link, the link
sees the new rotor and the old link — a one-sided, half-step-advanced
spring feedback (not the symmetric old-old lag; see the Octave test in
§1.1). The two-mass mode of the joint sets how bad it is:

| joint | link inertia about its axis | two-mass frequency | `ω·dt` at 10 kHz |
|---|---|---|---|
| shoulder/elbow | ~1.0 | ~55 Hz | ~0.03 |
| wrist_1 | ~1.6e-3 | ~850 Hz | ~0.5 |
| wrist_2 | ~1.3e-3 | ~950 Hz | ~0.6 |
| wrist_3 | 2.6e-4 | ~2.15 kHz | **~1.35** |

At `ω·dt ≈ 1.35` the `seq` ordering is linearly unstable on the bare
wrist_3 (verified in Octave, §1.1): the perturbation grows without bound,
and in Gazebo the nonlinear friction/stiction bounds it into the
~3.3 kHz jitter measured on `wrist_3` (and, weaker, `wrist_2`/`wrist_1`).
The EMA on the differentiated position (`vel_alpha 0.09`) hides it from
the controller, which is why the current setup is acceptable.

### 1.1 Octave verification (2026-12-16)

The full finding record is [`finding_split_coupling_instability.md`](finding_split_coupling_instability.md).

New test setup: [`octave/coupling_test/test_split_coupling.m`](../octave/coupling_test/test_split_coupling.m)
(reads the reference `params*.m` / `two_mass.m` / `rk4_mech.m` via
`addpath`; nothing in `octave/actuator/` is modified). It models the
plant ordering exactly — rotor RK4 with the link frozen, `wJObs` EMA
(`vel_alpha 0.09`), link semi-implicit Euler, `τ_fs` from the chosen
states — and compares four schemes at `dt = 1e-4`:

| scheme | description |
|---|---|
| `full` | monolithic RK4 of both masses (reference) |
| `split` | old rotor + old link for `τ_J` (symmetric one-step lag) |
| `seq` | **current plugin**: new rotor + old link for `τ_J` |
| `mid` | predictor-corrector: rotor RK4 with the link moving linearly across the stages, `τ_J` evaluated at the predicted mid-step state |

Results (wrist_3 bare link `J_l = 2.576e-4`, `k₀ = 4.7e4`,
`k₂ = 1.8e10`, `d = 6.25`, `ω·dt = 1.35`; rms of joint velocity over
the late window `[1.9, 2.0] s` after a `φ₀ = 1e-4` windup kick):

| test | full | split | seq (current) | mid (fix) |
|---|---|---|---|---|
| linear (`k₂` off, no friction, 2 s) | decays to 0 | decays | **grows to 9.7e10** | decays to 1.6e-6 |
| nonlinear (`k₂` on, `φ₀ = 5e-4`) | decays to 0 | decays | **NaN (blows up)** | decays to 6.2e-5 |
| control: generic wrist `J_l = 0.01` | decays | decays | **grows to 2.0e11** | decays to 1.5e-6 |
| control: shoulder `J_l = 1.0` | decays | decays | **grows 5.5×** | decays to 1.5e-7 |
| stiction model, unperturbed stick equilibrium | — | — | stable | stable |
| stiction model, perturbed (`w_j0 = 0.02`, 0.5 s) | — | 5.2e-9 | **2.85 rad/s** | 4.2e-5 |

Notes:
- The unperturbed stiction case sits exactly in the stick band and masks
  the loop; a perturbation (what the servo/real motion provides) brings
  the `seq` instability out at ~2.8 rad/s rms — the same order as the
  1.64 rad/s std / 4.59 max measured in Gazebo on 2026-12-15.
- `mid` is stable in all cases; its late-window residual is ~1e-6–1e-5
  rad/s (from the semi-implicit link step + EMA), many orders below the
  instability.
- The symmetric `split` ordering is also stable (and slightly cleaner
  than `mid` here); simply computing `τ_fs` from the old rotor state
  (before `StepJoint`) would be the cheapest mitigation, but it is an
  ordering change of the same code — the predictor-corrector is the
  principled fix and also removes the solver's dependence on the exact
  ordering.
- Control cases: `seq` is unstable on every joint (slowly on the
  shoulder), so the issue is not wrist-only — the light wrist just has
  the largest `ω·dt` and the fastest growth.

The monolithic alternative removes the split: the flexspline becomes a
**real compliant joint in DART**, with the rotor and the link as two
bodies of the same multibody. DART's joint spring and damper are
**implicit** — its `Joint.hpp` documents:

> "We apply spring force in implicit manner … `F = -springStiffness·(q(k) + h·dq(k))`
> and the `-springStiffness·h²·ddq(k)` term is rearranged at the recursive
> forward dynamics algorithm, and it affects the articulated inertia."
> "We apply the damping force in implicit manner … the
> `-dampingCoefficient·h·ddq(k)` term is rearranged at the recursive
> forward dynamics algorithm, and it affects the articulated inertia."

That is the simultaneous coupling: the spring/damper is part of the
articulated-body inertia solve, stable for the stiff spring on the light
wrist at the 10 kHz step, with no one-step-old force.

## 2. The model: two bodies per joint, gear ratio absorbed

Work in **output-equivalent** coordinates for the rotor:

```
q_r  = θ_m / N                 rotor joint angle (output-equivalent)
J_r  = J_m · N²                reflected rotor inertia (J1-3 0.653, wrists 0.122 kg·m²)
Q_r  = N · τ_em                motor torque in the rotor-joint coordinate
q_l  = q_r + q_f               output link angle (q_f = flex-joint angle)
φ    = q_r − q_l = −q_f        flexspline windup
```

Power check: `Q_r·q̇_r = τ_em·ω_m`. In the rigid limit `φ = 0` this is
exactly the current two-mass model; the spring torque
`τ_fs = k₀φ + d·φ̇` is the flex-joint spring torque (with
`spring_reference 0`; the joint force on `q_f` is `−k₀q_f − d·q̇_f = τ_fs`,
which is the torque applied to the link).

Chain per joint (replaces the original single joint):

```
parent_link ──(rotor joint, free)──► rotor_link ──(flex joint, spring k₀ + damping d)──► original child link
```

## 3. URDF changes (example: shoulder_pan)

The original `shoulder_pan_joint` (`base_link → shoulder_link`) is
replaced by two joints and one rotor link. The original child link, its
visual/collision/inertial and every downstream link stay unchanged.

```xml
<!-- New: rotor link. No visual/collision. Inertial = reflected rotor inertia
     about the joint axis; CoM at the origin (on the axis) so gravity gives
     no torque on the rotor body. -->
<link name="shoulder_pan_rotor_link">
  <inertial>
    <origin xyz="0 0 0" rpy="0 0 0"/>
    <mass value="0.01"/>
    <!-- J_r = J_m*N^2 = 6.4e-5 * 101^2 = 0.653 kg m^2 about the joint axis -->
    <inertia ixx="0.326" ixy="0" ixz="0" iyy="0.326" iyz="0" izz="0.653"/>
  </inertial>
</link>

<!-- New: motor joint (free). Its angle is q_r = theta_m/N.
     Limits: the original joint's position range; effort must not clip the
     reflected motor torque N*Kt*i_max (~204 Nm J1-3, ~123 Nm wrists);
     velocity 1e6 (the DART limiter stays unreachable). -->
<joint name="shoulder_pan_rotor_joint" type="revolute">
  <parent link="base_link"/>
  <child link="shoulder_pan_rotor_link"/>
  <origin xyz="0 0 0.089159" rpy="0 0 0"/>   <!-- the ORIGINAL joint origin -->
  <axis xyz="0 0 1"/>                        <!-- the ORIGINAL axis -->
  <limit lower="-6.283185307179586" upper="6.283185307179586"
         effort="300.0" velocity="1000000.0"/>
</joint>

<!-- New: flexspline joint (compliant). Same axis, identity origin: the child
     link frame is unchanged at phi = 0. The spring/damping are set in SDF
     (see section 4) - URDF has no spring-stiffness field. Effort is the
     vendor rating (150 J1-3 / 28 wrists): this joint carries the transmitted
     joint torque. Position limits are only a sanity bound (phi is a few mrad). -->
<joint name="shoulder_pan_flex_joint" type="revolute">
  <parent link="shoulder_pan_rotor_link"/>
  <child link="shoulder_link"/>
  <origin xyz="0 0 0" rpy="0 0 0"/>
  <axis xyz="0 0 1"/>
  <limit lower="-0.5" upper="0.5" effort="150.0" velocity="1000000.0"/>
</joint>
```

Repeat for all six revolute joints (the two wrist joints and the elbow
follow the same pattern). Notes:

- The **original six joint names** (`shoulder_pan_joint`, …) no longer
  exist in the simulation model; they are derived: the output angle is
  `q_l = q_r + q_f` (published as `joint_position`), the motor angle is
  `θ_m = N·q_r` (published as `motor_position`), the windup is
  `φ = q_r − q_l`.
- The **ROS/TF description stays the committed 6-joint URDF**
  (`ur_plant.urdf`): `robot_state_publisher` and the twin keep seeing the
  six output joints with the original names. The simulation model is a
  second file (see section 4) — two descriptions, one for ROS one for
  DART.
- The FTS sensor block `<gazebo reference="wrist_3_joint">` must be
  re-pointed to the new flex joint (`wrist_3_flex_joint`), which is now
  the joint carrying the torque into `wrist_3_link`; re-verify the wrench
  reading against the old model.
- The rotor link's transverse inertia is a modelling choice (~`J_r/2`);
  only `I_zz = J_r` (about the axis) affects the joint dynamics
  significantly.

## 4. Where the spring and damping go: SDF

URDF has no spring-stiffness field. SDF 1.9+ has the right elements
(`sdformat14/1.10/joint.sdf`):

```xml
<joint name="shoulder_pan_flex_joint" type="revolute">
  <parent>shoulder_pan_rotor_link</parent>
  <child>shoulder_link</child>
  <axis>
    <xyz>0 0 1</xyz>
    <limit>
      <lower>-0.5</lower>
      <upper>0.5</upper>
      <effort>150</effort>
      <velocity>1000000</velocity>
    </limit>
    <dynamics>
      <spring_reference>0</spring_reference>
      <spring_stiffness>47000</spring_stiffness>  <!-- k0 -->
      <damping>40.9</damping>                     <!-- d: 40.9 J1-3 / 6.25 wrists -->
    </dynamics>
  </axis>
</joint>
```

The installed gz-physics DART plugin implements
`SetJointSpringStiffnessFeature` and `SetJointDampingCoefficientFeature`
(confirmed in `gz/physics/Joint.hh` and the DART plugin library).

**Do not use the URDF `<gazebo reference="joint">` extension for this.**
Tested 2026-12-16: putting
`<gazebo reference="j1"><axis><dynamics><spring_stiffness>…` in a URDF
makes `gz sdf -p` emit a **second, duplicate `<axis>`** next to the
URDF's own axis (the first axis keeps the URDF limits and no spring), which
is not a safe way to set the spring.

Recommended layout:

- keep `models/ur5e/ur_plant.urdf` (6 joints) for ROS — unchanged;
- add `models/ur5e/ur_plant_sim.sdf`: generated once from the flex URDF
  with `gz sdf -p`, then hand-patched with the `<dynamics>` blocks on the
  six flex joints (and the re-pointed FTS sensor), committed as the
  simulation model;
- the launch gets a separate `sim_model_file` argument for
  `ros_gz_sim create -file`; `description_file` still feeds
  `robot_state_publisher`.

**The cubic term (`k₂φ³`).** DART's joint spring is linear, so
`spring_stiffness` carries `k₀` only. The stiffening is not negligible at
operating windup (at φ = 1 mrad: `k₀φ ≈ 47 Nm`, `k₂φ³ ≈ 18 Nm`). Options:

1. apply the residual `k₂·φ³` as an additional torque on the flex joint
   from the plugin (a joint torque gives the correct equal-and-opposite
   reaction across the spring) — smooth, but explicit; test its 10 kHz
   stability (the residual tangent stiffness is
   `3k₂φ²`, ~5.4e4 at φ = 1 mrad — comparable to k₀ — so this needs a
   check, although the main `k₀` path stays implicit);
2. first cut with the linear `k₀` spring only, recording the deviation
   from the Octave `two_mass.m` form;
3. a custom nonlinear joint (not available in gz-sim / DART natively).

Note the existing `d` values were derived for `J_link ≈ 1.0` (J1–3) and
`≈ 0.01` (wrists); the bare `wrist_3` link is 2.6e-4, so its effective
damping ratio with `d = 6.25` is high (~0.9). DART's implicit damping
handles that stably, but the modal response should be checked against the
old plant.

## 5. Plugin changes (`actuator_dynamics.cpp`)

The plugin becomes an **electrical drive**; the mechanical two-mass
integration leaves it:

- **Remove** the rotor mechanical state (`thM`, `wM`), the spring
  computation (`tauFs`), the mechanical RK4 paths, and the `l1` path as it
  currently stands.
- **Read** both joints from the ECM each step:
  - rotor joint: `q_r, q̇_r` → `θ_m = N·q_r`, `ω_m = N·q̇_r` (commutation
    `θ_e = p·θ_m`, back-EMF);
  - flex joint: `q_f, q̇_f` → `φ = −q_f`,
    `τ_fs = k₀φ + k₂φ³ + dφ̇` (for publishing; the `k₀`/`d` part is also
    DART's spring — do not double-apply it).
- **Integrate** only `i_d, i_q` (FOC/inverter/PMSM electrical ODE).
- **Apply**:
  - motor torque `Q_r = N·τ_em` to the **rotor joint** (`JointForceCmd`),
    plus motor-side friction if ever enabled (converts by `N²` into the
    output-equivalent coordinate);
  - joint-side friction (the Stribeck model, still owned by the plugin)
    to the **flex joint** — the stick branch still balances `τ_fs`;
  - the `k₂φ³` residual on the flex joint if option 1 above is chosen.
- **Publish** (same topic names, new sources):
  - `joint_position = q_l = q_r + q_f`, `joint_velocity = q̇_l`;
  - `motor_position = θ_m = N·q_r` *(new)*, `motor_velocity = N·q̇_r`;
  - `windup = φ`, `torque = (τ_em, τ_fs, τ_J)`.
- **Config** (`plant_config.yaml`): keep the six logical joint names as
  the keys; resolve `<name>_rotor_joint` and `<name>_flex_joint` (or
  explicit name fields). `k₀` and `d` now live in the SDF; `k₂` stays in
  the plugin if the residual route is taken; `J_m`/`N` stay in the config
  as the record, and `J_m·N²` is materialized in the rotor inertial — keep
  them in sync.
- **`l0`/`l1` fallbacks**: on the flex model `l0` passthrough has no
  meaning (the flex joint is always there). Either keep the old 6-joint
  model for fallback runs or drop `l0`/`l1` for the monolithic model —
  decide before cut-over.

## 6. Other consequences

- **Launch / description**: the sim model is a second file
  (`sim_model_file`); `robot_state_publisher` keeps the 6-joint URDF and
  the servo keeps publishing the six output joint angles on
  `/joint_states`.
- **`gz_joint_states` / bridges**: the gz JointStatePublisher will publish
  all 12 joint names (rotor + flex); any consumer expecting six must
  filter. The plugin's per-joint topics keep the original names.
- **Controller (`plant_servo`)**: no interface change. The servo's
  `φ̂ = θ_m/N − q` is now `−q_f`, exactly the flex-joint deflection, and
  `motor_position` is a real plant state rather than a plugin-integrated
  one.
- **Fault injection**: `gearbox_wear` (stiffness change) becomes harder —
  the stiffness lives in the SDF/DART and gz-sim does not hand the live
  physics engine to plugins (the wrist-saga finding). Workarounds: apply
  a corrective delta-stiffness torque `Δk·φ` on the flex joint from the
  fault layer, or model wear through friction/backlash. Record this when
  the fault stage is designed.
- **Docs**: architecture note §5, the stage-2 plan's two-mass paragraph
  and the saga's T6 notes would need a paragraph for this variant.

## 7. Validation plan

1. Prototype on **one joint** (wrist_3 is the interesting one) in a
   scratch model: confirm DART's implicit spring/damping is stable and
   that raw `JointVelocity` of the output link loses the ~3.3 kHz jitter.
2. Compare against the current plant on the existing scenarios: hold on
   all six joints (raw vs EMA velocity), small steps, steady windup under
   gravity (`τ_fs` vs the old `τ_fs`), two-mass mode response.
3. Re-verify the wrist_3 FTS reading after re-pointing the sensor.
4. Run the servo hold/step with the controller unchanged; check the
   transmission-torque estimate now sees a clean `φ̂`.
5. Only then migrate all six joints and retire the plugin-side two-mass
   path (or keep it as the fallback model).

## 8. Risks and effort

- DART's implicit spring/damping behaviour with `d = 6.25` (and the
  potential `k₂` residual) at the 10 kHz step on the 2.6e-4 wrist link —
  this is the core assumption to verify.
- The cubic `k₂` term has no native DART spring; the residual torque is
  the practical route but needs a stability check.
- Two descriptions (ROS URDF vs simulation SDF) to keep in sync.
- FTS re-point and `gz_joint_states` consumer filtering.
- Runtime stiffness faults need a workaround.
- Rough effort: a prototype on one joint plus the model/plugin plumbing
  is a multi-day change (2–4 days), not a one-line switch.

## References

- DART `Joint.hpp` implicit spring/damping documentation:
  `/opt/ros/jazzy/opt/gz_dartsim_vendor/include/dart/dynamics/Joint.hpp`
  (`getSpringForces` / `getDampingForces` comments).
- SDFormat joint axis dynamics schema:
  `/opt/ros/jazzy/opt/sdformat_vendor/share/sdformat14/1.10/joint.sdf`.
- gz-physics joint features:
  `/opt/ros/jazzy/opt/gz_physics_vendor/include/gz/physics7/gz/physics/Joint.hh`
  (`SetJointSpringStiffnessFeature`, `SetJointDampingCoefficientFeature`).
- Octave coupling test (this verification):
  [`octave/coupling_test/test_split_coupling.m`](../octave/coupling_test/test_split_coupling.m).
- Verification measurements (2026-12-15): raw ECM `JointVelocity` vs
  EMA-differentiated velocity — wrist_3 std 1.64 / max 4.59 vs 0.094 / 0.32
  rad/s at hold; J1–3 agree within noise.

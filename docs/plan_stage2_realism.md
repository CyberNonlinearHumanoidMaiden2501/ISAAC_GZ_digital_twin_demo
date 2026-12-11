# Stage 2 Plan: C++ Realism Layer (actuator, faults, sensors, thermal)

> Status: Step 1 (Octave reference model) COMPLETE 2026-11-25. Step 2
> COMPLETE 2026-12-06: 2.1–2.3 plugin (framework, L2 cascade, electronics +
> observability) done 2026-11-25; the true fix (in-plant `plant_servo`
> replacing gz_ros2_control) T1–T3 done 2026-11-29–12-02; the wrist-velocity
> fix T6 done 2026-12-03–06 — the three wrist joints run `l0` passthrough,
> J1–3 keep the full L2 cascade (T6 record below); **2.4 servo tuning
> FINISHED 2026-12-06** (final gains in `plant_servo.yaml`). Next: Step 3
> (fault injection → sensors → thermal → README; ordering TBD). Session
> narrative: [`handoff_2026-12-03.md`](handoff_2026-12-03.md).
> 2026-12-10: flexspline stiffness extracted (k₀ = 4.7e4 Nm/rad, k₂ = 1.8e10
> Nm/rad³) and synced into the plugin + config; the world moved to 10 kHz
> (the PWM switching frequency — the plugin's internal sub-steps are
> removed); the T6.3 drive-side speed enforcement is DISABLED pending the
> physics-engine decision.
> 2026-12-11: Octave parity — the flexspline torque follows `two_mass.m`
> exactly (the Maxwell bandwidth filter and the yield saturation are
> removed) and the joint friction is the Octave form (pC·tanh(ω/ε) + pv·ω,
> ε = 1e-3; the stiction/Stribeck mechanism is disabled — its
> velocity-band switching injected noise); ζ = 0.15. A 1 kHz world detour
> was tried and reverted the same day. **The three wrist joints returned
> to L2** (stable at the 10 kHz world step — the l0 decision is reversed;
> all six URDF velocity limits are now 1e6).
> Parent plan: [`plan_realistic_ur_plant.md`](plan_realistic_ur_plant.md).
> Preceding stage: [`plan_stage1_description.md`](plan_stage1_description.md)
> — finished 2026-10-31.
> Scope: everything that turns the Stage 1 config-level plant into a physically
> realistic one — the L2 actuator cascade, mechanical/electrical fault injection,
> the sensor-fault node, the thermal model, and the single servo-tuning session.
> Stage 2 is the core of this plant: this file is the working plan for it.

## What Stage 2 delivers

| Component | Package | Content |
|---|---|---|
| L2 actuator cascade | `ur_plant_world` | `actuator_dynamics.cpp` — per-joint PMSM electrical stage (PI current loop, back-EMF, PWM transport delay, cogging ripple) + two-mass flexspline dynamics + friction in physical Nm + published per-joint actuator state topics; `l1`/`l0` fallbacks + a per-joint `model:` override — **all six joints run L2** (the wrists briefly ran `l0` 2026-12-03/06, restored 2026-12-11 — T6 record) |
| Mechanical/electrical faults | `ur_plant_world` | `fault_injection.cpp` — `/plant/mechanical_faults` service: `gearbox_wear`, `joint_jam`, `brake_drag`, `torque_derate`, `payload_misconfig`, `collision_push`, `voltage_sag`, `joint_overheat` |
| Sensor faults + noisy topics | `ur_plant_sensors` | `plant_sensors` node: `/plant/joint_states` (quantized, noisy, drifting encoders), FTS republish with zeroing service, tool accelerometer; `/plant/sensor_faults`: `encoder_fault`, `fts_zero_shift`, `imu_fault`, `comms_latency`; `SetFault.srv` + `inject_fault.py` CLI |
| Thermal model | `ur_plant_world` | first-order duty-cycle → joint temperature; 80 °C warning, 85 °C shutdown, no auto-recovery |
| Servo tuning | Step 2 | **DONE 2026-12-06** — one tuning session: the 500 Hz PID in `plant_servo.yaml` tuned against the Gazebo plant (final gains recorded in 2.4) |
| Docs | `ur_plant_world` | README documenting every fault and its expected signature |

## Key design decisions already made

- **Actuator depth: L2** (decided 2026-11-02) — see the L0–L2 ladder in the
  parent plan, Component 5.
- **Per-joint actuator depth (decided 2026-12-06, REVERSED 2026-12-11):**
  all six joints run the full L2 cascade. The wrist `l0` passthrough was
  needed at the 1 kHz world step (DART's velocity limiter + the
  flexspline-yield relay — T6 record below); at the 10 kHz world step the
  wrists are stable under L2, so the override was removed. All six URDF
  velocity limits are 1e6 (limiter unreachable); all six joints take
  their viscous from the plugin pv (the URDF `<dynamics>` are commented
  out). The URDF effort limits stay 300 (J1–3) / 28 (wrists) — with the
  yield saturation removed, the wrist 28 Nm is the vendor-rating torque
  clamp DART enforces on the applied torque.
- **World rate 10 kHz (decided 2026-12-10):** the world runs at the PWM
  switching frequency (0.1 ms step, RTF 1.0) and the actuator plugin
  integrates once per PreUpdate — the internal sub-step loop is removed
  (`dt_ = 1/fsw` = the world step). The velocity EMA was retuned
  (vel_alpha 0.09 — same ~1.5 ms time constant). The drive-side speed
  enforcement (T6.3) is DISABLED while the physics-engine question is
  open. (A 1 kHz world detour was tried and reverted on 2026-12-11.)
- **Octave parity for the flexspline + friction (decided 2026-12-11):**
  the plugin torque now follows `two_mass.m` exactly — τ_fs = k₀φ + k₂φ³
  + d·φ̇ (the Maxwell bandwidth filter and the yield saturation are
  removed; `tau_fs_max` in the config is now vestigial, and the φ guards
  ±0.5 rad are the only torque bound) — and the joint friction is the
  Octave form pC·tanh(ω/ε) + pv·ω with ε = 1e-3 (the stiction/Stribeck
  mechanism is disabled: its velocity-band switching injected noise;
  rest poses are now held by the servo alone).
- **Why the stiction mechanism had to go — the stick-slip analysis
  (2026-12-11):** with stiction enabled, the gravity-loaded lift joint
  showed a 1–2 Hz, ~0.002 rad limit cycle — a stick-slip relaxation
  oscillator: the joint sticks (|ω| < vs = 0.01), the friction balances
  the servo torque, and the servo's INTEGRAL winds up against the dead
  load; at breakaway (pCs = 1.3·pC ≈ 16.8 Nm on shoulder_lift) the
  friction collapses toward the Coulomb level and the joint jumps; the
  servo reverses, the joint re-sticks, repeat. Amplitude ≈ pCs/P plus
  the integral contribution — ~2 mrad at the lift joint, which becomes a
  large visible motion at the tool. A real UR does NOT show this — not
  because the friction table is wrong (pC/pv are [L] Gnad; the 1.3×
  static ratio and the 0.01 rad/s stick band are [E] but in normal
  ranges) but because the real drive suppresses the interaction: (1) it
  closes loops on the MOTOR side — velocity feedback + back-EMF damp
  through the stick via the flexspline windup, while the in-plant servo
  is a joint-side PID whose D-term sees a still link and contributes
  nothing; (2) it adds friction FEEDFORWARD so the integrator never
  fights the stick; (3) its standstill threshold is ~1e-3 rad/s, not
  0.01. Recorded future refinements if static friction ever returns:
  motor-side velocity damping in `plant_servo`, and/or a friction
  feedforward term τ_ff = pC·sign(ω̂) + pv·ω̂.
- **Friction lives in the plugin in physical Nm**; the unitless URDF friction is
  neutralized while the plugin is active.
- **FTS noise: vendor-conservative worst case** as default; literature model
  stays a config option.
- **Friction: the Gnad 2026 per-joint table** (obtained 2026-11-24,
  `docs/sources/literature/friction_table.xlsx`, UR5e mean of two robots);
  asymmetric Coulomb is a later refinement.
- Faults carry a `severity` field; the protective-stop / safety state machine
  stays deferred.

## Research sub-tasks (prerequisites for full parameterization)

1. ~~Extract the flexspline stiffness curve k(φ) from the Madsen thesis
   figures~~ — CLOSED 2026-11-25, REOPENED, then **DONE 2026-12-10**: the
   identified curve exists only as plots (fig. 12/13, thesis PDF
   pp. 167–169); the extraction has since been completed — **k₀ = 4.7e4
   Nm/rad, k₂ = 1.8e10 Nm/rad³** ([L], both joint groups). Sanity: the
   patent anchor k₁ ≈ 4.2e4 Nm/rad sits ~12 % below the extracted k₀
   (consistent band). The [E] seeds (1.5e4 / 8e3, the s_fac/φ_ref
   derivation) are retired. The two-mass modes move up accordingly: J1–3
   anti-resonance 19.5 → **34.5 Hz**, resonance 31 → **54.9 Hz**.
   Flexspline damping ζ = 0.15 [E] — raised from 0.03 on 2026-12-11: at
   0.03 the plant demonstrated violent vibration with the extracted
   stiffness (modal d = 40.9 J1–3 / 6.25 wrists). **Synced into the plant
   2026-12-10:** `plant_config.yaml`
   carries k0/k2 explicitly (the s_fac/φ_ref derivation is removed from
   the plugin) with d = 40.9 / 6.25.
2. Source R / L / k_t / k_e for the candidate Kollmorgen TBM2G motors
   (datasheets).
3. ~~The Gnad 2026 per-joint friction table~~ — obtained 2026-11-24:
   `docs/sources/literature/friction_table.xlsx` (UR5e mean of two robots).

## Acceptance criteria (from the parent plan)

- `example_move.py` (the official `ur_robot_driver` example client — two
  back-to-back two-point goals on the scaled JTC action) completes
  without tolerance aborts — the Stage 1 abort was partly
  torque-saturation-limited, so friction calibration is part of the fix,
  not just gain tuning.
- Step responses look like a real servo: finite rise time, slight overshoot,
  ~50–200 ms settling at the 500 Hz loop.
- Every fault is injectable at runtime and shows its documented signature
  (Stage 3 formalizes these as automated tests).

## Step-by-step breakdown

### Step 1: Octave reference model — `octave/actuator/`

The actuator is modeled and tested in **Octave first** (Octave 8.4 + control
package; MATLAB unavailable), before any C++ — the plugin port in Step 2 is
validated against this reference. Fixed-step integration at the switching
period (10 kHz) mirrors the plugin's per-step structure (the world now runs
at the switching frequency — 2026-12-10), so the Octave
loop and the C++ loop are the same algorithm. Progression: 1.1 electrical
stage → 1.2 mechanical stage → 1.3 electronics layer + integrated plant
verification. Position-loop tuning is deliberately NOT part of Step 1 — the
real 500 Hz JTC runs in the sim, so the tuning session happens in Step 2
against Gazebo, not against a recreated controller.

**Design decision (2026-11-18): model the PMSM in the d-q frame** — the FOC frame
every real servo drive runs in, so the plant becomes a literal emulation of the
drive's internal loop. Rationale:

- **Parameters map 1:1 to datasheets**: R, L_d ≈ L_q, λ_pm (or Kt/Ke), pole pairs
  p — exactly what the Kollmorgen TBM2G datasheets publish; no derived guesses.
- **Faults become physics, not hacks**: `voltage_sag` = lower V_dc → the voltage
  ceiling shrinks (C296A44/C50A51); overcurrent = trip on |i| (C59A); derating =
  lower the current limit; regen clamp = V_dc ≤ 55 V (C56A).
- **Flux weakening only exists in d-q**: if the candidate motors cannot reach
  rated speed on the 48 V bus, the fix is i_d < 0 — inexpressible in a scalar
  torque-source model.
- **Cheap**: three extra states per joint (i_d, i_q, θ_e = p·θ_m), and the rotor
  angle already exists for the two-mass model.

**Control chain:**

```
ROS (500 Hz)               plugin (one step per PreUpdate, 10 kHz)         DART (10 kHz)
JTC PID → τ_j* ──→ i_q* = (τ_j*/N + τ̂_fric,motor)/Kt
                     → d-q PI current loops (i_d* = 0) + decoupling
                       (+ω_e·L_q·i_q , −ω_e·L_d·i_d − ω_e·λ_pm)
                     → transport delay 1.5·T_sw → |V| ≤ V_dc/√3
                     → PMSM ODE → τ_em = 1.5·p·λ_pm·i_q
                     → rotor EOM → flexspline τ_fs = k(φ)·φ + d·φ̇ → joint torque
```

**Ideal model equations** (surface PMSM, L_d = L_q = L):

```
V_d = R·i_d + L·di_d/dt − ω_e·L·i_q
V_q = R·i_q + L·di_q/dt + ω_e·L·i_d + ω_e·λ_pm
τ_em = 1.5·p·λ_pm·i_q = Kt·i_q          (i_d* = 0)
J_m·dω_m/dt = τ_em − τ_fric,motor − τ_fs/N
τ_fs = k(φ)·φ + d·φ̇ ,   φ = θ_m/N − θ_j
```

**The two-mass model — why the rotor and the link are two separate masses.** A
rigid-joint model assumes θ_m = N·θ_j exactly. A strain-wave gear violates
that: the flexspline is a thin-walled cup that twists elastically under load,
so rotor and link are two inertias coupled by a torsional spring with windup
φ = θ_m/N − θ_j and transmitted torque τ_fs = k(φ)·φ + d·φ̇ — the standard
flexible-joint model (Spong), the same one the Madsen thesis identifies on the
UR5e.

- **Steady windup:** φ = τ/k — the gear deflects proportionally to transmitted
  torque; the shoulder-lift joint holding gravity (~50–100 Nm) sits at
  φ ≈ 0.3–0.6° (at k = 1e4 Nm/rad). Every torque reversal winds the spring
  the other way.
- **Torsional resonance:** the reflected rotor inertia J_m·N² ≈ 0.65 kg·m² is
  comparable to the link inertia, so the pair oscillates. In the transfer from
  motor torque to MOTOR position there is an anti-resonance (zero)
  ω_ar = √(k/J_link) ≈ 34.5 Hz: at that frequency the link + spring act as a
  vibration absorber — the rotor stands still while the LINK oscillates
  (visible on the joint encoder, absent from the motor encoder). The
  resonance ω_res = √(k·(J_m·N² + J_link)/(J_m·N²·J_link)) ≈ 54.9 Hz appears in
  both responses (J_link = 1.0, k = 4.7e4 — extracted 2026-12-10; the wrist
  pair sits at ~345/359 Hz but the wrists run l0, so it is moot). This structural mode sits inside the 500 Hz sensor bandwidth
  and the JTC PID bandwidth: residual vibration after moves, and a hard
  ceiling on achievable servo bandwidth — the research doc's
  "servo bandwidth: not published [NF]" emerges from this physics instead of
  being asserted. (Corrected 2026-11-24: the anti-resonance is a zero of the
  MOTOR response, not the link response.)
- **Fault signature:** the motor-vs-joint encoder divergence θ_m/N − θ_j = φ is
  the basis of C46A, C75/C265 and gearbox-wear detection — a degrading
  flexspline lowers k, so the resonance drops and windup grows.
- **Scope:** stiffening k(φ) + linear damping d first; hysteresis is out of the
  first cut.
- **Implementation:** the rotor ODE is integrated in the plugin once per
  world step (10 kHz — the world runs at the switching frequency since
  2026-12-10; the earlier 1 kHz world + 10 internal sub-steps is gone);
  τ_fs is applied to DART as an explicit joint torque at that rate, so
  the spring stiffness never enters DART's constraint solver (no stiff
  problem). φ̇ = ω_m/N − ω_j needs only velocities from DART.

**What SVPWM does to the circuit.** The motor winding is an R-L filter: it sees
the one-period average of the switched voltage plus a switched ripple.
State-space averaging replaces the switched circuit with its one-period average
and is exact to first order — this is how real drive loops are designed. The
effects, ranked by plant relevance (V_dc = 48 V, f_sw = 10 kHz default — config):

| Effect | Mechanism | Magnitude | Plant relevance |
|---|---|---|---|
| Computational + ZOH delay | voltage applied in period k+1 is computed from samples in period k | 1–1.5·T_sw ≈ 100–150 µs | **Yes** — this is the servo bandwidth the research could not find published; it caps the current-loop crossover at ~f_sw/10–20 ≈ 0.5–1 kHz. Modeled as a transport delay |
| Voltage ceiling | SVPWM linear region caps phase voltage at V_dc/√3 | hard limit ≈ 27.7 V peak | **Yes** — decides whether flux weakening is needed (open check below) |
| Current ripple | switched voltage minus its average integrates on L | Δi_pp ≈ V_dc/(8·L·f_sw) ≈ 2–4 A on ~10 A_rms rated (verified L) | Signal only — averages to zero torque (rotor inertia filters f_sw). Added analytically to the measured current, never integrated |
| Dead-time | ~0.5–2 µs per period with both switches off (shoot-through guard) | constant voltage error ≈ V_dc·(t_dt/T_sw) ≈ 0.5 V, sign-opposed to current | Minor — 6th-harmonic distortion + zero-crossing clamp at low speed. Constant offset term `V_dt·sign(i)`; skipped in v1 |
| Device drops | IGBT/MOSFET on-drop + diode drop | 1–2 V offset | Folded into the dead-time term |
| Overmodulation / six-step | operating past the ceiling | buys ~10 % voltage, adds 5th/7th harmonics | Deferred |

Summary: the switching disappears into the average; what survives is (1) a
~150 µs delay that sets the torque-loop bandwidth, (2) a hard voltage ceiling
that bites at speed, (3) ripple on the current signal, (4) a small dead-time
offset. Nothing exotic to model.

**Design notes**

- The JTC's effort interface commands **joint-side** torque; the plugin reflects
  it through the gearbox (`τ_j*/N`) plus motor-friction feedforward to get the
  motor torque reference — the JTC integral action then handles residual
  friction (standard flexible-joint control partition).
- The plugin integrates the electrical ODE once per PreUpdate at the
  world's 10 kHz (the switching frequency; 2026-12-10) and exchanges
  torque with DART at the same rate; DART only ever sees joint-side torque.
- **Flux-weakening check (datasheet-verified 2026-11-23):** at max joint speed
  180 °/s the motor spins ≈ 101·3.14 ≈ 317 rad/s. With the verified Kollmorgen
  TBM2G numbers, the 06826 A/C windings' back-EMF (74 / 37 V) exceeds the
  V_dc/√3 ≈ 27.7 V ceiling — only winding D fits (21.4 V, 1.30× margin). The
  05008 A fits at 1.08× (no load headroom); C is the default (2.15×).
  Defaults: J1-3 → 06826-D, wrist → 05008-C — no field weakening needed with
  these; if the Robotica paper's winding turns out to be A/C, i_d < 0 becomes
  part of the FOC (the reason d-q was chosen).

**Build order** (each layer config-togglable in `params.m`; the
`actuator_model: l1` / `l0` fallbacks remain available throughout):

- **1.1 Electrical stage (start here):** `params.m` (per-joint [OEM] Kollmorgen
  TBM2G values + a plant-truth vs controller-belief split with
  tolerance-bounded identification errors), `pmsm.m` (d-q ODE, truth only),
  `foc_loop.m` (PI current loops + decoupling + back-EMF feedforward computed
  from the *belief*, one-sample compute delay, V_dc/√3 ceiling),
  `test_electrical.m` — validates τ_e = L/R against the research values
  (0.9 ms wrist / 1.3 ms J1–3), τ_em = Kt·i_q, back-EMF at speed (coupled
  i_d–i_q steady state), the current-loop crossover *emerging* from the PI +
  delay (design point f_sw/20 = 500 Hz; typical ID errors R +3 % / L +8 % /
  Kt +3 % degrade the 2.5 % overshoot to 4.6 % and shift the achieved
  crossover to 540 Hz; tolerance-corner worst case R +10 % / L −20 % /
  Kt +10 % → 5.3 % overshoot, 400 Hz, −9.1 % torque gain — documented in
  `params.m` as a preset), and the flux-weakening check.
  **Result (2026-11-18): PASSED** — τ_e measured 1.30/0.91 ms, i_ss = V/R,
  τ_em = Kt·i_q, coupled back-EMF steady state matched analytically, voltage
  ceiling simulated = analytic (346 rad/s).
  **Result (2026-11-23): parameters re-sourced and verified** against the
  Kollmorgen datasheets (τ_e cross-checked 1.34 / 0.93 ms; all windings
  consistent); winding defaults 06826-D / 05008-C; the FOC now runs on
  identification estimates, never on true plant values.
- **1.2 Mechanical stage:** `params_mech.m` (Gnad per-joint friction +
  flexspline seeds), `two_mass.m` (rotor EOM + stiffening flexspline k(φ)),
  `test_mechanical.m` — steady windup under gravity load (stiffening visible:
  φ/φ_linear = 0.86 at 50 Nm → 0.70 at 100 Nm), the anti-resonance/resonance
  pair (19.5 / 31.0 Hz with the k0 = 1.5e4 seed; formula = control-pkg =
  kick-test FFT), friction terminal velocity (exact), motor-vs-joint encoder
  divergence. **Result (2026-11-24): PASSED** (superseded 2026-12-10: with
  the extracted k0/k2 the pair moves to 34.5 / 54.9 Hz — research item 1).
- **1.3 Electronics layer + integrated plant verification:** the 1c/1d
  content (required, not optional) — `inverter.m`: power stage between
  `foc_loop` and `pmsm` — dead-time offset mapped to d-q via the current
  angle (≈ V_dc·t_dt/T_sw ≈ 0.5–1 V, sign-opposed to phase current), device
  drops folded in, circular clamp tracking the actual bus; plus a one-state
  bus model C·dV_dc/dt = (P_src − P_motor)/V_dc with regen clamp at 55 V
  (C56A) — the piece that makes `voltage_sag` and overcurrent faults
  physical. `sense_current.m`: measurement path only — the drive's
  measurement is the midpoint-sampled AVERAGE (real drives sample at the PWM
  midpoint, rejecting the f_sw ripple), so the default is average + 12-bit
  ADC quantization + bias; the ripple's analytic bound
  Δi_pp ≈ V_dc/(8·L·f_sw) is available as an optional statistics-correct
  injection — feeding the virtual motor-current stream the twin consumes (a
  real 500 Hz UR `tool_data` stream). Cogging Fourier terms and fault hooks
  fold in here.
  Then the FULL reference model is wired end-to-end
  (`foc_loop` → `inverter` → `pmsm` → `two_mass` + Gnad friction) and
  verified open-loop: torque response through the gear, back-EMF at speed,
  resonance and windup intact, effort realism. Deliberately excluded
  (unchanged): switching-level integration (rotor inertia filters f_sw —
  torque sees only the period average), semiconductor transient/loss detail
  (thermal is one-way), hexagon overmodulation (config option only).
  Validation: ripple matches the analytic bound with unchanged average
  torque; dead-time 6th-harmonic at the electrical frequency; bus regen →
  55 V clamp; sag → ceiling drop → torque falloff at speed. Completion of
  1.3 = the Octave reference model is FINAL — the validation oracle for the
  plugin port. **Result (2026-11-25): PASSED** — measurement stats exact
  (bias 0.0203 vs set 0.02, std = ADC lsb/√12, ripple std 0.869 vs analytic
  0.888); dead-time 6th harmonic 0.020 V vs 0.002 V with t_dt = 0 at
  6·f_e = 955 Hz; regen clamps the bus at 55.00 V (diode-isolated supply);
  sag (Vsrc = 40 V) at ω_m = 330 drops i_q 4.99 → 0.61 A (88 % falloff — the
  point sits at the no-FW ceiling, where sag + dead-time leave almost no
  voltage); integrated chain: terminal ω_j 1.5869 rad/s = expected exactly,
  steady τ_fs = pC + pv·ω_j, windup 2.6 mrad. **Step 1 complete.**

Acceptance for step 1: the complete Octave reference (electrical +
mechanical + electronics) passes all stage tests — the validated oracle the
plugin is ported against. Position-loop (JTC PID) tuning is deliberately not
done in Octave.

### Step 2: Plugin development + servo tuning — `actuator_dynamics.cpp`

Three sub-stages; the Octave reference (Step 1) is the validation oracle at
every boundary. The plugin lives in `ur_plant_world` (namespace
`ur_plant_world`, source `src/ur_plant_world/src/`, header
`include/ur_plant_world/`), loaded from `worlds/ur_plant_world.sdf`.

#### 2.1 Plugin framework (empty shell)

- Standard gz-sim system plugin skeleton: `ISystemConfigure`/`ISystemPreUpdate`
  + `GZ_ADD_PLUGIN`, registered in `worlds/ur_plant_world.sdf`.
- Configure: read SDF params (config-file path, `actuator_model`), resolve
  the model's joints. PreUpdate: for each joint, read the `JointForceCmd`
  component (set by gz_ros2_control's GazeboSimSystem), log it (throttled),
  pass it through unchanged (`l0` behavior).
- Build: CMakeLists gets the plugin target
  (`ur_plant_world_actuator_dynamics` shared lib, gz-sim cmake helpers);
  the template's commented plugin target is finally used.
- Acceptance: clean colcon build; headless launch; the plugin loads and
  logs the joints; `example_move.py` behaves exactly as Stage 1 (passthrough
  = no actuator filtering yet).
  **Result (2026-11-25): PASSED** — the plugin loads, resolves the six
  actuated joints lazily (the robot is spawned after world Configure, so
  PreUpdate retries until it appears; the fixed `base_joint` is filtered by
  joint type), logs the gz_ros2_control effort commands, and
  `example_move.py` aborts with the identical Stage-1
  `GOAL_TOLERANCE_VIOLATED` signature — passthrough changes nothing.

#### 2.2 PMSM electrical + mechanical (motor side + flexspline)

- Port `pmsm.m` (i_d, i_q), the FOC current loop (`foc_loop.m`: PI +
  decoupling from the BELIEF, one-sample compute delay, circular clamp), and
  the motor side of `two_mass.m` (θ_m, ω_m, flexspline τ_fs). The LINK side
  is DART's: link inertia/gravity come from Gazebo, NOT the plugin — the
  plugin applies τ_j = τ_fs − (pC·tanh(ω_j/ε) + pv·ω_j) (Gnad joint
  friction) to the joint and reads θ_j, ω_j back from DART.
- Command path: `JointForceCmd` (joint effort) → τ_m* = τ_j*/N + motor
  friction feedforward → i_q* = τ_m*/Kt̂ (the belief, as in the reference).
- Sub-step loop: one integration step per world step (RK4, as in Octave) —
  the world runs at the switching frequency (10 kHz, 2026-12-10), so the
  plugin integrates once per PreUpdate at that rate. Per-joint params
  (R/L/λ/p/N/Jm/k0/k2/d/pC/pv/ε, belief errors) load from
  `plant_config.yaml` — the placeholder `actuator:` block is replaced by the
  real per-joint L2 table (single source of truth; yaml-cpp dependency).
- Acceptance: for a constant effort command, the terminal joint velocity in
  Gazebo (from `/joint_states`) matches the Octave integrated-test
  prediction (N·Kt·i_q − pC)/pv; windup/friction visible in tracking; the
  arm still holds and moves under the JTC with the seeded PID.
  **Result (2026-11-25): PASSED (with one deferral).** The plugin runs the
  cascade correctly — during `example_move.py` the logged chain is exact
  (cmd −45.8 Nm → i_q −4.37 A = τ_j*/N/Kt̂ to 3 digits; windup −2.6 mrad
  under ~46 Nm matches the Octave stiffening scale) — and an l0-vs-l2 A/B
  run proves the physics consumes the resolved torque (the JTC's commanded
  effort range shifts from −41…+8 Nm to −56…+20 Nm when the actuator is in
  the loop). The arm holds the start pose (~zero effort at the near-stable
  upright pose) and `example_move.py` moves it, aborting with the expected
  tolerance signature (PID tuning is 2.4). Two fixes recorded: the plugin is
  now model-attached and declared after `gz_ros2_control` (PreUpdate
  ordering — the world-level plugin read stale commands), and the
  SDF/URDF `actuator_model` takes precedence over the yaml `model:` field
  (the yaml value silently overrode the A/B control run). The explicit
  constant-effort terminal-velocity check is deferred to 2.3, where the
  published state topics make the plugin-vs-Octave comparison mechanical.

#### 2.3 Electronics + state observability

- Port `inverter.m` (dead-time in d-q, diode-isolated bus state, 55 V regen
  clamp) and `sense_current.m` (midpoint-average + ADC + bias) into the
  plugin chain.
- **State publishing:** per-joint gz-transport topics at the world rate
  (10 kHz since 2026-12-10) under
  `/plant/actuator/<joint>/`: motor current (i_d, i_q), motor velocity ω_m,
  bus voltage V_dc, flexspline windup φ, torques τ_em/τ_fs. New entries in
  `bridges.yaml` map them to ROS topics for the twin and for validation.
- Fault hooks reserved: Vsrc / current-limit fields exposed in config so
  the later `fault_injection` plugin can drive them.
- Acceptance: topics publish at the world rate (10 kHz); **plugin ≡ Octave validation**: the
  same effort input sequence → published ω_m/τ_fs/i_q traces match the
  Octave reference (Step 1's integrated test) within numerical tolerance;
  the regen and sag scenarios re-run in Gazebo with matching outcomes.
  `actuator_model: l1` (two-mass, no electrical stage) and `l0`
  (passthrough) remain selectable throughout.
  **Result (2026-11-25): PASSED with two documented deferrals.** Topics
  publish and bridge (25 gz topics at 1 kHz → ROS). A direct
  `/plant/actuator/<joint>/effort_override` (gz.msgs.Double, joint-side Nm,
  NaN = JTC command) was added as the open-loop validation hook, and the
  static equivalence map was verified EXACT at two operating points: stall
  (0.15 Nm override → i_q = τ_j*/N/Kt̂ = 0.014262, τ_fs = τ_j* exactly,
  windup = τ_fs/k₀) and motion (15 Nm → i_q 1.441 = predicted, τ_fs =
  k₀·φ + k₂·φ³). Two real bugs were found and fixed: (1) **double
  friction** — the Stage-1 URDF `<dynamics damping/friction>` still fought
  the plugin's Gnad friction (exactly the hazard Component 5 flagged); the
  URDF dynamics are now removed (an empty `<dynamics/>` is invalid URDF —
  the elements were deleted, not emptied). (2) The literature Coulomb
  smoothing ε = 1e-3 produces a persistent low-speed limit cycle in the
  1 kHz DART exchange; ε is back at the literature 1e-3 (2026-12-11,
  Octave parity — the 0.05 was the exchange workaround, watch for the
  hunting again), with the hunting behavior and a stiction-aware (Lugre) fix
  documented in `plant_config.yaml`. Deferred to the validation stage: the
  open-loop terminal-velocity and regen-to-55 scenarios in Gazebo — the arm
  is dynamically coupled (huge pose-dependent pan inertia, 24 Hz rotor
  ringing), so those clean steady-state checks need the fault-injection
  stage's decoupled setups; both were validated exactly in Octave (Step
  1.3), and the bus state was observed live (source droop under load).

#### 2.4 JTC servo tuning — guide (user-led session)

**Result (2026-12-06): TUNING FINISHED.** Final gains (`plant_servo.yaml`,
the in-plant `plant_servo` PID — see the true-fix section):

| joint | p | i | d | i_clamp |
|---|---|---|---|---|
| shoulder_pan | 6000 | 600 | 10 | 1 |
| shoulder_lift | 15000 | 10000 | 0 | 1 |
| elbow | 6000 | 4000 | 0 | 1 |
| wrist_1 | 150 | 50 | 0 | 1 |
| wrist_2 | 100 | 20 | 0 | 1 |
| wrist_3 | 50 | 5 | 0 | 1 |

Structural outcomes of the session: D-terms zeroed on the gravity-loaded
and wrist joints (the velocity channel stays noisy on the light links);
`i_clamp` reduced to 1 everywhere (the integral contribution is capped at
i·i_clamp Nm — the windup bug recorded in the attribution section); the
wrists tune against their `l0` passthrough joints, J1–3 against the L2
cascade. The seed values and the session plan below are superseded but
kept as the re-tuning guide. (The Octave co-validation below was not
needed — the session tuned directly against Gazebo, which is what the
guide always allowed.)

**Goal.** The documented acceptance band (no vendor spec exists [NF]):
position step responses that look like a real servo at the 500 Hz loop.
Concrete targets for a small step (0.1 rad): rise 10–90 % ≤ 100 ms,
overshoot ≤ 15 %, 2 % settling **50–200 ms** (hard ceiling 300 ms); NO
sustained spectral content at the two-mass mode (34.5/54.9 Hz with the
extracted k₀ — research item 1); holding efforts stay inside the vendor torque ratings
with margin (150 Nm J1–3 / 28 Nm wrist); `example_move.py` completes
without tolerance aborts. These numbers are estimates pending real-robot
step data (recorded as the refinement path).

**What is tuned / what is NOT.**
- TUNED: the JTC PID gains in `ur_plant_controllers.yaml` (both JTCs) —
  seeds: shoulder p=4000/i=400/d=50, elbow 3500/350/40, wrist_1/2
  800/50/10, wrist_3 500/30/5; `i_clamp` must stay below the vendor torque
  ratings.
  (Superseded by the true fix, 2026-11-28: once `plant_servo` exists the
  gains live in `plant_servo.yaml` and the tuning workflow becomes
  yaml-edit + `ros2 param load /plant_servo <config>` — see the true-fix
  section below.)
- NOT TUNED: the actuator params (`plant_config.yaml`) — they ARE the
  plant; changing them changes the thing being tuned. The one sanctioned
  exception: flexspline ζ — raised from 0.03 to **0.15 on 2026-12-11**
  (at 0.03 the plant vibrated violently with the extracted stiffness —
  the sanctioned knob was used, flagged for the closure commit).
- NOT TUNED: the current-loop crossover wc (500 Hz) — part of the actuator
  reference (the FOC, like a real drive, is not a tuning knob here).

**Session plan (one session budget, one joint at a time, headless).**
1. **Baseline.** Run `example_move.py` with the seeds; record the abort
   signature (expected: Stage-1-style tolerance violation, possibly
   joint-4 velocity, partly saturation-limited). This is the reference
   failure to beat.
2. **Single-joint steps.** Order: shoulder_pan (no gravity, decoupled) →
   shoulder_lift / elbow (gravity-loaded) → wrists. Drive small 0.1 rad
   steps through the JTC action interface (a small tuning script, or
   `example_move.py` with a single-joint goal); measure with
   `/joint_states` (500 Hz, ground truth — the standard JSB topic; gz_ros2_control has no remapping support, so the noisy `/plant/joint_states` arrives with the sensors stage) + `/plant/actuator/<joint>/torque` and
   `/windup` (10 kHz since 2026-12-10).
3. **Gain procedure per joint.** Raise P until the step shows ~10–20 %
   overshoot or the torque trace shows the 34.5/54.9 Hz mode ringing (the
   resonance is the ceiling — back off ~30 % if either appears). Add I for
   zero steady-state error (watch for low-frequency hunting — the ε =
   1e-3 smoothing may hunt, 2026-12-11). Add D only if the overshoot cannot be
   tamed by P/I — the effort channel is noisy (500 Hz quantized PID), and
   excessive D excites the resonance directly.
4. **Saturation check.** During the largest planned move, watch
   `/plant/actuator/<joint>/torque` z-component: the resolved joint torque
   must stay inside the vendor ratings with ≥ 20 % margin (the Stage-1
   abort was partly saturation-limited — if the margin can't be reached,
   the fix is trajectory-scale or friction-parameter review, not more
   gain).
5. **Full-trajectory acceptance.** `example_move.py` completes without
   tolerance aborts; record the final gains per joint and the achieved
   step metrics (rise/overshoot/settling) in the controllers yaml
   comments and this plan.

**Recording.** The tuned gains replace the seeds in
`plant_servo.yaml` (or `ur_plant_controllers.yaml` if the session still
runs against the pre-fix stack) with a comment noting the achieved metrics
and the date; this plan's 2.4 gets the result note. If a joint's gains end up
far from the seeds (≥ 3×), record why — that discrepancy is plant
information, not noise.

**Environment note (2026-11-27).** The plant is fully local — the world,
URDF and assets are local files, so nothing needs Gazebo Fuel. But the GUI
launch (`gazebo_gui:=true`) phones `fuel.gazebosim.org` for its model
browser at startup; on a blocked network that fetch can kill the whole
`gz sim` process (GUI + server share one process) and the controller
spawner then waits forever. Fix: dead-end the fuel server in
`~/.gz/fuel/config.yaml` (`url: https://localhost:9`). Headless mode
(`gazebo_gui:=false`) never triggers it and is the recommended mode for
tuning. (Second, rarer killer of the same symptom: launching through the
symlinked workspace path puts a SPACE into the world path — `gz sim` then
fails its local-file check and falls into the same Fuel fallback; fixed in
the launch file by realpath-ing every gz-facing path.)

#### Platform finding (2026-11-28): wrist velocity-limit anomaly in gz_ros2_control/DART

Recorded during the 2.4 session — the JTC aborts on wrist velocity
tolerances trace to a platform-level anomaly, NOT to the plant:

- **Symptom.** The JTC/JSB velocity state for the three wrist joints reads
  ±π (the velocity limit), toggling with the sign of tiny real motions,
  while the joints are meant to stand still. The arm physically thrashes:
  the tool0 accelerometer reads 4.7–36 g at "standstill".
- **Provenance.** Predates the actuator plugin (the Stage-1
  "joint-4 velocity tolerance" abort was this) and reproduces in the
  **pristine upstream sim** (wrist_2 drifts to −π and pins at +π
  velocity).
- **Read paths differ.** gz_ros2_control 1.2.20 reads the joint velocity
  via the physics API, which returns the velocity-limit-saturated value;
  our plugin reads the ECM `JointVelocity` component, which carries the
  true value (the windup stays bounded at mrad — proof). No plugin-side
  component write can fix their read (gz-sim 8's PostUpdate takes a const
  ECM, and PreUpdate writes are clobbered by the physics).
- **The URDF `velocity` limit attribute does not control it** (limits
  10/1000 still read ±π) — the π default lives deeper in the stack.
- **Mechanism (best model).** The stock wrists have zero friction; the
  light joints free-drift into DART's velocity-limit enforcement, which
  limit-cycles them at the limit. The limiter is DART-internal — not
  reachable from the plugin.
- **Interim workarounds (in the plant).** (1) Stiction stick regime in
  the actuator friction (static ≈ 1.3× Coulomb, Stribeck roll-off —
  DISABLED 2026-12-11, the friction now follows the Octave form) so
  rest poses hold like a real gearbox; (2) NaN guards (windup ±0.5 rad,
  currents ±200 A, non-finite reset) so no state can poison the physics;
  (3) **engine-side damping partition** — the three wrist joints carry
  `<dynamics damping="0.5"/>` in the URDF (applied inside DART, where the
  limiter lives) and the plugin's viscous is reduced by the same amount so
  the total viscous still equals the Gnad table: this cut the physical
  thrash ~50× (tool accel 36 g → ~1 g) but only reshapes the limiter's
  cycle rather than eliminating it — the ±π READ junk persists in some
  form at every knob setting; (4) the URDF velocity limit is raised to
  10.0 because the limiter's enforcement is unstable near the real
  180 °/s limit (commanded-velocity realism then comes from the JTC
  splines + actuator torque limits); (5) controller-side: raise the JTC's
  stopped_velocity_tolerance for the wrists (0.2 → 3.2) and/or zero the
  wrist D-gains (the velocity channel is noise; the position state reads
  correctly).

**Final resolution (2026-12-06, updated 2026-12-11):** see the T6 record
below — all six joints run the full L2 cascade with the URDF velocity
limits at 1e6 (limiter unreachable). The interim workarounds above are
superseded: the wrists returned to L2 at the 10 kHz world step
(2026-12-11); stiction is DISABLED in the plugin (2026-12-11 — the
friction follows the Octave form).

#### Wrist-velocity attribution (2026-12-03) — three layers, one DART bug

After the ECM-only rollback (2026-12-02) and the Kp-reduction session
(2026-12-03, wrists 1/2 fixed), the residual wrist behavior is attributed
to three stacked layers — recorded so the next session doesn't re-blame
DART for everything, or re-blame the gains for the DART bug:

1. **DART's velocity limiter mishandles the light wrist inertias (the
   platform bug).** The limiter is a state clamp with no force — nothing
   shows in the transmitted wrench, and no controller gain can touch it.
   It engages only on the wrists because the 1 kHz solver's velocity
   spikes scale as 1/I; the light links are the only joints that poke
   above the URDF limit. Characterized twice: the full limit cycle (real
   bang-bang between the position limits at ~8.31 rad/s, zero wrench) and
   the **±π READ JUNK** — velocity report pinned at ±3.142 toggling at
   ~500 Hz while the joint is physically still (2026-12-02 capture:
   wrist_3 position range 0.003 rad over 10 s vs velocity std = π). The
   497 Hz "plant-internal component" first misread as current-loop
   content IS this ±π square wave — its fundamental is 4·π/π = 4 rad/s,
   matching the measured 3.31. FINE STRUCTURE (found 2026-12-03): the
   phantom is NOT confined to the velocity channel — the ECM POSITION
   advances in steps of exactly ±limit·dt at ~500 Hz (the limiter
   integrates the clamped velocity into the position state), which is why
   T6.1's position differentiation reproduces the phantom faithfully.
   REFRAME (2026-12-03): the phantom and the mechanical cycle of layer 3
   below are two faces of one instability — the limiter was accidentally
   throttling the cycle by state mutation (see the measurement results).
2. **Servo instability (ours, now fixed).** The bang-bang ±28/±150 Nm
   effort and the NaN blowup were closed-loop: workaround-era gains above
   the loop's phase margin (wrist_1 limit cycle at 59 Hz — a loop
   frequency, not solver noise), the `i_clamp` semantics bug (the
   integral STATE is clamped, so i·iClamp can exceed the effort limit
   ~100× — no effective anti-windup), and D-terms fed by layer-1 junk.
   Fixed by the 2026-12-03 Kp reduction: wrist_1 [400,40,5,4], wrist_2
   [200,20,5,2] (residual wrist velocity magnitude ≤ 0.5 vs
   shoulder/elbow — genuine jitter, not a limit cycle).
3. **Plant realism, working as designed (not a fault).** The two-mass
   modes (34.5/54.9 Hz on J1–3 with the extracted k₀; the wrist pair at
   ~345/359 Hz is live again since the wrists returned to L2,
   2026-12-11), rotor thrash under bang-bang torque, and
   stick/slip chatter are the model doing its job — they are simply
   loudest on the wrists because every effect scales as 1/I. ONE
   EXCEPTION: the wrist_3 runaway cycle (rotor at 3× rated motor speed,
   FOC fully saturated) is a missing-enforcement gap, not realism — the
   real drive would never allow it; T6.3 (below) closes it.

**Measurement results (2026-12-03) + revised fix direction** (replacing
the handoff §6.B engine route — verified dead: no plugin-accessible
live-engine pointer in gz-sim 8, and `Instantiate` yields fresh empty
instances):

1. **Plugin publishes the TRUE joint velocity (T6.1 — DONE).** Differentiates
   the ECM `JointPosition` at the world rate (10 kHz since 2026-12-10) with
   light EMA smoothing (`vel_alpha` in `plant_config.yaml` `actuator:`,
   default 0.5 at 1 kHz; retuned to 0.09 for the 10 kHz world step — the
   same ~1.5 ms time constant);
   published as `joint_velocity` and used for every internal consumer
   (stribeck, φ̇, rotor coupling, rotor init).
2. **Make the DART clamp unreachable (T6.2 — DONE, one revision).** The
   URDF `velocity` attribute IS read by the limiter (verified: limit 10
   produced phantom position steps of exactly ±10·dt — the phantom
   amplitude equals the limit value). Raising the limit only enlarges the
   phantom — the limiter is a latching relay that sustains itself at
   whatever value is set. The limit is now **1e6 rad/s on the J1–3
   joints**: no real transient can reach it (the excitation kicks are
   bounded by the plugin's ±80 Nm flexspline clamp ≈ 16 rad/s per step on
   the lightest link), so the relay can never engage there. All six
   joints now carry 1e6 (2026-12-11 — the wrists returned to L2 at the
   10 kHz world step; stable with vendor 3.14 limits too, then raised).
3. **The unmasked mechanical cycle (the key 2026-12-03 finding).** With
   the phantom gone, wrist_3 (and only wrist_3) runs a REAL limit cycle
   at every gain setting (d=0 and P=10/i=1/d=0 both tested —
   gain-immune): link velocity ±43.5 rad/s at ~500 Hz, motor velocity
   ratcheted to ±930 rad/s (3× the rated 317), flexspline windup pinned
   at the ±80 Nm clamp, servo effort saturated ±28. Mechanism: the FOC
   current loop runs fully saturated once the rotor exceeds rated speed
   (back-EMF ~76 V against the 27.7 V ceiling) → the ±i_max current
   ratchets the rotor → windup slams the flexspline clamp → the tiny
   wrist_3 inertia turns it into the ±43 rad/s swing. The servo is not
   the driver (its 500 Hz sampling merely aliases the swing into a DC
   error that pins its effort).
4. **T6.3 — speed enforcement in the plugin (IMPLEMENTED; final form in
   the outcome block below).** With the limiter gone from the L2 joints
   nothing enforces speed, and the real UR's drive does exactly this
   through torque.

**T6 outcome (final, 2026-12-06):**

- **The wrist joints ran per-joint `model: l0` 2026-12-03/06 — REVERSED
  2026-12-11:** at the 10 kHz world step the wrists are STABLE under the
  full L2 cascade, so all six joints run L2 again. The two wrist
  blockers dissolved with the model changes: the flexspline-yield relay
  disappeared with the yield-saturation removal (Octave parity), and the
  limiter phantom cannot latch (the wrists were stable even at vendor
  3.14 limits before all six were raised to 1e6). The l0 era's trade-off
  (wrists without friction/windup/fault signatures) is thereby RETIRED.
  Note: with the yield saturation removed, the URDF effort="28" on the
  wrists now acts as a ±28 Nm vendor-rating clamp on the applied torque
  (DART enforces it) — the effective backstop.
- **All six joints keep the full L2 cascade** with the URDF velocity
  limit at 1e6 (limiter unreachable everywhere). The overspeed protection (the final form of
  4a/4b): when |ω_m| > N·v_max (N·3.0 = 303 rad/s) the drive hard-switches
  the current reference — i_q* → 0, the previous i_q* redirects to the
  d-axis (`i_d* = old i_q*`, field weakening) — and a constant joint-side
  brake torque `brake_max_m × N ≈ 101 Nm` is subtracted in the resolved
  stage. The earlier proportional rotor-side brake and the
  reference-scaling derating are superseded (they could not stop
  DART-driven link overspeed on the wrists). `v_max: 3.0` (rounded vendor
  3.1416); `derate_band` remains in config but is unused by the
  switch-style logic.
- **Suppression history (why l0):** the LINK relay (amplitude =
  tau_fs_max / viscous = 80/1.9 ≈ 43 rad/s, confirmed to 3 digits)
  resisted every attempt: the proportional joint-side brake NaN'd DART
  (hard knee + lagged velocity ratcheted the light link), the torque
  low-pass and the Maxwell spring either destabilized the two-mass modes
  or slowed the relay without shrinking it. Removing the relay element
  (the flexspline) for the affected joints is the only provably stable
  option. The Maxwell code was REMOVED 2026-12-11 (Octave parity — see
  the design decisions).
- **Verification (2026-12-03, wrist_3):** hold velocity std 0.029 rad/s
  (was ~43), effort ±0.2 Nm (was pinned ±28), `joint_step.py` 0.1 rad →
  `error_code=0`. The 2.4 tuned gains were then applied across the board
  with the same calm result (2026-12-06).
- **Process lesson:** gz-transport allows duplicate `effort_override`
  publishers, so a zombie `plant_servo` from an unclean shutdown silently
  interleaves its (old-gain) effort with the live one — several
  "gain-immune" observations were contaminated this way. Always verify a
  single servo process before trusting runtime gain tests.
- **DISABLED for the physics-engine A/B (2026-12-10):** the derating +
  field-weakening + joint-side brake block in `StepJoint` is commented
  out (the L2 joints now run the plain i_q* reference with no brake); the
  config keys are kept for re-enabling. Combined with the world-rate move
  to 10 kHz (sub-steps removed), the plant is prepared for the engine
  experiments.

#### True fix (revised 2026-11-28) — in-plant servo; drop gz_ros2_control

The platform bug lives in the one component whose read path the plant
cannot reach. The real robot's 500 Hz servo is internal to the robot, so
the plant takes the same shape: the JTC moves into the plant and
gz_ros2_control is deleted entirely. The three numbered items are the
skeleton; the subsections below are the full design (expanded
2026-11-28).

The full trajectory-execution path after the conversion — NOTHING on it
touches gz_ros2_control, so the removal is permanent, covering trajectory
execution and holding alike:

    example_move.py / joint_step.py / test_gz.py / MoveIt
        → plant_servo  (FollowJointTrajectory action, SAME name and type)
        → spline interpolation → 500 Hz PID (yaml gains)
        → /plant/actuator/<joint>/effort_override  (gz topics)
        → actuator plugin (FOC + flexspline + friction)
        → DART

Role coverage — everything gz_ros2_control did is replaced, not just the
holding loop:

| gz_ros2_control role | Replacement |
|---|---|
| JTC (interpolation, tolerances, action) | `plant_servo` |
| joint_state_broadcaster (`/joint_states`) | `plant_servo` republishes from the plugin's position topics |
| hardware interface (read states / write effort) | the actuator plugin does this natively (ECM reads + resolved torque) |

Compatibility note worth remembering: the action stays at the EXACT name
`/scaled_joint_trajectory_controller/follow_joint_trajectory` — that name,
not API similarity, is what makes the existing clients (`example_move.py`,
`joint_step.py`, the bagging workflow) work with zero changes.

##### 1. `plant_servo` node (rclcpp, ~400 lines, `ur_plant_bringup`)

Placement: `src/ur_plant_bringup/src/plant_servo.cpp` + `config/plant_servo.yaml`.
It replaces the controllers yaml and the controller_manager spawners that
already live in that package, and sits next to its own config. New deps on
`ur_plant_bringup`: rclcpp, control_msgs, sensor_msgs, gz-transport (the
control path); `ur_plant_description` is already a dep (config lookup).

Control loop:

- 500 Hz timer on the **sim clock** (`use_sim_time: true`). The world pins
  RTF 1.0, so sim time ≈ wall time; under load the loop slows WITH the
  physics instead of fighting it. Never a wall timer — that would break
  determinism the moment RTF drops below 1.
- **Feedback (gz-transport, direct):** subscribe to the plugin's new
  `/plant/actuator/<joint>/joint_position` and `joint_velocity` topics
  (the world rate — 10 kHz since 2026-12-10, true ECM values — see item 2). This bypasses the ros_gz_bridge
  on the control path (shortest loop, no bridge hop); the SAME topics are
  bridged to ROS independently for the twin and for validation — the
  control path and the twin path never share a queue.
- **PID per joint at 500 Hz** (gains ported 1:1 from the current
  scaled-JTC block; the yaml is re-read at runtime — Jazzy has no
  `ros2 param reload` subcommand, so the tuning workflow is
  `ros2 param load /plant_servo <config>`):

      e  = q_des − q_j            (plugin position)
      τ* = clamp( p·e + clamp(i·∫e dt, ±i_clamp) + d·(ω_des − ω_j), ±effort_limit )

  D-term on the **joint velocity** (plugin `joint_velocity`), not the
  error derivative — the ±π limiter garbage cannot exist on this path,
  and there is no differentiation noise. `i_clamp` stays below the vendor
  ratings; `effort_limit` comes from `plant_config.yaml`
  `models.<ur_type>.effort_limits` (150/150/150/28/28/28 Nm on ur5e).
- **Output:** publish the six effort setpoints on the existing
  `/plant/actuator/<joint>/effort_override` gz topics at 500 Hz — at all
  times, trajectory execution and holding alike (idle = hold the current
  setpoint, like a real servo). The plugin's override-wins logic already
  treats a non-NaN override as the command; the NaN passthrough stays for
  the 2.3 open-loop A/B validation.
- **Staleness guard:** if plugin feedback stops (no fresh
  `joint_position` for > 100 ms), freeze the last effort and warn — the
  safety state machine stays deferred; this only prevents driving blind.
  The same freshness requirement gates goal acceptance: the servo does
  not accept a goal until it has seen at least one fresh sample for all
  six joints (the JTC-equivalent of waiting for initialized hardware).

Drop-in action contract — the SAME
`control_msgs/action/FollowJointTrajectory` at
`/scaled_joint_trajectory_controller/follow_joint_trajectory`, the name
every current client already uses: `joint_step.py`, the official
`ur_robot_driver` example client `example_move.py`
(`/opt/ros/jazzy/lib/ur_robot_driver/example_move.py` — sends two
back-to-back two-point goals), the upstream `test_gz.py`, and MoveIt
trajectory execution):

- Goals must name all six joints (`allow_partial_joints_goal: false`
  semantics) → else `INVALID_JOINTS` (-2); stale header stamp →
  `OLD_HEADER_TIMESTAMP` (-3). **A zero/unset header stamp means "now"** —
  all three clients send stamp 0, so a naive stamp comparison would
  reject every goal (pin the exact rule against JTC 4.42.1 in T3).
- **Single-point goals** (the `joint_step.py` tuning case): quintic
  rest-to-rest from the current state over `time_from_start`, zero
  boundary velocity/acceleration — the JTC default.
- **Multi-point goals** (the `test_gz.py` and `example_move.py` case):
  per-segment quintic with continuous position and velocity at the via
  points; explicit `velocities` in a point are honored, otherwise
  spline-derived. A newly accepted goal preempts the in-flight one (JTC
  semantics — `example_move.py` sends its two goals back-to-back).
- **Velocity clamp** to `plant_config.yaml` `velocity_limits` — the URDF
  `velocity` attribute stays raised at 10.0 (the DART-limiter workaround),
  so commanded-velocity realism comes from HERE, not the URDF.
- **Tolerances:** per-joint goal/path tolerance and
  `stopped_velocity_tolerance` from the yaml; abort with
  `GOAL_TOLERANCE_VIOLATED` (-5 — the exact tuning signal `joint_step.py`
  reports as the step response) or `PATH_TOLERANCE_VIOLATED` (-4);
  `goal_time` supported. Cancel → hold the current setpoint. (Verify the
  exact cancel-result code against the JTC 4.42.1 source during
  implementation — clients don't depend on it, but mirror it.)
- **Compatibility surfaces:** action feedback at 500 Hz;
  `/scaled_joint_trajectory_controller/controller_state`
  (`control_msgs/JointTrajectoryControllerState`) at 100 Hz, mirroring
  the old `state_publish_rate` — the tuning bags and tooling read it.
- Speed scaling is NOT re-implemented: the plant config already sets
  `speed_scaling_interface_name: ""` (disabled).

Ground-truth republish: `/joint_states` (`sensor_msgs/JointState`,
reliable QoS) at 500 Hz — position + velocity from the plugin topics,
effort from the plugin `/torque` z-component (the resolved joint torque),
stamped with sim time. This preserves the twin's ground-truth contract
verbatim (the standard JSB topic, 500 Hz, same fields).

##### 2. Plugin additions (`ur_plant_world`, ~10 lines)

- Publish `/plant/actuator/<joint>/joint_position` AND
  `joint_velocity` (gz Double, at the world rate — 10 kHz since
  2026-12-10) — both are already read from the
  ECM every PreUpdate (the command pre-read in
  `actuator_dynamics.cpp`); publishing is two lines per joint. Velocity
  is published instead of differentiated in the servo: it is the true
  ECM value and needs no filtering.
- **Initial pose — design decision (2026-12-02): the plant starts at the
  all-zero pose, by choice.** No initial-pose reset is applied: the
  plugin does NOT set `JointPositionReset`, the URDF carries no
  `initial_value`, and nothing consumes `initial_positions` from
  `plant_config.yaml` (that key is vestigial — kept for reference). With
  gz_ros2_control gone the arm spawns with every joint at 0 — the
  near-vertical, near-balanced configuration — and the in-plant servo
  holds it there until a goal arrives. (Replaces the earlier plan to port
  the old stack's `initial_value` application into the plugin: dropped by
  design, not pending.)
- Bridges: add GZ_TO_ROS entries for `joint_position`/`joint_velocity`
  (twin ground truth + validation; the servo's control path does not
  use them).

##### 3. Delete gz_ros2_control

- **URDF:** remove the entire `<ros2_control>` block (the
  `gz_ros2_control/GazeboSimSystem` hardware plugin and the six joints'
  command/state interface lists). The `<gazebo>` actuator-plugin block
  and the three sensor blocks stay.
- **Launch:** remove the JSB spawner (+ its rviz delay handler) and the
  two initial-joint-controller spawners; add the `plant_servo` Node with
  `--params-file config/plant_servo.yaml`; replace the
  `controllers_file` argument with `servo_config_file`. Keep `ur_type`,
  `gazebo_gui`, `launch_rviz`; keep `activate_joint_controller`, mapped to
  a servo parameter (accept goals on/off) so callers passing it don't
  break.
- **Config:** delete `config/ur_plant_controllers.yaml`; port its
  scaled-JTC gains block verbatim into `plant_servo.yaml` (gains,
  tolerances, rate, per-model effort/velocity limits).
- **Keep:** the bridges (sensor + actuator entries unchanged), the URDF
  sensor blocks, `robot_state_publisher`, tf, `bag_qos.yaml` (the servo
  publishes `/joint_states` reliable, same as the JSB did).
- **Cleanup targets:** the "declared after gz_ros2_control" comments in
  the actuator plugin header and `ur_plant_world/README.md`; the
  `bag_qos.yaml` note about the broadcaster remap; the l0 branch's
  `JointForceCmd` read now sees zeros (nothing writes it) — keep the read
  for A/B passthrough or drop it, decided at implementation time.

##### Implementation order (every step leaves the plant working)

- **T1 (additive):** plugin publishes `joint_position`/`joint_velocity`;
  bridges entries. Gate: topics at 1 kHz, gz_ros2_control path untouched.
  **Result (2026-11-29): PASSED** — all 12 gz topics live and bridge to ROS
  at 1000 Hz (measured 999.9–1000.3 Hz); `/joint_states` holds at 500 Hz
  with the full gz_ros2_control stack (controller_manager, JSB, scaled JTC)
  untouched; start-pose values sane (shoulder_lift ≈ −1.59, wrist_1
  ≈ −1.67 rad while holding). The plugin publishes in every actuator model
  (l0/l1/l2) — the feedback path does not depend on the model.
- **T2 (additive):** `plant_servo` node + config + launch entry, started
  in `servo_mode: monitor` — full feedback path live, publishes to a
  debug topic `/plant/servo/joint_states` (NOT `/joint_states` — the JSB
  still owns it; two publishers on one topic would interleave streams and
  defeat the cross-check), writes NaN overrides (passthrough). Gate: the
  debug stream matches the JSB stream during a `joint_step.py` run;
  `ros2 param reload` works; `controller_state` publishes; gz-transport
  hop latency measured (see risks).
  **Result (2026-11-30): PASSED** — monitor mode: debug
  `/plant/servo/joint_states` at 500 Hz matches the JSB stream (wrist_3
  identical to 13 significant digits during a live `joint_step.py` run);
  `/plant/servo/controller_state` at 100 Hz; gz hop measured mean
  1.000 ms / max ~2.2 ms over 10k messages; the old stack untouched (the
  JTC still answers `joint_step.py` with the known workaround-era abort).
  Two design refinements recorded during implementation: (1) monitor mode
  owns NOTHING under the real names — debug topics under `/plant/servo/`
  and no action server (two servers on one action name would split
  clients between them); active mode binds the real names in T3.
  (2) Jazzy has no `ros2 param reload` subcommand — the tuning workflow is
  `ros2 param load /plant_servo <config>` (verified: set→load→restored).
  One bug found and fixed: the controller_state timer was 100 ms (10 Hz)
  instead of 10 ms (100 Hz) — caught by the gate's rate check.
- **T3 (the switch, one commit):** `servo_mode: active` + the
  gz_ros2_control deletion (URDF block, spawners, controllers yaml) +
  plugin initial-pose reset (the reset was then DROPPED — 2026-12-02, the
  zero-pose start is the design; see the Plugin-additions section); the
  servo's ground-truth republish switches
  from the T2 debug topic to `/joint_states`. Gate: `joint_step.py` on
  all six joints (result codes 0 / -5 only), a `test_gz.py`-style 3-point
  goal completes SUCCESSFUL, and the 2.3 open-loop `effort_override`
  equivalence checks re-run clean.
- **T4 (tuning + workaround review):** Octave co-validation first
  (below), then the Gazebo tuning session via the reload workflow; record
  the final gains in `plant_servo.yaml`. Roll back the CONTROLLER-side
  workarounds (`stopped_velocity_tolerance` 3.2 → 0.2, restore wrist
  D-gains). The engine-side wrist damping partition
  (`<dynamics damping="0.5"/>` + plugin pv reduced by the same amount) is
  a **measured decision after the conversion, not an assumption**: the
  read garbage dies with gz_ros2_control by construction, and with no
  velocity-command writer left (the holding excitation disappears) and
  the limit already raised to 10, the physical limiter cycle should
  rarely engage — so remove the damping and restore the plugin's pv to
  the full Gnad values, then measure (tool accel + wrist positions over a
  few minutes). Clean → keep it dropped; if the 250 Hz solver jitter on
  the light wrists still walks the joints, keep a minimal value. Either
  way it is a one-line config change (the partition was physics-neutral).
  Stiction and the raised URDF velocity limit stay — stiction holds the
  pose against the residual DART jitter on the light wrist inertias.
  **Result (2026-12-06): TUNING FINISHED** — final gains in
  `plant_servo.yaml` (see 2.4); the wrists run l0, J1–3 keep the 1e6
  limits and the final overspeed switch + joint-side brake.
- **T5 (cleanup):** comments/READMEs; remove dead launch arguments;
  update 2.4's recording notes, the parent plan's topic contract
  (`joint_position`/`joint_velocity`, `controller_state` now servo-owned)
  and the `ur_plant_world` README.

##### Octave co-validation — `octave/actuator/test_servo.m`

Position-loop tuning in Octave was deliberately excluded from Step 1
because the real 500 Hz JTC lived in the sim. With the servo now part of
the plant, that exclusion dies: replicate the servo loop (500 Hz discrete
PID + one-interval gz-transport hop + the plugin's 1 ms command cadence)
against the existing reference chain (`foc_loop` → `inverter` → `pmsm` →
`two_mass`), link side = the Step-1.3 integrated-test link model with a
constant gravity load per joint. Check the 2.4 acceptance band (rise
≤ 100 ms for 0.1 rad, overshoot ≤ 15 %, settling 50–200 ms, no sustained
19.5/31 → 34.5/54.9 Hz content) BEFORE the Gazebo session — the C++ port is the same
algorithm, so the Gazebo tuning becomes verification + fine-tuning, the
same relationship 1.1–1.3 had with the plugin port.

##### Why this over the patch (gains / costs / risks)

- Gains: the ±π velocity garbage cannot reach the controller — we ARE the
  controller, and the feedback is our chosen source (plugin ECM values,
  never the limiter-saturated read); runtime-tunable gains; Octave
  co-validation of the servo PID against the 1.3-era oracle; the actuator
  cascade, stiction, guards and fault hooks are untouched.
- Costs: re-implementing the JTC semantics (interpolation, tolerances,
  abort statuses — well-understood, ~400 lines); stock controller_manager
  tooling disappears (irrelevant for the twin; replaced by
  `controller_state` + servo logging).
- Risks: gz-transport hop latency/jitter on the control path — measure in
  T2; the plugin already holds the last value between messages, and a
  ~1 ms hop matches the real robot's 2 ms discrete loop. Action-semantics
  drift vs JTC 4.42.1 — pin against the ros2_controllers source in T3;
  `joint_step.py` and `test_gz.py` are the acceptance clients. Lost
  controller_manager introspection (pal_statistics topics) — the tuning
  bag schema changes slightly; re-record baseline bags in T3.

##### Open items for the conversion

Decisions taken in this review (recorded; adjust if a client contradicts):

- **Drop the `forward_velocity_controller` / `forward_position_controller`**
  — no current client uses them; the action covers the twin's needs.
  Re-add as servo modes only if a client appears.
- **Host the scaled action only** — the plain JTC name
  `/joint_trajectory_controller/follow_joint_trajectory` is not hosted;
  an alias is trivial to add if a tool needs it.
- **`initial_joint_controller` launch argument stays declared as a no-op**
  (the servo always starts in hold mode); existing callers keep working.
- **Commanded-effort ROS topic:** bridged GZ_TO_ROS as
  `/plant/actuator/<joint>/effort_command` (2026-12-01) — the servo's
  PID output is visible to the twin for validation; the gz-side
  `effort_override` topics remain the control path.

Recorded optional feature (2026-12-01, not required for the twin):

- **Diode-regen conduction path** — the drive model has no passive
  regeneration: when the back-EMF exceeds the bus (a free-spinning rotor
  during the open-loop fall, ~400 V vs the 48 V bus), the FOC voltage
  saturates and the current is bounded by the `i_max` clamp instead of
  flowing through the inverter's freewheeling diodes into the bus (regen
  braking of the rotor + the 55 V clamp). Implementing the conduction
  path would add regen braking and bus-energy realism; the current clamp
  is the accepted stand-in.

- **Remove DART's velocity-limit mechanism (CLOSED 2026-12-06, final
  2026-12-11):** the limiter's state clamp limit-cycles the light wrist
  joints (bang-bang between the position limits at ~8.31 rad/s, zero
  transmitted wrench, gain-immune) AND saturates the velocity REPORT at
  ±π on a physically still joint (~500 Hz toggle; full characterization
  in the attribution section). The `SetJointVelocityLimitsFeature` route
  is DEAD (no plugin-accessible live engine in gz-sim 8). Final
  resolution: all six joints carry 1e6 rad/s limits (limiter
  unreachable) and run the full L2 cascade (the wrists returned to L2 at
  the 10 kHz world step, 2026-12-11); the plugin publishes the TRUE
  velocity (differentiated position, T6.1); the overspeed enforcement
  (field weakening + joint-side brake) is DISABLED 2026-12-10 for the
  physics-engine A/B — see the T6 outcome block.

Verification items to close during T2–T4 (each has a pointer above):

- JTC cancel-result code value and zero-stamp header semantics — pin
  against the JTC 4.42.1 source in T3.
- ~~`JointPositionReset` lands before the first physics step~~ — DROPPED
  (2026-12-02): the zero-pose start is the design; no reset is applied.
- ~~gz-transport hop latency/jitter on the control path~~ — measured in
  T2: mean 1.000 ms / max ~2.2 ms over 10k messages.
- ~~Keep or drop the l0 `JointForceCmd` read~~ — KEPT: the per-joint l0
  passthrough consumes it (the three wrists run l0, 2026-12-06).
- Add the new topics (`joint_position`, `joint_velocity`,
  `controller_state`) to `bag_qos.yaml` when T3 re-records the baseline
  bags.
- ~~Wrist damping partition — measured decision in T4~~ — RESOLVED
  2026-12-11: all six joints take their viscous from the plugin `pv`
  (the URDF `<dynamics>` are commented out everywhere); the wrists
  returned to L2 at the 10 kHz world step.

#### Fallback — local gz_ros2_control patch (plan B, no waiting for upstream)

Kept as the escape hatch if the true fix stalls on an unknown (e.g. action
fidelity or gz-transport behavior) — T1/T2 are additive and remain
compatible with this path:
1. Source: ros-controls/gz_ros2_control tag 1.2.20 (a plain ament package).
2. Patch the velocity read in `gz_system.cpp`: fill the velocity state
   interface from the ECM `JointVelocity` component (true value) instead
   of the limiter-saturated physics-API value; depending on what the
   source shows, also suppress the zero-velocity holding writes for
   joints that already receive force commands.
3. If the source shows DART itself limit-cycling (the 4.7–36 g thrash is
   real dynamics), the second patch point is the gz-physics DART plugin —
   same local-build approach.
4. Build into the workspace overlay (colcon), pin the patch file in the
   repo, verify with the upstream reproduction (launch the pristine
   `ur_simulation_gz` headless — the wrists pin at ±π within seconds).
5. File the upstream issue with the reproduction as a by-product.

### Step 3: TBD — fault injection → sensors → thermal → README (ordering TBD)

# Finding: rotor/link split-coupling instability (2026-12-16)

> Status: **CONFIRMED FINDING — fixed (2026-12-16): symmetric old-old
> ordering implemented; residual ε-smoothing chatter open.** The actuator
> plugin's previous rotor/link ordering was linearly unstable at the 10 kHz
> world step on the light wrists; the plant's raw state was contaminated.
> The EMA-differentiated velocity and the nonlinear friction/stiction mask
> it today, but it is a real plant-numerics bug and must be fixed before
> the controller work relies on raw encoder data.
>
> Verification setup:
> [`octave/coupling_test/test_split_coupling.m`](../octave/coupling_test/test_split_coupling.m)
> (new test; reads the reference model in `octave/actuator/`, modifies
> nothing there).
> Related: [`monolithic_flexspline_option.md`](monolithic_flexspline_option.md)
> (the full architectural alternative),
> [`controller_architecture.md`](controller_architecture.md),
> [`plan_stage2_realism.md`](plan_stage2_realism.md),
> [`plan_realistic_ur_plant.md`](plan_realistic_ur_plant.md).

## 1. Summary

Each joint's two-mass dynamics is split between two integrators: the
actuator plugin integrates the **rotor** (`thM`, `wM`, electrical state)
and DART integrates the **link**. The plugin's current ordering is:

1. `StepJoint` — rotor RK4 with the **link state frozen** at the start of
   the tick (`thJ`, and `wJ = wJObs`, the EMA-differentiated velocity,
   `vel_alpha = 0.09`);
2. the resolved torque `τ_fs = k₀φ + k₂φ³ + d·φ̇` is computed from the
   **new** rotor state and the **old** link state, and
   `τ_J = τ_fs − fric` is written to DART as a constant torque for the
   tick;
3. DART integrates the link under that constant torque (semi-implicit
   Euler-like).

This is a Gauss-Seidel ordering: the rotor sees the old link, while the
link sees the **new** rotor and the old link — a one-sided,
half-step-advanced spring feedback.

In Octave, at `dt = 1e-4` with the real `wrist_3` bare-link inertia
(`J_l = 2.576e-4 kg·m²`, two-mass mode ≈ 2.15 kHz, `ω·dt ≈ 1.35`), the
linearised closed loop is **unstable**: a small windup perturbation grows
without bound (and the nonlinear `k₂` case diverges to NaN). With the
exact plugin stiction law and a small perturbation, the growth is bounded
into a sustained oscillation of **~2.85 rad/s rms** — the same order as
the raw `JointVelocity` jitter measured in Gazebo on 2026-12-15 on
`wrist_3` (std 1.64 rad/s, max 4.59 rad/s).

The predictor-corrector / mid-step evaluation is stable in every test;
the symmetric old-old ordering is also stable; the monolithic option
(flexspline as a compliant joint in DART) removes the split entirely.

## 2. The mechanism

- The model is a two-mass system: rotor inertia `J_m`, gear ratio `N=101`,
  reflected `J_m·N² = 0.122 kg·m²` (wrists), flexspline `k₀ = 4.7e4`,
  `k₂ = 1.8e10`, `d = 6.25` (wrists), link inertia `J_l`.
- The link torque is `τ_J = τ_fs − fric`, with
  `τ_fs = k₀φ + k₂φ³ + d·φ̇`, `φ = θ_m/N − θ_l`, `φ̇ = ω_m/N − ω_obs`.
  Because `ω_obs` is the EMA of the differentiated joint position
  (`vel_alpha 0.09`, ~1.5 ms), the damping feedback is filtered/lagged
  while the position feedback is immediate.
- Using the **new** rotor state in `τ_fs` gives the link a spring force
  that anticipates the rotor's motion by a half-step relative to the
  symmetric scheme. On the light wrist the resulting discrete mode leaves
  the unit circle (anti-damping); the growth is fastest on `wrist_3`
  because its link inertia is the smallest (`ω·dt = 1.35`), slower on
  `wrist_2`/`wrist_1` and the shoulder/elbow (still unstable, just slow).

| joint | `J_l` about its axis | two-mass frequency | `ω·dt` at 10 kHz |
|---|---|---|---|
| shoulder/elbow | ~1.0 | ~55 Hz | ~0.03 |
| wrist_1 | ~1.6e-3 | ~850 Hz | ~0.5 |
| wrist_2 | ~1.3e-3 | ~950 Hz | ~0.6 |
| wrist_3 | 2.576e-4 | ~2.15 kHz | **~1.35** |

## 3. Octave verification

Test: [`octave/coupling_test/test_split_coupling.m`](../octave/coupling_test/test_split_coupling.m)
— run from that directory with `octave -q --no-gui test_split_coupling.m`.
It mirrors the plant: rotor RK4 with the frozen link, `wJObs` EMA
(`alpha = 0.09`), link semi-implicit Euler, `τ_fs` computed from the
scheme's states. It compares four schemes at `dt = 1e-4`:

| scheme | `τ_J` uses |
|---|---|
| `full` | monolithic RK4 of both masses (Octave reference `rk4_mech`) |
| `split` | old rotor + old link (symmetric one-step lag) |
| `seq` | **new rotor + old link — the current plugin ordering** |
| `mid` | predictor-corrector: rotor RK4 with the link moving linearly across the stages; `τ_J` at the predicted mid-step state |

Wrist_3 bare link (`J_l = 2.576e-4`, `k₀ = 4.7e4`, `k₂ = 1.8e10`,
`d = 6.25`); rms of joint velocity over the late window after the
transient:

| test | `full` | `split` | `seq` (current) | `mid` (fix) |
|---|---|---|---|---|
| linear, 2 s, `φ₀ = 1e-4` | decays to 0 | 2.3e-18 (decays) | **9.7e10 (grows)** | 1.6e-6 (decays) |
| nonlinear `k₂` on, `φ₀ = 5e-4` | decays to 0 | 3.8e-18 (decays) | **NaN** | 6.2e-5 (decays) |
| control: generic wrist `J_l = 0.01` | decays | 2.7e-18 | **2.0e11 (grows)** | 1.5e-6 |
| control: shoulder `J_l = 1.0` | decays | 5.4e-6 | **1.4e-3 (grows 5.5×)** | 1.5e-7 |
| stiction, unperturbed stick hold | — | stable | stable | stable |
| stiction, perturbed `w_j0 = 0.02` | — | 5.2e-9 | **2.85 rad/s** | 4.2e-5 |

Notes:

- The **unperturbed** stiction case sits exactly in the stick band
  (`fric = clamp(τ_fs, ±1.3·pC)` cancels the spring torque), so the loop
  is masked; a perturbation — which the servo / real motion provides —
  brings the `seq` instability out.
- The `seq` instability is **not wrist-only**: it appears on every joint
  in the control cases; the light wrist merely has the fastest growth.
- `mid`'s late residual (~1e-6–1e-5 rad/s, tens of µrad/s at most) comes
  from the semi-implicit link step + EMA; it is many orders below the
  instability.
- The `full` scheme in the test has no stiction (the Octave reference
  `two_mass.m` uses smoothed Coulomb); the `full/smoo` line of Test 5 is
  the smoothed-friction reference, whose known low-speed hunting is a
  separate matter from this finding.
- Stability margins (Jl, EMA `alpha`, `dt`, `d` sweeps) are in
  [`octave/coupling_test/stability_sweep.m`](../octave/coupling_test/stability_sweep.m);
  the table is in §5.

## 4. Relation to the 2026-12-15 Gazebo measurement

On 2026-12-15 the raw ECM `JointVelocity` (`gz_joint_states`) was
captured against the EMA-differentiated stream (`/plant/actuator/.../joint_velocity`)
with the current plant (all L2, 10 kHz, stiction on, servo holding):

| joint | ECM `JointVelocity` std / max | EMA-differentiated std / max |
|---|---|---|
| wrist_1 | 3.89e-2 / 1.45e-1 | 5.17e-3 / 2.88e-2 |
| wrist_2 | 6.50e-2 / 3.12e-1 | 8.21e-3 / 4.82e-2 |
| wrist_3 | **1.64 / 4.59** | 9.39e-2 / 3.20e-1 |

`wrist_3`'s raw position also stepped by up to 4.59e-4 rad per 0.1 ms
(consistent with `vel·dt`), so the jitter is in the plant state, not just
a velocity readout. The Octave `seq` + stiction perturbation reaches
2.85 rad/s rms — same order of magnitude.

Caveats: the Octave test is mechanical only (torque-source input, no
electrical stage, no 500 Hz servo, semi-implicit link step). It confirms
the mechanism and the ordering; the exact Gazebo waveform (amplitude,
the ~3.3 kHz sampled pattern) also reflects the electrical stage, the
stiction switching and the servo excitation. The conclusion does not
depend on those details: the current ordering is unstable in the
linearised plant.

## 5. Fix options and recommendation

### A. Predictor-corrector / mid-step evaluation (verified fix)

- In the rotor RK4, let the link move linearly across the stages:
  `θ_l(t) = θ_l,old + ω_obs·t`, instead of freezing it. (Optionally add
  the link acceleration, estimated from the last two samples.)
- Evaluate `τ_J` at the predicted mid-step state:
  `θ_m,mid = ½(θ_m,old + θ_m,new)`, `ω_m,mid = ½(ω_m,old + ω_m,new)`,
  `θ_l,mid = θ_l,old + ½·dt·ω_obs`, `ω_l,mid = ω_obs` — then
  `τ_fs,mid` and `fric(ω_obs)` give `τ_J` for the link step.
- No interface or config change; the EMA/`wJObs` path and the stiction
  law stay. Port from the `mid` scheme in the test to `StepJoint` /
  `RK4Electrical` and the resolved-torque loop; ~20–30 lines.
- Verified stable in all Octave cases.

### B. Symmetric old-old ordering (cheapest mitigation, also verified)

Compute `τ_fs` from the **old** rotor state (before `StepJoint`) and the
old link state (i.e., the `split` scheme), or equivalently reorder the
two stages so the rotor step runs after the resolved-torque computation.
Also stable in the Octave test (decays to ~1e-18), with a symmetric
one-step lag. It is an ordering change only; the mid-point scheme (A) is
the principled fix and removes the ordering sensitivity.

### C. Monolithic coupling (largest change)

Move the flexspline into DART as a compliant joint — see
[`monolithic_flexspline_option.md`](monolithic_flexspline_option.md).
Removes the split entirely; DART's implicit spring/damping handles the
stiffness. Multi-day restructuring; not required to fix this bug.

**Decision (2026-12-16): use B — the symmetric old-old ordering — as the
immediate fix (implemented — see §8).** It is the cheapest change (one ordering change, no
interface/config change), stable in every Octave case, and actually has
a slightly cleaner decay than `mid` in the test. The predictor–corrector
(A) and the monolithic option (C) stay documented as the more
principled/long-term alternatives.

Downsides accepted with B:

1. **Full one-step lag + frozen link stay.** `τ_J` is still computed from
   the start-of-tick states and applied for the whole tick; the rotor RK4
   still freezes the link. At wrist_3's ~2.15 kHz mode (465 µs period) a
   0.1 ms stale torque is ~77° of phase — the scheme is stable because
   the damping and EMA absorb it, but the high-frequency phase/transient
   fidelity is not improved. `mid` halves the lag; the monolithic option
   removes it.
2. **The ordering is load-bearing.** The fix works only because `τ_fs`
   is computed from the **old** rotor state (before `StepJoint`); a later
   edit that moves `StepJoint` back or reads a new rotor value silently
   reintroduces the unstable `seq` ordering. Guard with a comment in
   `PreUpdate` and keep the Octave coupling test as a regression check.
3. **Same hidden dependencies as `mid`.** Stability margins from
   [`octave/coupling_test/stability_sweep.m`](../octave/coupling_test/stability_sweep.m)
   (growth ratio late/early rms; `< 1` stable):

   | sweep | old-old (`split`) | `mid` |
   |---|---|---|
   | `J_l = 1e-4` | Inf | Inf |
   | `J_l ≥ 2e-4` | stable | stable |
   | `alpha = 0.09` (current EMA) | stable | stable |
   | `alpha = 0.2 / 0.5` | stable | 1.0 / Inf |
   | `alpha = 1.0` (no EMA) | Inf | Inf |
   | `dt = 1e-4` (current) | stable | stable |
   | `dt ≥ 1.5e-4` | Inf | Inf |
   | `d = 1 … 12` | stable | stable |

   Both schemes fail if the world step grows 1.5×, if the link gets
   lighter than ~1e-4, or if the EMA is removed. (Old-old is actually
   more tolerant than `mid` of a slower EMA.) The monolithic implicit
   spring (C) is the scheme that does not depend on these margins.
4. **Published/applied timing.** Moving the resolved-torque computation
   before `StepJoint` makes the published `tauFs`/`windup`/`tauJ` come
   from the old rotor state while `motor_velocity`/current come from the
   new state — a one-tick lag across topics. Decide whether to publish
   the applied torque or compute display values separately, and document
   it.
5. **Plant change → re-verify/retune.** The jitter goes away, but the
   plant's high-frequency response shifts slightly; re-run the 2026-12-15
   raw-velocity capture, the hold/step checks, and re-record baselines
   taken with the jittering plant. The servo gains are being redone for
   the new controller anyway.
6. **Does not fix the other dynamics.** Stiction stick-slip (1–2 Hz) and
   smoothed-friction hunting remain; this fix only removes the coupling
   instability.
7. **Docs/decision consistency.** This doc, the stage-2 plan and the
   general plan record B as the chosen immediate fix.

Acceptance after implementing B: the raw `wrist_3` `JointVelocity` jitter
collapses (compare std/max before and after), the Octave test's `split`
numbers stay as above, and the servo holds/steps unchanged.

## 6. Consequence and urgency

- The plant's **true state** is contaminated; the twin / validation
  stream and the raw encoder readings see it. The EMA hides it from the
  servo's velocity loop only.
- The new controller's **transmission-torque estimate** uses raw encoder
  positions (`φ̂ = θ_m/N − q`); a ~1e-4 rad position jitter maps to
  `k₀·φ` ≈ several Nm — the same order as wrist torques. This must be
  fixed before tuning the torque feedback / feedforward.
- This finding corrects the earlier assumption (documented in the
  monolithic option note before §1.1) that the jitter was merely a
  "symmetric one-step lag" artifact: the actual ordering is the
  Gauss-Seidel variant, and it is linearly unstable.

## 7. Test setup and references

- Test script: `octave/coupling_test/test_split_coupling.m` (new; no
  existing files changed).
- Stability-margin sweep: `octave/coupling_test/stability_sweep.m`.
- Post-fix residual probe: `octave/coupling_test/probe_zero_load.m`.
- Current plugin code: `src/ur_plant_world/src/actuator_dynamics.cpp` —
  `StepJoint` (rotor RK4 with frozen link, called in the first loop of
  `PreUpdate`) and the resolved-torque loop (computes `tauFs`, friction,
  `tauJ` from the updated rotor state and the pre-read `thJ`/`wJ`).
- `docs/monolithic_flexspline_option.md` §1/§1.1 (the option note; §1 was
  corrected to the Gauss-Seidel ordering and §1.1 records this test).
- `docs/plan_stage2_realism.md` (finding entry and Step-2 note).
- `docs/plan_realistic_ur_plant.md` (Risks).
- `docs/controller_architecture.md` (the servo's use of the raw encoder
  states / the transmission-torque estimate).
- 2026-12-15 Gazebo measurement (raw vs EMA velocity, wrist_3 std 1.64 /
  max 4.59 rad/s).

## 8. Implementation and post-fix verification (2026-12-16)

Implemented in `src/ur_plant_world/src/actuator_dynamics.cpp`:
- the pre-read loop caches the start-of-tick rotor state (`thMOld`,
  `wMOld`) after the `rotorInit` seeding;
- the resolved-torque loop computes `φ`, `φ̇`, `τ_fs`, friction and
  `τ_J` from those cached states instead of the post-`StepJoint`
  `thM`/`wM` — both sides now see the same start-of-tick state;
- comments in both loops reference this record and warn that the
  cache/order must be preserved. The `l0` path is untouched.

Gazebo verification (headless hold, same conditions as 2026-12-15):

| joint | ECM velocity std before → after | max before → after | EMA std before → after |
|---|---|---|---|
| shoulder_pan | 1.01e-2 → 1.5e-4 | 1.99e-2 → 6.8e-4 | 1.01e-2 → 1.2e-4 |
| wrist_1 | 3.89e-2 → 2.4e-2 | 1.45e-1 → 1.16e-1 | 5.2e-3 → 4.8e-3 |
| wrist_2 | 6.50e-2 → 4.7e-2 | 3.12e-1 → 2.2e-1 | 8.2e-3 → 8.3e-3 |
| wrist_3 | 1.64 → 0.92 | 4.59 → 1.23 | 9.4e-2 → 4.3e-2 |

wrist_3 position max-step 4.59e-4 → 1.23e-4 rad. The `seq` coupling
instability is gone (shoulder_pan is ~67× quieter), but wrist_3 still
shows a bounded ~0.9 rad/s oscillation at ~Nyquist.

### Residual after the fix

`octave/coupling_test/probe_zero_load.m` (new; zero-gravity hold, exact
plugin friction, `φ₀ = 1e-4` kick) reproduces the residual in Octave:

| case | rms(w_j) late | τ_fs rms late | f_peak |
|---|---|---|---|
| old-old (`split`) | 0.875 rad/s | 1.81 Nm | 4985 Hz (Nyquist) |
| `split`, `vs = 1e-3 / 1e-9` | 0.875 rad/s (unchanged) | 1.81 Nm | 4985 Hz |
| `split`, friction off | 3.7e-19 | ~0 | — |
| `split`, `eps = 1e-2` | 2.6e-3 rad/s | 6.0e-3 Nm | — |

So the residual is **not** the coupling and not the stick threshold: it
is the explicit Coulomb-smoothing slope `pC·tanh(ω/ε)` at `ε = 1e-3`
(`pC/ε ≈ 2130 N·m·s/rad` at zero velocity) on the 2.576e-4 wrist link at
the 10 kHz step — the "watch the ε = 1e-3 hunting" caveat in
`plant_config.yaml`. The EMA filters the velocity that enters the
friction, but at Nyquist the slope still exceeds the explicit stability
limit. It matches the Gazebo numbers (0.92 rad/s, 2.4 Nm).

Options for the residual (open):
1. raise `eps` (e.g., `1e-2`; the old `0.05` workaround) — simplest,
   departs from the Octave-parity `1e-3`;
2. treat the friction damping semi-implicitly (linearise `tanh` about the
   current velocity in the link step), keeping the `1e-3` form;
3. accept for now — position amplitude is ~5e-5 rad, but `τ_fs`
   oscillates ±2.4 Nm and the raw encoder stream carries it.

Status: old-old coupling fix **done** (2026-12-16); the residual chatter
is a separate open item.

### Re-check 2026-12-22 (after transmitted-wrench stiction + PID retune)

Current plant (`d60126f` stiction uses `JointTransmittedWrench.torque.z`;
PID retuned 2026-12-20), clean single-instance headless hold capture:

| quantity | measured |
|---|---|
| wrist_3 raw ECM `JointVelocity` | std 0.865, max 0.869 rad/s |
| pattern | sign flips every 0.1 ms step (~5 kHz sim, Nyquist) |
| EMA `joint_velocity` | std 0.041, max 0.045 rad/s |
| wrist_3 position | std 5.5e-5 rad, per-step max 8.7e-5 rad |
| `torque.z` (τ_J) | std 4.48 Nm |
| `transmitted_wrench.torque.z` | ≈ 4.48 Nm constant |

So the residual is **still present** and essentially unchanged from the
2026-12-16 measurement (0.92 rad/s / 2.4 Nm; now 0.865 rad/s / 4.5 Nm).

Sensitivity checks in the same Gazebo hold:
- `eps = 1e-2`: **no change** (raw wrist_3 std 0.864 rad/s) — the ε slope
  is not driving this residual under the current law (`w_obs ≈ ±0.04 >
  vs = 0.01`, so `tanh(ω/ε)` is saturated away from zero).
- `vs = 0.1`: **worse** (1.21 rad/s).
- friction off (Octave probe): decays to 3.7e-19.

Conclusion: raising `eps` is not a fix (and breaks Octave parity); the
remaining chatter is the discrete Coulomb sign relay at Nyquist under the
explicit link step. To remove it, treat the Coulomb friction semi-implicitly
or add stick-state hysteresis; otherwise accept it (position ~5e-5 rad) and
filter it out of the servo's transmission-torque estimate.

### Fix mechanics: semi-implicit friction and stick-state hysteresis

**Why the explicit form chatters.** Every 0.1 ms step the plugin evaluates
friction from the current velocity (`tanh(w_obs/eps)` or the stick-band
`clamp(tauObs)`), forms `τ_J = τ_fs − fric`, and DART integrates the link
with that constant torque for the whole step. On the very light wrist link
(`J_l ≈ 2.576e-4 kg·m²`) the EMA velocity alternates sign at Nyquist, so
the Coulomb friction flips sign every tick; each constant-torque step
overshoots, the sign flips again, and the Nyquist limit cycle sustains
itself.

**Semi-implicit friction.** Instead of evaluating friction only at the
start of the step, linearize it about the start velocity and treat the
slope implicitly:

    F(w_{k+1}) ≈ F(w_k) + b·(w_{k+1} − w_k),   b = dF/dw

(for `tanh`, `b = pC/eps · sech²(w/eps)`). Substituting into the link
update moves the slope to the left-hand side:

    w_{k+1} = (J·w_k + dt·(τ_ext − F_k + b·w_k)) / (J + dt·b)

The slope becomes implicit damping and cannot overshoot for any `b` — even
the large `pC/eps` near zero — so the Nyquist mode is damped. The sharp
Coulomb sign itself has its derivative concentrated at zero, so it is
usually paired with a stick state.

**Stick-state hysteresis.** A genuine two-state friction model with memory
instead of a stateless threshold:

- **Stuck:** relative velocity is held at zero (constraint or strong
  implicit damping), and friction takes whatever value within ±pCs is
  needed to cancel the net applied torque.
- **Breakaway → sliding:** leave stuck only when the required torque
  exceeds the breakaway limit (and/or a small threshold); then apply
  Coulomb + Stribeck + viscous in the velocity direction.
- **Re-stick:** return to stuck only when velocity falls into a small band
  and the torque can be held — with separate breakaway/re-stick thresholds
  (hysteresis) so it does not chatter around zero.

The current `|w_obs| < vs` branch is not a true stick state: it has no
memory, does not pin the link velocity, and uses the EMA velocity which
still alternates sign; hence the sign relay persists. Changing `eps` does
not help because the velocity never sits in the small-`eps` region.

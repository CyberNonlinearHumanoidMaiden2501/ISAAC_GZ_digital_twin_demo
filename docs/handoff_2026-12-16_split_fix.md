# Session handoff — 2026-12-16: split (old-old) fix on `main`

> Written for the next agent/session. Covers the actuator rotor/link
> split-coupling fix implemented on `main` and its verification. (The
> separate `monolithic-coupling` branch has its own note,
> `docs/handoff_2026-12-16.md` on that branch — see §5.)
> Full analysis: [`finding_split_coupling_instability.md`](finding_split_coupling_instability.md).

## 1. Git state

- Branch **`main`**, HEAD **`8d98117`** — *fix(actuator): use old-old
  rotor/link ordering (split-coupling fix)*. `main` is 2 commits ahead of
  `origin/main` (not pushed):
  - `5e6e3d1` — docs(plant): record rotor/link split-coupling instability
    and its fix (finding doc, monolithic option doc, stage-2/general plan
    entries, `octave/coupling_test/test_split_coupling.m` and
    `stability_sweep.m`).
  - `8d98117` — fix(actuator): use old-old rotor/link ordering (plugin change,
    `octave/coupling_test/probe_zero_load.m`, finding §8, plan statuses).
- Working tree clean except the usual untracked `src/isaac_twin/` and
  `src/ur_simulation_gz/`.

## 2. What was done

### 2.1 The fix (`src/ur_plant_world/src/actuator_dynamics.cpp`)

The plugin previously integrated the rotor first (`StepJoint`, link state
frozen) and then computed `τ_fs` from the **new** rotor + **old** link
(Gauss-Seidel ordering) — linearly unstable on the light wrists (see the
finding doc).

Implemented the **symmetric old-old ordering**:
- the pre-read loop caches the start-of-tick rotor state in `thMOld[i]`,
  `wMOld[i]` (after the `rotorInit` seeding);
- the resolved-torque loop computes `φ = thMOld/N − thJ`,
  `φ̇ = wMOld/N − wJ` (so `τ_fs`, the Stribeck friction and `τ_J` all come
  from the start-of-tick state, the same state the rotor RK4 saw);
- comments in both loops reference the finding doc and warn that the
  cache/ordering must be preserved; the `l0` path is untouched.

### 2.2 Verification in Gazebo (headless hold, stiction on, servo holding)

Same conditions as the 2026-12-15 measurement (8 s wall capture, n≈45k
samples); numbers are `gz_joint_states` ECM `JointVelocity` vs the EMA-
differentiated stream:

| joint | ECM std before → after | ECM max before → after | position max-step |
|---|---|---|---|
| shoulder_pan | 1.01e-2 → **1.5e-4** | 1.99e-2 → 6.8e-4 | — |
| shoulder_lift | 1.05e-2 → 8.8e-3 | 4.11e-2 → 2.9e-2 | — |
| elbow | 1.52e-2 → 1.45e-2 | 7.59e-2 → 7.2e-2 | — |
| wrist_1 | 3.89e-2 → 2.4e-2 | 1.45e-1 → 1.16e-1 | — |
| wrist_2 | 6.50e-2 → 4.7e-2 | 3.12e-1 → 2.2e-1 | — |
| wrist_3 | 1.64 → **0.92** | 4.59 → **1.23** | 4.59e-4 → 1.23e-4 rad |

The `seq` instability is gone (shoulder_pan ~67× quieter), but wrist_3
still has a bounded ~0.9 rad/s oscillation.

### 2.3 What the residual is (open item)

New probe `octave/coupling_test/probe_zero_load.m` (zero-gravity hold, exact
plugin friction, `φ₀ = 1e-4` kick) reproduces the residual:

- old-old (`split`): 0.875 rad/s rms, `τ_fs` 1.81 Nm rms, 4985 Hz peak
  (≈ Nyquist) — matches Gazebo (0.92 rad/s, `τ_fs` ~2.4 Nm rms);
- `vs` sweep (`1e-3`, `1e-9`): unchanged → **not** the stick threshold;
- friction off: decays to 3.7e-19 → the old-old coupling itself is clean;
- `eps` sweep: `1e-3`/`3e-3` chatter; **`eps = 1e-2` decays to 2.6e-3 rad/s**.

So the residual is the **explicit Coulomb-smoothing slope at `eps = 1e-3`**
(`pC/eps ≈ 2130 N·m·s/rad` at zero velocity) on the light wrist link at the
10 kHz step — the "watch the ε = 1e-3 hunting" caveat in
`plant_config.yaml`. The EMA (1.1 ms) hides it from the servo's velocity
loop, but the raw encoder stream and the new controller's transmission-
torque estimate (`φ̂ = θ_m/N − q`, `k₀·φ` ≈ Nm scale) will see it.

Options (not yet decided/implemented):
1. raise `eps` (e.g., `1e-2`; old workaround was `0.05`) — simplest,
   departs from the Octave-parity `1e-3`;
2. treat the friction slope semi-implicitly (linearise `tanh` about the
   current velocity in the link step) — keeps the `1e-3` form;
3. accept for now — position amplitude ~5e-5 rad, but `τ_fs` ±2.4 Nm.

## 3. Files and commits

- Code: `src/ur_plant_world/src/actuator_dynamics.cpp` (commit `8d98117`).
- Tests: `octave/coupling_test/test_split_coupling.m` (four schemes,
  linear/`k₂`/controls/stiction), `stability_sweep.m` (Jl/alpha/dt/d
  margins), `probe_zero_load.m` (post-fix residual probe).
- Docs: `finding_split_coupling_instability.md` (§5 choice + downsides,
  §8 implementation and post-fix verification), `monolithic_flexspline_option.md`
  (§1 corrected to the Gauss-Seidel ordering, §1.1 verification),
  `plan_stage2_realism.md` and `plan_realistic_ur_plant.md` (finding entries
  updated to "implemented").

## 4. How to reproduce

```bash
# Octave tests (no existing reference files modified)
cd octave/coupling_test
octave -q --no-gui test_split_coupling.m
octave -q --no-gui stability_sweep.m
octave -q --no-gui probe_zero_load.m

# Build + headless launch
source /opt/ros/jazzy/setup.bash && source install/setup.bash
colcon build --packages-select ur_plant_world
ros2 launch ur_plant_bringup ur_plant.launch.py gazebo_gui:=false launch_rviz:=false
# compare gz_joint_states (ECM JointVelocity) with
# /plant/actuator/<joint>/joint_velocity (EMA-differentiated) over a hold
```

## 5. Related branch: `monolithic-coupling` (blocked)

The monolithic flexspline-in-DART experiment was committed separately on
branch `monolithic-coupling` at `f6c5f01` (*monolithic coupling path blocked
- rotor inertia*) with its own hand-off
(`docs/handoff_2026-12-16.md` on that branch). Summary: a pseudo-rotor link
carrying the reflected inertia `J_m·N²` cannot be a valid rigid-body inertia
(SDFormat requires transverse ≥ `J_r/2`; the physical tiny tensor is
rejected), the valid approximation corrupts the arm's inertia, mimic joints
are unsupported by gz-physics DART, and there is no armature field. Not
merged into `main`. That commit also contains an independent `plant_servo`
gz-transport resubscribe watchdog fix (subscriptions created before the
model spawns can fail to connect) — worth cherry-picking/reapplying on
`main` if the branch is dropped.

## 6. Suggested next steps

1. Decide and implement the `eps = 1e-3` friction-slope chatter fix
   (`probe_zero_load.m` is the fast check: `eps = 1e-2` settles).
2. Then retune the controller/PID against the settled plant (the old 2.4
   gains were tuned against a different plant; the new controller work in
   `controller_architecture.md` is still pending).
3. Monolithic branch: keep as record or drop; cherry-pick the servo
   resubscribe fix if useful.
4. Push `main` when ready (2 commits ahead of `origin/main`).

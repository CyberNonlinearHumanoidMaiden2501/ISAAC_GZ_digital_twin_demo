# The wrist-joint saga (2026-11-28 → 2026-12-11)

> The complete story of the wrist-joint velocity problems, separated out of
> [`plan_stage2_realism.md`](plan_stage2_realism.md) so the plan stays a plan.
> Everything here is history — the current state is summarized in §4 and in
> the plan's design decisions. Companion reading:
> [`handoff_2026-12-02.md`](handoff_2026-12-02.md),
> [`handoff_2026-12-03.md`](handoff_2026-12-03.md).

## 1. The problem — why the original PID tuning session was blocked

Stage 2's tuning session (2.4) needed calm, well-behaved joints to tune a
PID against. The three wrist joints never provided one, for three
overlapping reasons that took three weeks to untangle:

1. **The ±π velocity junk.** The wrist velocity reports oscillated between
   exactly −π and +π rad/s at ~500 Hz while the joints were physically
   still. The tuning session's D-terms (and every velocity-based check)
   were fed garbage, so no velocity tolerance could ever pass and no
   D-gain was meaningful.
2. **The huge oscillation magnitudes.** After the controller-side limit
   cycles were fixed by Kp reduction (wrist_1/2), wrist_3 still swung
   ±43 rad/s at ~500 Hz at hold — and the oscillation showed on the MOTOR
   velocity too, which ruled out the original "velocity limiter" theory.
3. **The instability moved around.** Every fix in one layer exposed the
   next: the read junk masked a mechanical cycle, the mechanical cycle
   masked a servo limit cycle, and a zombie process masked both.

Root causes (established over the session):
- **DART's velocity limiter is a latching relay** that mutates joint
  state (position AND velocity) with no force signature — it engages only
  on the light wrists (1/I noise) and sustains itself at whatever the
  URDF limit is set to.
- **The flexspline yield clamp is a relay** on a lightly damped link —
  amplitude v = τ_max / c ≈ 80/1.9 ≈ 43 rad/s, matching the measurement to
  3 digits.
- **The servo gains were unstable** (workaround-era values, i_clamp
  semantics bug) — fixed by tuning.
- **The stiction stick regime fights the joint-side PID integral** — the
  1–2 Hz stick-slip (see the handoff for the full analysis).

## 2. Solutions tried, and how each failed

1. **gz_ros2_control local patch (plan B)** — never needed: the true fix
   (in-plant `plant_servo`) made the old stack irrelevant first.
2. **The true fix: in-plant servo** — SUCCEEDED for the controller (T1–T3,
   the 500 Hz PID + action replaced gz_ros2_control), but the wrist
   velocity problem persisted underneath.
3. **ECM-only reads (rollback)** — restored the pre-physics-API state; the
   junk was later found to live in the POSITION too (±limit·dt steps), so
   the read source alone could not fix it.
4. **Raise the URDF velocity limit (π → 10)** — FAILED: the phantom
   amplitude equals the limit value; a bigger reachable limit makes a
   bigger phantom. (Making it unreachable, 1e6, succeeded — see §3.)
5. **Joint-side force brake** — FAILED: NaN'd DART within 14 ms of spawn
   (hard knee + lagged velocity ratcheted the light link).
6. **Torque low-pass (100 Hz) and spring-only filter** — FAILED: the rotor
   EOM kept the raw spring while the link got the filtered one —
   a Newton's-third-law violation that pumped the modes to NaN.
7. **Maxwell flexspline** (consistent, passive spring relaxation) —
   FAILED: at fc=50 it slowed the relay without shrinking it and
   destabilized the servo globally; kept dormant at fc=500 (no effect),
   later removed.
8. **Rotor overspeed derating v1** (scale i_q*) — FAILED: ineffective,
   the saturated current loop doesn't track the reference (fixed in v2
   with integrator scaling).
9. **Motor-side overspeed brake** — SAFE but insufficient: bounds the
   rotor, does not touch the link-side relay.
10. **Derating v2 + field weakening + constant joint-side brake** —
    SAFE for J1–3, but could not stop DART-driven link overspeed on the
    wrists (the drive-side protections are DISABLED 2026-12-10, keys kept).
11. **Wrists to `model: l0`** (passthrough, 2026-12-03/06) — WORKED
    (removes the relay element entirely) at the cost of all wrist actuator
    realism; later reversed (§3).
12. **Gain reductions (Kp) on wrist_1/2** — SUCCEEDED for the servo limit
    cycles (59 Hz loop), the same treatment later applied to wrist_3.
13. **Process fix: single-servo verification** — several "gain-immune"
    observations were contaminated by zombie `plant_servo` processes
    interleaving `effort_override` (gz-transport allows duplicate
    publishers).

## 3. The true solution

No single mechanism fixed the wrists — the answer was a *combination*
that removed each root cause in turn:

1. **In-plant `plant_servo`** (true fix) — the controller reads what the
   plant publishes, and we own the read path.
2. **T6.1 — true velocity** — the plugin differentiates the ECM position
   (EMA-smoothed) and never reads the limiter-contaminated
   `JointVelocity`.
3. **T6.2 — unreachable limiter** — all six URDF velocity limits at 1e6:
   the latching relay can never engage, so the phantom cannot exist.
4. **World step at 10 kHz** (the PWM switching frequency, one integration
   step per PreUpdate) — the solver velocity spikes that used to reach
   the vendor limit no longer do; this is the change that made the wrists
   L2-viable again.
5. **Octave parity** — the flexspline torque follows `two_mass.m` exactly
   (τ_fs = k₀φ + k₂φ³ + d·φ̇): removing the yield saturation removed the
   *relay mechanism itself* (a relay needs the clamp's sign-flip), and
   ζ = 0.15 (d = 40.9/6.25) damps the 34.5/54.9 Hz modes.
6. **Friction simplification** — pC·tanh(ω/ε) + pv·ω with ε = 1e-3; the
   stiction/Stribeck stick regime is disabled (its switching fought the
   joint-side PID integral — the 1–2 Hz stick-slip).
7. **The wrists returned to L2 (2026-12-11)** — with the relay gone and
   the limiter asleep, the l0 workaround is no longer needed.

The engine question that shadowed the whole saga was thereby answered:
DART at the 10 kHz world step runs all six L2 joints stably — no
physics-engine switch is needed.

## 4. How the wrists work now, and what remains

**Now (verified 2026-12-11):** all six joints run the full L2 cascade at
the 10 kHz world step; the wrists hold calmly and execute
`joint_step.py` goals (wrist_3 verified `error_code=0`); all six URDF
velocity limits are 1e6 (limiter unreachable); the flexspline follows the
Octave form with the extracted k₀/k₂ (ζ = 0.15); the friction is the
Octave form with ε = 1e-3.

**Still to do:**
- **Speed enforcement — RESOLVED (2026-12-12):** the drive-side
  protections (derating + field weakening + joint brake) were removed
  from the plugin; the real controller limits speed through planning and
  safety, and normal limiting is the commanded-velocity clamp. See
  [`controller_architecture.md`](controller_architecture.md) §7.
- **Re-validate the servo gains** after the model changes (extracted
  stiffness, ζ = 0.15, friction simplification, ε = 1e-3) — the 2.4 gains
  were tuned against an earlier plant; shoulder_lift has already moved to
  P-only [35000, 0, 0, 1].
- **Watch the ε = 1e-3 hunting** — the literature value previously
  produced a low-speed stick-slip cycle in the 1 kHz exchange; at 10 kHz
  it appears fine but is not stress-tested.
- **Fault signatures** — with all six joints on L2, the motor-vs-joint
  divergence signatures (gearbox wear, C46A) are meaningful on the wrists
  again; the fault-injection stage (Step 3) can now be built for all six.
- **Optional**: re-enable realistic stiction with the two servo-side
  mitigations (motor-side velocity damping, friction feedforward) — see
  [`handoff_2026-12-12.md`](handoff_2026-12-12.md).

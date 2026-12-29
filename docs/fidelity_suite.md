# Gate D — Physics Fidelity Test Suite (Specification)

**Scope:** this document only (`docs/fidelity_suite.md`). It specifies tests; it implements none of them and modifies no existing file.

**Target:** `jolt_viewer` built against Jolt Physics **v5.7.0** (`JPH_VERSION_ID` 50700), C++20, Linux x86_64.

**Gate:** Gate D — Physics Fidelity (`docs/gates.md`: *"physics fidelity suite passes (stacks settle stable, nothing tunnels through ground, constraints hold, soft body stays above floor)"*). Gate D passes only if **every** test FD-01…FD-13 in §3 passes (§5.5).

**Companion specs (read first, cited throughout):**

- `docs/state_recorder_format.md` — ABI-signed, SHA-256-verified `StateRecorder` save/load (56-byte `JVSR` header, rejection-before-`RestoreState`, single-part rule, proposed `pv_state_*` ABI, and the step-500 save/restore determinism test in its §8, incorporated here as FD-01d/FD-13E).
- `docs/verification_dossier_template.md` — reporting skeleton; §5 of this spec aligns every FD result field-for-field to it.
- `docs/scene_spec.md`, `docs/gates.md`, `docs/interface_contract.md` — existing scene registry, gate definitions, frozen headers.

---

## 1. Global conventions (apply to every FD test unless a subsection says otherwise)

### 1.1 Units and constants

Strict SI everywhere; no unit conversion at any test/harness boundary:

| Quantity | Unit |
|---|---|
| position, size, penetration, drift | m |
| mass, density | kg, kg/m³ |
| time, step `dt`, period | s |
| force, impulse | N, N·s (= kg·m/s) |
| energy | J |
| linear momentum | kg·m/s |
| angular momentum, torque | kg·m²/s, N·m |
| velocity, angular velocity | m/s, rad/s |
| acceleration | m/s² |
| pressure / stress (diagnostic only) | Pa |
| angle in formulas | rad (degrees only where a tolerance is stated in degrees) |

- Simulation gravity for viewer scenes: `(0, -9.81, 0)` m/s². **All analytical expectations in this spec use `g = 9.81` m/s² exactly** (the value configured in the simulation), never 9.80665.
- Production fixed step: `dt = 1/60 s`, `collisionSteps = 2` (see §1.2). A test may specify a *smaller* fixed `dt` as its gate step where §3 says so (FD-02, FD-03). Reducing `dt` is a disclosed test parameter recorded in the report; it is **not** a tolerance change. The production-`dt` behaviour is always *also* reported as a diagnostic against the integrator's discrete ground truth (§1.6).
- Angles for launches/inclines are in degrees in prose, converted to radians for all computation.

### 1.2 Frozen build / solver configuration (recorded in every report)

A result is meaningless unless the configuration that produced it is frozen and logged. Every Gate D evidence run must record, verbatim in the report (§5):

- Build type (`Debug` / `Release` / `ReleaseASAN`), compiler, `-Wall -Wextra -Wpedantic` warning count (must be 0 — Gate A), `JPH_VERSION_ID`, and the ABI signature hash of `docs/state_recorder_format.md` §3.2 (flags `OLB, DP, DR, PE, OS, TS, CPD`).
- `PhysicsSettings` actually in force. The viewer currently sets (`src/PhysicsViewer.cpp`, `initSystem`): `mNumVelocitySteps = 10`, `mNumPositionSteps = 6`, `mPenetrationSlop = 0.002 m`, `mSpeculativeContactDistance = 0.001 m`, `mBaumgarte = 0.2`; all other fields at v5.7.0 defaults (e.g. `mMinVelocityForRestitution = 1.0 m/s`, `mTimeBeforeSleep = 0.5 s`, `mPointVelocitySleepThreshold = 0.03 m/s`, `mLinearCastThreshold = 0.75`, `mLinearCastMaxPenetration = 0.25` — verified against the fetched `PhysicsSettings.h`). **These values are frozen for Gate D.** Changing any of them is a spec change requiring re-baselining of every affected FD test, logged as a known deviation (§5.1) — never an in-harness tweak to make a test pass.
- `collisionSteps` per `PhysicsSystem::Update` call: **2** for all contact/constraint gate runs (production parity with `pv_step`); **1** for the no-contact analytic rigs FD-02, FD-03, FD-06 (no contacts exist there; the value is recorded anyway).
- Gravity vector per rig (§3 subsections).
- Thread count / job system (§1.4).

House rules that bind the *specification and its future implementation*:

1. **Never weaken a tolerance, never suppress a warning, never skip a gate** (`docs/gates.md`). A failing measurement is reported as FAIL; §6.1 lists the only permitted responses.
2. **Determinism is unconditional in v5.7.0.** `PhysicsSettings` has no determinism toggle in v5.7.0, and no FD test, harness, or report may reference `PhysicsSettings::mDeterministicSimulation` (the field does not exist; determinism is a property to be *evidenced* by FD-01, not a setting to be enabled).
3. **Use `JPH::Array` (and Jolt container aliases such as `VertexList`, `IndexedTriangleList`, `BodyIDVector`) at every Jolt boundary** — shape-settings point/triangle arrays, body enumerations, recorder buffers. `std::vector` is permitted only for harness-private storage that is converted into a Jolt container before crossing the boundary.
4. No RNG anywhere except the seeded generators defined per-test (FD-11, FD-13). Scene/rig construction order is fixed; body enumeration for measurement is sorted by `BodyID` (index, then serial).

### 1.3 Explicit body parameters (never rely on Jolt defaults)

Jolt defaults (e.g. linear/angular damping 0.05, friction 0.2) silently poison analytic tests. **Every** body in every rig must have the following set explicitly in its `BodyCreationSettings` (or equivalent) and logged:

- mass: target mass in kg via a mass-properties override (not left to shape default density), cross-checked against `Shape::GetMassProperties()` — harness asserts reported mass agrees with target (relative error < 1e-6 where the shape is analytic, §1.5) and logs mass + inertia tensor (body frame);
- `mLinearDamping`, `mAngularDamping` (0 unless the subsection says otherwise);
- `mFriction`, `mRestitution` for *both* bodies of every contacting pair. Combined values use Jolt's defaults: friction = geometric mean `sqrt(μ₁·μ₂)`, restitution = `max(e₁,e₂)` (verified in v5.7.0 `ContactConstraintManager.h`). Equal settings on both bodies make the combined value equal to the target under any idempotent rule — rigs therefore always set both sides equal;
- `mAllowSleeping`, `mGravityScale`, `mMotionQuality` (`Discrete` unless FD-11), sensor flag (false unless stated);
- initial position (centre of mass), rotation (quaternion), linear/angular velocity.

### 1.4 Stepping, sampling, threads, rendering

- **Stepping.** Gate runs step the simulation only through fixed steps: exactly `N` calls equivalent to `PhysicsSystem::Update(dt, collisionSteps, …)` at the section's `dt` (today reachable via the fixed-step accumulator in `pv_step`: `fixed_dt = 1/60 s`, `max_sub_steps = 5`, accumulator clamped to `5·dt`). Wall-clock time must never enter a fidelity run: no frame-clock `dt`, no time-scale ≠ 1, no render-interpolated poses. Measurements are sampled from physics state, never from interpolated render poses.
- **Sampling.** Sample *k* is taken immediately after the *k*-th `Update` returns, at simulation time `t_k = k·dt`. COM position/rotation, linear/angular velocity, activation/sleep state, and AABB are read through `BodyInterface` (or a locked `Body`) at that instant.
- **Threads.** `--threads N` (proposed, §4.3): `N = 1` → `JobSystemSingleThreaded`; `N ≥ 2` → `JobSystemThreadPool` with `N` threads. Default for gate runs: 1 (determinism rigs excepted — FD-01c sweeps 1/2/4/8). Today's viewer hardcodes `hardware_concurrency − 1` threads; that is a Phase-0 gap (§4.2), not a test parameter.
- **Rendering.** Gate runs are physics-only (no Vulkan init, no per-step rendering). Lavapipe rendering at 5,000 steps would dominate runtime and adds nothing to a physics measurement. Rendering is exercised separately by Gates B/C and by the existing `--dump-png` smoke path; FD-01's PNG-hash diagnostic (§3, FD-01) is the only FD item that renders, and it is non-gating.

### 1.5 Measurement arithmetic

For every measured quantity `x_meas` with analytical expectation `x_exp`:

```
err_abs = |x_meas − x_exp|
err_rel = err_abs / |x_exp|        (only when |x_exp| > 0; otherwise report err_abs only)
```

Both are reported; the pass criterion (§3) names which one binds. "Max over run" means max over all samples in the stated window, evaluated after the stated transient exclusion (if any) — the full-run max is always *reported* as a diagnostic even when the gate window excludes the transient.

Reference mass moments used for ground truth (uniform density, about COM, body axes):

- Solid sphere, mass `m`, radius `r`: `I = (2/5)·m·r²` (any axis).
- Box, mass `m`, full dimensions `a×b×c`: `I_x = m(b²+c²)/12`, `I_y = m(a²+c²)/12`, `I_z = m(a²+b²)/12`.
- World inertia: `I_world = R · I_body · Rᵀ` with `R` the body's rotation matrix at sample time.

Kinetic/potential energies and momenta (harness-computed, §1.7):

```
KE   = Σ ½·m·|v|² + ½·ωᵀ·I_world·ω
PE   = Σ −m·(g_vec · p_com)                       (datum: p = 0 plane; g_vec = (0,−9.81,0) → PE = Σ m·9.81·y;
                                                  FD-08 shifts the datum by a per-rig constant so E₀ is the swing energy — see FD-08)
p    = Σ m·v
L_O  = Σ (p_com × (m·v) + I_world·ω)              (angular momentum about fixed world origin O)
```

### 1.6 Integrator ground truth (why FD-02/FD-03 specify their gate `dt`)

Jolt v5.7.0 integrates position with symplectic (semi-implicit) Euler — verified in the fetched `PhysicsSystem.cpp` (`JobIntegrateVelocity`: *"x1′ = x1 + h·v1′"*, velocity updated first). For constant acceleration `a` from rest this gives, exactly,

```
v_N      = a·N·h
x_N      = x_0 + a·h²·N(N+1)/2  =  x_0 + ½·a·t² + ½·a·t·h ,   t = N·h
```

i.e. a systematic offset `½·a·t·h` against the continuous solution `x_0 + ½·a·t²`. At production `dt = 1/60 s`, `t = 5 s`, `a = −9.81 m/s²` the offset is **0.409 m** — 400× the FD-02 tolerance. No tolerance may be widened to accommodate this; instead:

- FD-02/FD-03 **gate runs** use a reduced fixed `dt` (chosen per-section so the truncation term is < ¼ of the tolerance budget) and are judged against the **continuous** analytical solution with the brief's tolerances unchanged.
- The same rigs run at `dt = 1/60 s` as **diagnostics**, judged against the **discrete** solution above (tolerance 1e-3 m / 0.2 % as applicable). This proves the production-stepped viewer integrates exactly the scheme it claims to, at production `dt`.

### 1.7 Telemetry prerequisites (Phase 0, §4.2)

`PVStats` already carries `total_kinetic_energy`, `total_potential_energy`, linear/angular momentum, `active_bodies`, `sleeping_bodies` — but the current computation in `src/PhysicsViewer.cpp` (`compute_telemetry`) is **not fidelity-grade**: mass is a unit-mass proxy (1.0 kg for every body), angular momentum is accumulated as identically zero, PE only counts `y > 0`, static bodies are counted as "sleeping", and island count is a body-count proxy.

Therefore:

- Every FD energy/momentum measurement is computed **by the harness** from body state (§1.5 formulas) until Phase 0 lands a corrected telemetry producing the same quantities from real mass/inertia (via locked body `MotionProperties`, not the unit-mass proxy).
- Once corrected, telemetry output must agree with harness-computed values to float rounding (report max abs. difference; gate: ≤ 1e-4 relative on KE/PE/`p` components, exact-zero difference required for sleep counts). Until then, telemetry fields are diagnostics only and no FD test may gate on `pv_get_stats` energy/momentum values.

### 1.8 Standard headless invocation pattern

Existing viewer CLI today (verified `src/main.cpp`): `--headless --scene NAME|idx --frames N --dump-png PATH [--width W --height H] [--list-scenes]`, stepping `pv_step(1/60 s)` + rendering per frame, exit 0 on success. Unknown flags are rejected (exit 1).

Proposed fidelity invocation (Phase 1+, §4.3 — flags marked *(proposed)* do not exist yet):

```sh
# existing, render smoke only (Gates B/C), not a fidelity gate run:
VK_ICD_FILENAMES=/usr/share/vulkan/icd.d/lvp_icd.json \
  ./build/jolt_viewer --headless --scene BoxStack --frames 120 --dump-png out.png

# proposed physics-only fidelity run:
./build-release/jolt_viewer --fidelity FD-09 --steps 3600 --dt 1/60 \
  --threads 1 --report /tmp/opencode/fd09.json --trace /tmp/opencode/fd09.csv

# proposed determinism sweep excerpt (FD-01):
./build-release/jolt_viewer --fidelity FD-01 --steps 1000 --dt 1/60 \
  --threads 4 --state-out /tmp/opencode/fd01_t4.jvsr --report /tmp/opencode/fd01_t4.json
```

Exit codes *(proposed)*: `0` all selected tests PASS, `1` a fidelity assertion FAILED, `2` harness/config error (bad flag, missing file), `3` crash/timeout/sanitizer abort. A fidelity FAIL must never exit 0.

---

## 2. Test matrix

Runtime budgets are wall-clock targets for a physics-only Release run on the reference workstation (hardware to be fixed under Open Question Q7, §7); exceeding a budget is a harness FAIL, never a reason to reduce steps or widen a tolerance. "steps" = total fixed `Update` steps across all sub-cases of the test.

| ID | Name | Gate metric | Tolerance (binding) | Steps (approx.) | Runtime budget |
|---|---|---|---|---|---|
| FD-01 | Bit-exact determinism (resets, processes, 1/2/4/8 threads, save@500→restore→1000) | SHA-256 of full `StateRecorder` state | exact equality, 0-byte difference | 14 × 1000 | 30 s |
| FD-02 | Free fall, zero drag (5 s) | COM position error vs `y0+v0·t−½gt²` at `t=5 s` | < 1e-3 m (gate `dt`=1/60000 s; production-`dt` diagnostic vs discrete solution < 1e-3 m) | 2 × 300 000 (gate) + diagnostics | 60 s |
| FD-03 | Projectile trajectory (5 angles) | range & apex relative error | < 0.2 % each, each angle (gate `dt`=1/2400 s) | ≈ 30 000 | 10 s |
| FD-04 | Inclined-plane friction (hold + kinetic) | hold displacement; fitted slide acceleration | hold < 1e-4 m / 5 s; accel. within 1 % | 6 × 300 | 10 s |
| FD-05 | Surface velocity (`EstimateCollisionResponse`, conveyor, drum) | direct velocity-estimate error; steady belt-speed error | ≤ 1 % of surface speed (direct & conveyor); drum behavioural per §FD-05 | ≈ 1 000 + direct probes | 10 s |
| FD-06 | Spring–damper / SHO | period & log-decrement relative error | < 1.5 % each (damped cases) | 3 × 1200 | 10 s |
| FD-07 | Elastic collisions (restitution 1, μ=0, no gravity; 1:1, 1:10, 1:100) | Δ linear & angular momentum; KE drift | \|Δp\|, \|ΔL\| < 1e-5 kg·m/s, kg·m²/s per component; KE drift < 0.5 % | 8 × ≤300 | 10 s |
| FD-08 | Energy: pendulum & Newton's cradle (5 000 steps) | `E_final / E_initial` | ≤ 1.001 (and per-cycle apex envelope ≤ 1.001) | 2 × 5000 | 15 s |
| FD-09 | Tower stability: 20-box stack, 1 m cubes, 100 kg, 3 600 steps | top-box horizontal drift; vertical jitter; sleep + wake-on-impulse | drift < 0.02 m; jitter < 1e-3 m; all asleep ≤ step 3600; wake ≤ 1 step | 3600 + 60 | 30 s |
| FD-10 | Heavy-on-light 50:1 stack penetration | max contact penetration / geometric overlap | < 0.02 m | 2 × 1800 | 15 s |
| FD-11 | CCD anti-tunnelling (500 m/s, 0.05 m projectiles, 0.02 m walls) | tunnelled trials / 100 randomized | 0 / 100 | 100 × 30 | 30 s |
| FD-12 | Constraints (9 types + 15-link chains, motors) | constraint-invariant drift; motor tracking | < 1e-3 m and < 0.5° over 3000 steps; motor per §FD-12 | ≈ 13 × 3000 | 30 s |
| FD-13 | Numerical poison / fuzz (NaN guard, degenerate tris, dt spikes, ±10 km, corrupt blobs, 1000 spawn/despawn) | non-finite count; clamp behaviour; reject rate; leaks | 0 NaN/Inf; 100 % listed corruptions rejected pre-restore; spike ≤ max sub-steps | ≈ 40 000 + 1000 load attempts | 30 s |

Total target: ≤ 300 s physics-only (plus separate build/sanitizer/render evidence under Gates A/B/C).

---

## 3. Tests

### FD-01 — Bit-exact determinism

**Objective.** Identical binary + identical inputs ⇒ bit-identical physics state, across resets, processes, thread counts, and a `StateRecorder` save/restore round-trip. This is the Gate D/E determinism evidence and the §8 test of `docs/state_recorder_format.md`, generalised.

**Hash definition (binding).** The state hash `H(state)` is SHA-256 (hex, lowercase) over the **payload bytes** of a fresh single-part recorder save: `StateRecorderImpl` with `SetValidating(false)`, `SetIsLastPart(true)`, `PhysicsSystem::SaveState(recorder, EStateRecorderState::All, nullptr)`, digest over `GetData()`/`GetDataSize()` — exactly §4/§3.3 of the recorder spec. A secondary human-readable canonical dump (per body, sorted by `BodyID`: index, serial, COM position bits, rotation, linear/angular velocity, activation) is produced on mismatch only, to localise divergence; it is not the gate artefact. PNG hashes (today's `scripts/verify_all.sh` determinism step) are **not** acceptable determinism evidence for Gate D — rendering can mask physics divergence and vice versa.

**Scene.** Primary: existing `BoxStack` (55 dynamic boxes + ground; contact-rich). Secondary (report, same criteria): `MixedPrimitives`. dt = 1/60 s, `collisionSteps = 2`, gravity `(0,−9.81,0)`, solver settings §1.2, sleeping enabled (scene default). Body configuration is immutable after scene load for the whole run (recorder spec §6.4: Jolt does not save per-body config; changing it between save and restore voids the comparison by construction, and is prohibited here).

**Sub-cases.**

| Case | Procedure | Comparison |
|---|---|---|
| FD-01a in-process resets | Build scene, run 1000 steps, record `H1000`. `pv_reset`-equivalent: destroy and rebuild the `PhysicsSystem` in-process, run 1000 steps again. Repeat 3×. | all `H1000` equal |
| FD-01b separate processes | 5 independent process invocations, same flags/binary, 1000 steps each, print `H1000`. | all equal |
| FD-01c thread sweep | `--threads ∈ {1,2,4,8}`, 1000 steps each (fresh process per count). | all `H1000` equal to FD-01a/b reference. **No tolerance** — thread scheduling must not change results |
| FD-01d save@500 → restore → continue | Run A: 1000 steps uninterrupted → `H1000`. Run B: 500 steps → save (JVSR file *and* in-memory image, recorder spec §4/§7) → restore into a **fresh** `PhysicsSystem`/process built from the identical scene → hash immediately (`H500′`) → continue 500 steps → `H500+500`. | `H500′ == H500` (Run A's step-500 hash) **and** `H500+500 == H1000`, byte-exact |
| FD-01e build matrix | FD-01a+d repeated on Debug, Release, ReleaseASAN builds (recorder spec §8.2.4). ASan run must report zero sanitizer findings (Gate B). | equal within each build; cross-build equality is *not* required (ABI hash correctly rejects cross-ABI blobs, FD-13E) |

**Measured quantities.** `H1000` per run, `H500`, `H500′`, thread count, step count, `dt`, solver-settings dump, ABI signature hash, `JPH_VERSION_ID`.

**Pass/fail.** PASS iff every equality above holds exactly. Any mismatch ⇒ FAIL (Gate D and Gate E both blocked). Permitted responses are investigation only (§6.1): suspected sources, in order — wall-clock/`dt` leakage into stepping, unordered-container iteration in harness or scene build, body-config change across save/restore, job-system parameter not actually applied (verify pool was constructed with the requested thread count), FMA/ISA differences between runs of the *same* binary (should not occur; its occurrence is itself a FAIL to report, not to tolerance away).

**Headless.** Physics-only; no rendering. Proposed flags: `--fidelity FD-01 --steps 1000 --threads N [--state-out F.jvsr] [--state-in F.jvsr --save-at-step 500]` (§4.3). The pre-existing PNG-hash smoke check (`scripts/verify_all.sh` determinism step, `--dump-png` at 5 frames) is retained as a *diagnostic* render-path check only (§1.4); it never substitutes for the state-hash criteria above. FD-01d requires the recorder implementation (recorder spec §7 `pv_state_save/load[_memory]`); until it lands, FD-01d is BLOCKED (not skipped, not passed) and Gate D cannot pass.

---

### FD-02 — Free fall (zero drag)

**Setup (exact).** Empty world: no ground, no other bodies (nothing to contact). One dynamic sphere, radius `r = 0.1 m`, mass `m = 1 kg` (mass-properties override), COM at `(0, y0, 0)`, identity rotation, `mLinearDamping = mAngularDamping = 0`, friction/restitution irrelevant (no contacts) but set explicitly (0/0), sleeping disabled, gravity scale 1, `mMotionQuality = Discrete`. Gravity `(0,−9.81,0)` m/s² (constant in the state recorder/config dump).

**Sub-cases.**

| Case | y0 | v0 | Duration |
|---|---|---|---|
| FD-02a drop from rest | 150 m | (0, 0, 0) m/s | 5 s (falls 122.625 m, ends at 27.375 m in free space) |
| FD-02b toss upward | 10 m | (0, +10, 0) m/s | 5 s (apex 15.097 m at 1.019 s; ends at −62.625 m, still no ground) |

**Measured.** COM `y(t_k)` and `v_y(t_k)` every step; `x(t)`, `z(t)` sampled likewise (both must remain exactly `x0`, `z0` — no lateral drift).

**Ground truth.**

```
y(t)   = y0 + v0·t − ½·g·t² ,   g = 9.81 m/s²
v_y(t) = v0 − g·t
discrete (symplectic Euler, §1.6): y_N = y0 + v0·t_N − ½·g·t_N² − ½·g·t_N·h   (for v0 applied from step 1)
```

Final expectations: FD-02a `y(5) = 27.375 m`, `v_y(5) = −49.05 m/s`; FD-02b `y(5) = −62.625 m`, `v_y(5) = −39.05 m/s`.

**Tolerance / pass-fail.**

- **Gate run:** `h = 1/60000 s`, 300 000 steps per sub-case, `collisionSteps = 1`, single-threaded. Truncation offset ½·g·t·h = 0.409 mm < ¼ budget. PASS iff `|y_meas(5 s) − y(5 s)| < 1e-3 m` **and** `|v_y,meas(5 s) − v_y(5 s)| < 1e-3 m/s` **and** lateral drift `|x−x0|, |z−z0| < 1e-9 m` (exactly zero in exact arithmetic; gate at float-zero), for both sub-cases.
- **Production-dt diagnostic (non-gating for the 1e-3 m continuous bound, gating for the discrete bound):** same rigs at `h = 1/60 s` (300 steps) and `h = 1/600 s` (3000 steps) must match the *discrete* formula to < 1e-3 m. This is the evidence that the production-stepped viewer (1/60 s accumulator) integrates the claimed scheme. Report both errors; a discrete-model failure at production `dt` is a Gate D FAIL.

**Headless.** Physics-only rig (§4.4 `FidelityFreeFall`). `--dt 1/60000 --steps 300000 --threads 1` *(proposed)*. This is the one test whose step count is large by design; single body, single thread — budget 60 s (§2). No existing scene substitutes (all six scenes have contacts and Jolt-default damping).

---

### FD-03 — Projectile trajectory (5 launch angles)

**Setup (exact).** Flat static ground: box top plane at `y = 0` (box 400 m × 2 m × 40 m, centre `(50, −1, 0)`), friction 0, restitution 0 (landing is detected, not bounced). One dynamic sphere, `r = 0.1 m`, `m = 1 kg`, damping 0/0, sleeping disabled, friction 0, restitution 0, `Discrete`. Launch from COM `(0, 0.1, 0)` (centre height = radius, i.e. trajectory starts/ends at `y = y0 = 0.1 m`) with speed `v0 = 20 m/s` at angles `θ ∈ {15°, 30°, 45°, 60°, 75°}` above horizontal in the +X direction: `v = (v0·cosθ, v0·sinθ, 0)`. Gravity `(0,−9.81,0)`. No other bodies.

**Measured.** COM trajectory samples every step until landing (first sample with `y ≤ 0.1 m` after launch, searched up to `t = 6 s`), `z(t)` throughout. Landing time/range by linear interpolation between the last sample above and first sample at/below `y0` (bracket width = one step; interpolation error is O(h²) and inside budget at gate `dt`). Apex: maximum sampled `y`, refined by a parabola through the three samples around the maximum (vertex value = apex estimate; sample spacing bias removed to O(h²)).

**Ground truth (launch and landing at same height `y0`).**

```
range  R  = v0²·sin(2θ)/g
apex   H  = y0 + (v0·sinθ)²/(2g)
flight T  = 2·v0·sinθ/g
```

| θ | R (m) | H (m) | T (s) |
|---:|---:|---:|---:|
| 15° | 20.387 | 1.466 | 1.055 |
| 30° | 35.312 | 5.197 | 2.039 |
| 45° | 40.775 | 10.294 | 2.883 |
| 60° | 35.312 | 15.391 | 3.531 |
| 75° | 20.387 | 19.122 | 3.939 |

(`H` includes `y0 = 0.1 m`.) `z(t) ≡ 0`.

**Tolerance / pass-fail.** Gate run at `h = 1/2400 s`, `collisionSteps = 1`, single-threaded (truncation-induced range error < 0.02 % at all five angles — see §1.6; run until landing + 1 step per angle). PASS iff for **every** angle: `|R_meas − R| / R < 0.002` (0.2 %) **and** `|H_meas − H| / H < 0.002` **and** `|z| < 1e-9 m` throughout. Production-`dt` (1/60 s) diagnostic: compare against the discrete-trajectory range/apex obtained by solving the §1.6 discrete `y_N` for its crossing of `y0` (report; binding bound 0.2 % against the discrete values).

**Headless.** Physics-only rig (`FidelityProjectile` with `--angle`/`--speed` parameters defaulting as above). `--dt 1/2400 --threads 1` *(proposed)*. Landing contact after the measurement window is irrelevant (friction/restitution 0 chosen so a late bounce cannot corrupt the interpolated crossing, which is computed from pre-contact samples only).

---

### FD-04 — Inclined-plane friction

**Setup (exact).** Ramp: static box, full dimensions 12 m (along slope) × 0.4 m (thick) × 3 m (wide), rotated about Z by `−θ` so its top surface is the plane through the origin with unit normal `n = (−sinθ, cosθ, 0)` and downslope direction `d = (cosθ, −sinθ, 0)`. Ramp centre `= −0.2·n`. A static catch floor at `y = −5 m` (top plane) exists only so a sliding body cannot fall forever after leaving the ramp; it is never reached inside a measurement window.

Body: dynamic box 0.5 m cube (half-extent 0.25 m), mass `m = 10 kg`, rotation = ramp rotation, COM spawned at `p0 = n·(0.25 + 0.001) + d·s0` with `s0 = −1 m` (1 m upslope of the origin, 1 mm above the surface — the drop is part of the transient, excluded from hold measurement by the settle rule below), `v = ω = 0`. Damping 0/0, restitution 0 on both bodies, friction `μ` equal on both bodies (combined = `μ` under the geometric-mean rule). Gravity (0,−9.81,0). Sleeping disabled (a sleeping body would mask creep in hold cases).

Slope coordinate of the COM: `s(t) = (p_com(t) − p0)·d`, normal coordinate `u(t) = (p_com(t) − p0)·n`. Run length 5 s (300 steps at 1/60 s, `collisionSteps = 2`) per case.

**Cases.**

| Case | θ | μ | tan θ | Regime | Expectation |
|---|---|---:|---:|---|---|
| FD-04-H1 | 10° | 0.50 | 0.176 | hold | stays |
| FD-04-H2 | 20° | 0.50 | 0.364 | hold | stays |
| FD-04-H3 | 25° | 0.50 | 0.466 | hold (near-boundary, tanθ/μ = 0.93) | stays |
| FD-04-K1 | 30° | 0.20 | 0.577 | slide | a = 3.206 m/s² |
| FD-04-K2 | 45° | 0.30 | 1.000 | slide | a = 4.856 m/s² |
| FD-04-K3 | 20° | 0.10 | 0.364 | slide | a = 2.433 m/s² |

All kinetic μ < 0.5 (the cube's tipping threshold `μ_tip = (0.25 m half-width)/(0.25 m COM height) = 0.5`), so the block must slide flat, not tip — rotation angle is measured as a guard.

**Ground truth.**

```
hold:    tanθ < μ  ⇒  s(t) ≡ 0
kinetic: a = g·(sinθ − μ_k·cosθ)     (Jolt has a single friction coefficient; μ_k here is that coefficient mobilised in sliding)
         s(t) = ½·a·(t−t_r)² on the fitted window
```

**Tolerance / pass-fail.**

- Hold cases: PASS iff `max |s(t) − s(t_settle)| < 1e-4 m` over samples from `t_settle` (first step with a contact manifold on the ramp, ≤ 10 steps in) to 5 s, **and** final `|v| < 1e-4 m/s`, **and** rotation from spawn < 0.1°. FD-04-H3 has only 7 % margin to the friction limit; solver creep there is a legitimate FAIL (§6.1), not grounds to re-tune μ.
- Kinetic cases: fit `s(t) = c0 + c1·t + c2·t²` (least squares) over `t ∈ [0.3 s, 1.2 s]` (body still on the ramp: travel ≤ ½·4.856·1.2² ≈ 3.5 m < ramp half-length from `s0`, 5 m upslope run-out remaining). PASS iff `|2·c2 − a| / a < 0.01` (1 %) **and** rotation < 1° over the window **and** `u(t)` stays within `[−0.002, +0.005] m` of its settled value (no lift-off, no sinking beyond slop §1.2).

**Headless.** Physics-only rig (`FidelityIncline`, parameters `--incline-deg`, `--mu`). Per-case 300 steps.

---

### FD-05 — Surface velocity: `EstimateCollisionResponse`, conveyor belts, rotating drums

Jolt v5.7.0 exposes `JPH::EstimateCollisionResponse(const Body&, const Body&, const ContactManifold&, CollisionEstimationResult&, const ContactSettings&, float inMinVelocityForRestitution = 1.0f, uint inNumIterations = 10)` (verified in fetched `Physics/Collision/EstimateCollisionResponse.h`). It estimates post-collision velocities/impulses from body velocities **plus** contact surface velocities carried in `ContactSettings` (`mRelativeLinearSurfaceVelocity`, `mRelativeAngularSurfaceVelocity` — the documented conveyor-belt mechanism, `ContactListener.h`: relative surface velocity of body 2 minus body 1; the angular field is relative to body 1's COM, with the header's correction identity for re-referencing to body 2's COM). FD-05 tests all three layers: the estimator arithmetic, the listener-injected conveyor, and the kinematic-drum mechanism. **The two mechanisms must never be active simultaneously on the same contact** (a rotating kinematic body's own velocity already enters the friction solve; injecting the same surface velocity through the listener would double it). Each rig states exactly one mechanism.

**Common analytic result (single contact point, sticking friction, restitution 0).** A sphere (mass `m`, radius `R`, `I = 2/5·m·R²`) at rest, contact point at `r_c = (0,−R,0)` relative to its COM, surface moving tangentially at `U` (normal-direction relative velocity 0): the friction impulse `J` required for the contact point to reach `U` gives contact-point velocity gain `J·(1/m + R²/I) = J·(3.5/m)`, hence

```
v_com  = U/3.5
ω      = U/(1.4·R)     (about the axis r_c × tangent, sign per geometry below)
```

#### FD-05-D — Direct `EstimateCollisionResponse` probes (gate)

Synthetic single-point manifolds fed to `EstimateCollisionResponse` with `inNumIterations = 10`, restitution 0, combined friction 0.8, bodies' own velocities zero; only the `ContactSettings` surface-velocity fields carry the motion. Manifold normal/point sign conventions must be matched to the solver's (pilot-calibrated once, then frozen in the rig code; the *magnitudes* below are the gate).

| Probe | Surface motion | U | Expected sphere result |
|---|---|---|---|
| D1 conveyor | `mRelativeLinearSurfaceVelocity = (+2, 0, 0) m/s`, angular 0. Sphere `m=1 kg`, `R=0.25 m`, COM `(0,0.25,0)` on static plane top `y=0`, contact `(0,0,0)` | 2.0 m/s | `v = (0.571429, 0, 0) m/s`, `ω = (0, 0, +5.714286) rad/s` |
| D2 drum top | Drum cylinder `R_d=1 m`, axis Z, COM `(0,−1,0)`, top contact `(0,0,0)`; sphere as D1 resting at the top point. `ω_surf = (0,0,−1.5) rad/s` (top surface moves +X). Settings solved from the header identity so that `mRelativeLinear + mRelativeAngular × r1 = (+1.5,0,0)` at the sphere's contact point `r1=(0,−0.25,0)`: `mRelativeAngular=(0,0,−1.5)`, `mRelativeLinear=(+1.875,0,0)` | 1.5 m/s | `v = (0.428571, 0, 0) m/s`, `ω = (0, 0, +4.285714) rad/s` |
| D3 drum side | Contact at drum side point `(1,0,0)`, sphere COM `(1.25,0,0)` (gravity off for this direct probe), `ω_surf = (0,0,+2) rad/s` ⇒ surface velocity at contact `(0,+2,0)` m/s; settings fields solved likewise | 2.0 m/s | `v = (0, 0.571429, 0) m/s`, `ω = (0, 0, −5.714286) rad/s` |

PASS (each probe): `|v_est − v_exp| ≤ 0.01·U` m/s and `|ω_est − ω_exp| ≤ 0.01·U/R` rad/s (vector-norm errors). Friction impulse magnitude is reported (expected `|J| = m·U/3.5`) with a 2 % diagnostic bound.

#### FD-05-B1 — Conveyor belt, listener-injected surface velocity (gate, behavioural)

Static belt: box top at `y=0`, 20 m × 4 m in plan, friction 0.8, restitution 0. A `ContactListener` on box–belt contacts sets the relative linear surface velocity to the belt's `U = (+2, 0, 0) m/s` (sign chosen by whether belt is body 1 or body 2 in the callback — the listener must handle both orders; this ordering handling is part of what is tested). Dynamic box 0.5 m cube, `m = 2 kg`, spawned 1 mm above the belt at rest, damping 0/0, friction 0.8, restitution 0, sleeping disabled. Gravity (0,−9.81,0). Run 5 s (300 steps).

PASS: mean `v_x` over the last 60 steps within 1 % of `U` (`|mean − 2.0| ≤ 0.02 m/s`), `max|v_y| ≤ 0.05 m/s` and `max|v_z| ≤ 0.05 m/s` over the same window, penetration ≤ 0.002 m (slop), no rotation > 1°. (Diagnostic, non-gating: same rig with a *kinematic* belt body at velocity `(2,0,0)` m/s and no listener injection.)

#### FD-05-B2 — Rotating drum, kinematic body (gate, behavioural; tolerance pilot-confirmed)

Kinematic cylinder, radius `R_d = 1 m`, width 1 m, axis Z, COM `(0, 1, 0)` (bottom point at `y=0`, top at `y=2`), angular velocity `ω = (0,0,−1) rad/s` re-asserted before every `Update` (top surface moves +X at `U = ω·R_d = 1 m/s`). **No listener injection** (kinematic-velocity mechanism only). Dynamic box 0.4 m cube, `m = 1 kg`, spawned on top `(0, 2.2+0.001, 0)`, friction 0.9 both, restitution 0, damping 0/0. Gravity (0,−9.81,0). Run 1.5 s (90 steps) — long enough to be carried measurably, short enough to stay near the top.

PASS: contact maintained (a belt/box contact manifold present) in ≥ 90 % of samples after step 15; COM horizontal displacement `> 0.3 m` in +X (carried, not slipped in place); geometric penetration into the drum ≤ 0.005 m at every sample; tangential COM velocity at the contact-angle samples within 35 % of the local drum surface speed `|ω × r_contact|` (loose behavioural bound — the drum's curvature makes the box's exact trajectory solver-path-dependent; the *precision* gate for drums is FD-05-D2/D3). All FD-05 tolerances in this subsection marked pilot-confirmed must be re-confirmed by the FD-05 pilot run and then frozen in the rig code before the first Gate D evidence run (§7, Q3).

**Headless.** Rig `FidelitySurfaceVelocity` with `--surface-mode {direct,conveyor,drum}` *(proposed)*. Direct probes need no stepping at all.

---

### FD-06 — Spring–damper / simple harmonic oscillator

**Realisation (binding choice).** Jolt v5.7.0 has no standalone spring-constraint class; the spring is realised as a **soft `DistanceConstraint`**: `mMinDistance = mMaxDistance = L0 = 2 m` (anchor point to mass COM at rest), `mLimitsSpringSettings` in `ESpringMode::StiffnessAndDamping` with `mStiffness = k` (N/m) and `mDamping = c` (N·s/m) — i.e. the `F = −k·x − c·v` equation documented in `SpringSettings.h`. (A harness-applied external force `F = −k·x − c·v` is an acceptable *diagnostic* cross-check of the integrator, but does not satisfy this test: FD-06 gates the solver spring.) Note the `SpringSettings.h` warning that explicit-Euler damping-0 springs still lose a little energy per step; undamped-case amplitude decay is therefore reported, while period remains gated.

**Setup (exact).** Static anchor body (small box) at origin. Dynamic sphere `r = 0.1 m`, mass `m = 2 kg`, COM spawned at `(L0 + x0, 0, 0)` with `x0 = +0.5 m`, `v = ω = 0`. Gravity **zero** `(0,0,0)` (isolates the spring axis; the distance constraint leaves transverse DOF free, and with zero transverse initial conditions motion stays axial — transverse displacement is measured as a guard). No contacts (anchor far from path extremes), damping 0/0 (all damping is the spring's `c`), restitution/friction irrelevant, sleeping disabled. `k = 200 N/m` ⇒ `ω_n = sqrt(k/m) = 10 rad/s`, `f_n = 1.5915 Hz`, `T_n = 0.62832 s`.

**Cases.**

| Case | ζ = c / (2√(km)) | c (N·s/m) | Run length |
|---|---:|---:|---:|
| FD-06-U undamped | 0 | 0 | 1200 steps (20 s, ≈31 periods) |
| FD-06-D1 light | 0.05 | 2.0 | 1200 steps |
| FD-06-D2 moderate | 0.20 | 8.0 | 900 steps (15 s) |

dt = 1/60 s (production), `collisionSteps = 1`. ≈37.7 samples/period.

**Measured.** Axial displacement `x(t) = (p_com − anchor)·x̂ − L0` every step. Period: intervals between successive same-direction zero crossings of `x`, each crossing linearly interpolated between bracketing samples; report mean period over ≥ 20 crossings (U) / ≥ 10 (D1, D2). Log decrement: per-cycle peak amplitudes `a_n` (parabola-refined through the 3 samples around each extremum of either sign, alternating peaks counted as half-cycles with the standard `δ = (1/n)·ln(a_0/a_n)` over full cycles only), linear-regression slope of `ln a_n` vs cycle index.

**Ground truth.**

```
ω_n = sqrt(k/m) = 10 rad/s
ζ   = c/(2·sqrt(k·m))
ω_d = ω_n·sqrt(1−ζ²) ,   T_d = 2π/ω_d
δ   = 2π·ζ/sqrt(1−ζ²)        (per full cycle)
U:  T = 0.62832 s ;  D1 (ζ=0.05): T_d = 0.62911 s, δ = 0.31455 ;  D2 (ζ=0.20): T_d = 0.64127 s, δ = 1.28255
```

**Tolerance / pass-fail.** PASS iff for every case `|T_meas − T_d| / T_d < 0.015` (1.5 %) and, for D1/D2, `|δ_meas − δ| / δ < 0.015` (1.5 %); plus guards: transverse displacement < 1e-3 m, no contact ever recorded, finite state throughout (FD-13A). Symplectic-Euler frequency shift at `ωh = 1/6` is ≈ +0.12 % (`ω_disc = (2/h)·asin(ωh/2)`), inside the 1.5 % budget with ≥ 10× margin — discretisation is not an excuse available for a failure here.

**Headless.** Rig `FidelitySpringSHO` (`--stiffness`, `--damping`, `--mass` parameters). Physics-only.

---

### FD-07 — Elastic collisions (restitution 1, friction 0, damping 0, zero gravity)

**Setup (exact, common).** Gravity `(0,0,0)`. Both bodies: friction 0, restitution 1 (combined = max = 1), linear/angular damping 0, sleeping disabled, `Discrete`. `mMinVelocityForRestitution = 1.0 m/s` (frozen default, §1.2) — all approach speeds below exceed it. Bodies start far apart (gap ≥ 2 m), no other bodies.

**Sub-cases.**

| Case | Bodies | Masses | Initial velocities |
|---|---|---|---|
| FD-07-S1 head-on spheres | Sphere `R=0.5 m` A at `(−3,0,0)`, sphere `B` at `(+3,0,0)` | ratios **1:1, 1:10, 1:100** (light = 1 kg, heavy = 10 / 100 kg via mass override; equal radii) | heavy→light: A `(+3,0,0)`, B `0`. Repeat light→heavy (velocities swapped, masses swapped) |
| FD-07-B1 oblique boxes | Box 1 m cube A (1 kg) at `(−2, 0.3, 0)`, box 1 m cube B (10 kg) at `(2,0,0)` — 0.3 m impact offset in Y gives a partial face/corner hit and real angular response | 1:10 | A `(+3,0,0)`, B `(−1,0,0)`, both ω=0. Variant B2: 1:1 |

Sphere masses: equal radii with mass override (density ratio would also work; override is the controlled variable). Reference outcomes for FD-07-S1 (1D elastic, sanity-checked against measurement): 1:1 equal masses exchange velocities; 1:100 heavy at 3 m/s continues at `(100−1)/(100+1)·3 = 2.941 m/s`, light recoils at `2·100/101·3 = 5.941 m/s`.

**Measured.** Per body each step: `v`, `ω`, COM position, rotation (⇒ `I_world`, §1.5). **Pre-collision sample** = last step before the first contact manifold for the pair exists (verified via contact count). **Post-collision sample** = first step after the last contact step at which the pair is again contact-free with separating relative normal velocity > 0, searched within 300 steps; the whole contact episode (usually 1–3 steps at `collisionSteps = 2`) is excluded from both samples. Quantities: total `p = Σ m·v`, total `L_O = Σ(p_com × m·v + I_world·ω)` about the fixed origin, total KE (§1.5), system COM trajectory.

**Ground truth.** With no external forces/impulses, `p`, `L_O`, and (restitution 1) KE are conserved across the episode; system COM moves uniformly: `R_com(t) = R_com(0) + (p/M)·t`.

**Tolerance / pass-fail (per brief, absolute, no rescaling).** PASS iff for every sub-case:

- `|Δp_i| < 1e-5 kg·m/s` for each component `i`, and `|ΔL_{O,i}| < 1e-5 kg·m²/s` for each component;
- `|KE_post − KE_pre| / KE_pre < 0.005` (0.5 %);
- COM uniformity: max deviation from the uniform-motion line over pre/post samples < 1e-4 m (diagnostic-grade guard).

The 1e-5 bounds are deliberately at float32 solver resolution for the 100 kg case (impulses ~10² N·s). They are **not** to be converted to relative tolerances if a pilot misses them: a miss is a reported FAIL (§6.1) and the deviation, with achieved floor, is recorded in the dossier (§7, Q4). Positional (Baumgarte) correction during the contact episode is the expected error source; it acts on positions/velocities of the pair and is internal, so momentum conservation is the sensitive probe of solver correctness here.

**Headless.** Rig `FidelityElasticCollision` (parameters: shape pair, masses, velocities, offset). dt = 1/60 s, `collisionSteps = 2`, threads 1.

---

### FD-08 — Energy: pendulum & Newton's cradle (5 000 steps)

**Common.** dt = 1/60 s, `collisionSteps = 2`, threads 1, damping 0/0 on all dynamic bodies, sleeping disabled (a sleeping pendulum would freeze the energy comparison), friction 0 on all pairs (no contacts are intended except cradle bob–bob, where friction 0 is set), restitution: pendulum n/a (no contacts); cradle bobs restitution 1. Energies harness-computed per §1.5 with a **per-rig datum**: `E = KE + Σ m·g·(y − y_ref)` where `y_ref` is the rig's lowest-point/rest plane (stated per rig below), so `E0` is the swing energy above datum and the ratio `E_final/E0 ≤ 1.001` is meaningful (with a world-origin datum the constant offset would dilute the bound by an order of magnitude). `E0` is measured at the release sample (step 0 state, before any `Update`), not computed from spawn parameters; spawn-parameter values below are sanity checks.

#### FD-08-P — Pendulum

Static anchor body at `(0, 3, 0)`. Bob: sphere `r = 0.1 m`, `m = 1 kg`, constraint point at its COM, `DistanceConstraint` (hard, spring frequency 0) to the anchor, length `L = 2 m`. Released from rest at 30° from vertical: COM `(0 + L·sin30°, 3 − L·cos30°, 0) = (1.0, 1.267949, 0)`. Gravity (0,−9.81,0). Period (small-angle) `T ≈ 2π√(L/g) = 2.837 s`; 5000 steps = 83.33 s ≈ 29 periods.

Datum `y_ref = 3 − L = 1 m` (lowest COM point). `E(t) = KE(t) + m·g·(y_com(t) − y_ref)`; sanity check `E0 = 1·9.81·(1.267949 − 1) = 2.628 J` (KE₀ = 0).

#### FD-08-C — Newton's cradle (simplified bifilar-free rig)

Five bobs, spheres `r = 0.1 m`, `m = 0.5 kg` each, centres on X axis at spacing `0.201 m` (1 mm gaps — touching spawns are avoided per the heap-corruption note in `Scenes.cpp`), each hung from its own static anchor directly above by a hard `DistanceConstraint`, length `1 m`; anchors at `y = 3 m`, bob rest COMs at `y = 2 m`, `x ∈ {−0.402, −0.201, 0, 0.201, 0.402}`. Bob 1 (leftmost, anchor at `x = −0.402 m`) displaced outward along its swing arc to 30°: COM `(−0.402 − sin30°·1, 3 − cos30°·1, 0) = (−0.902, 2.133975, 0)`, released from rest; others at rest at their lowest points. Gravity (0,−9.81,0).

Datum `y_ref = 2 m` (rest COM plane). `E(t) = Σ KE_i + Σ m·g·(y_i − y_ref)`; sanity check `E0 = 0.5·9.81·(2.133975 − 2) = 0.657 J` (only bob 1 is above datum, all KE₀ = 0); the harness-measured release-state value defines the gate.

**Measured.** `E(t)` every step; per-cycle apex energies (samples where the relevant bob's swing velocity changes sign at an apex — pendulum bob for FD-08-P, outermost bobs for FD-08-C).

**Tolerance / pass-fail (per brief).**

- PASS iff `E_final ≤ 1.001 · E0` at step 5000 for both rigs, **and** every per-cycle apex energy `≤ 1.001 · E0` (phase-matched comparison — sampling `E` at arbitrary phase is exact for a conservative system, so any sample exceeding the bound is real energy creation; the apex envelope is reported as the diagnostic).
- Energy *loss* beyond 0.1 % (`E_final < 0.999·E0`) is an **advisory alert** in the report (it indicates unintended damping/solver dissipation and must be investigated), but the binding Gate D criterion is the brief's upper bound above. Advisory ≠ pass-condition change: the alert text is recorded verbatim in the dossier's known-deviations field (§5.1).

**Headless.** Rigs `FidelityPendulum`, `FidelityCradle`. 5000 steps each, physics-only.

---

### FD-09 — Tower stability: 20-box stack, sleep convergence, wake-on-impulse

**Setup (exact).** Ground: static box 20 m × 2 m × 20 m, centre `(0,−1,0)`, top plane `y=0`. Twenty dynamic boxes, 1 m cubes (half-extents 0.5 m), mass `m = 100 kg` each (density-equivalent 100 kg/m³), identity rotation, COMs at `(0, 0.5 + i·1.0 + 0.001, 0)` — 1 mm vertical gaps (`i = 0…19`; exact-touching spawns are avoided, cf. the `Scenes.cpp` note that zero-distance manifolds corrupted the heap in `MixedPrimitives`). Friction 0.5 on boxes and ground (combined 0.5), restitution 0, linear/angular damping at Jolt defaults **explicitly set** (0.05/0.05), sleeping **enabled** (per-body `mAllowSleeping = true`, `PhysicsSettings::mAllowSleeping = true`; sleep thresholds §1.2 frozen). Gravity (0,−9.81,0). dt = 1/60 s, `collisionSteps = 2`, threads 1 (thread-invariance is FD-01's job, not this test's).

Run: **3600 steps** (60 s). Settled reference: top-box (i=19) COM horizontal position at step 600 (`t = 10 s`, after the 1 mm drops have settled).

**Measured (every step).**

- Top-box COM `p_top(t)`: horizontal drift `d_h(t) = |(x,z)_top(t) − (x,z)_top(600)|`; vertical jitter: per 60-step sliding window, `max y_top − min y_top` within the window.
- All boxes: COM positions (max `|Δx|,|Δz|` from spawn-aligned column), velocities, active/sleeping state, max contact penetration (listener manifold) over the stack contacts.
- First step at which **all 20** dynamic bodies are simultaneously inactive (sleeping).

**Ground truth.** A perfectly aligned stack under gravity with no perturbation: COMs remain on the column axis; after the initial 1 mm settle drops, motion decays to sleep. No closed-form trajectory — the expectations are the stability bounds below.

**Tolerance / pass-fail.**

- PASS iff all of:
  1. `max_{t ∈ [600, 3600]} d_h(t) < 0.02 m` (top-box horizontal drift);
  2. every 60-step window fully inside `[600, 3600]` has vertical jitter `< 1e-3 m`;
  3. every box's horizontal displacement from its spawn `(x,z)` < 0.02 m at step 3600, and max penetration < 0.002 m (slop) after step 600;
  4. **sleep convergence:** all 20 boxes asleep (inactive) at some step ≤ 3600, and still asleep at step 3600 (report the step index);
  5. **wake-on-impulse:** at step 3600, with the stack asleep, apply impulse `J = (100, 0, 0) N·s` to the top box **at its COM** (`Δv = 1 m/s` for 100 kg) via `BodyInterface::AddImpulse`. PASS requires: top box active with `|v_x| > 0.5 m/s` after the very next step; horizontal displacement > 0.05 m within the following 60 steps; stack remains bounded (no body velocity > 10 m/s, no NaN — FD-13A invariant), i.e. the impulse wakes and moves the tower without exploding it.

**Headless.** Rig `FidelityTower20` (parameters `--boxes 20 --box-kg 100`). The existing `BoxStack` scene (55 × 0.25 m half-extent boxes in a pyramid, default densities) is a useful smoke proxy but is **not** FD-09: different geometry, mass, and height. 3600 steps of 21 bodies at 10 velocity iterations is the heaviest contact rig in the suite; budget 30 s.

---

### FD-10 — Heavy-on-light 50:1 stack penetration

**Setup (exact).** Ground as FD-09. Light box: 1 m cube, `m_light = 2 kg`, COM `(0, 0.501, 0)`. Heavy box: 1 m cube, `m_heavy = 100 kg` (ratio **50:1**), COM `(0, 1.502, 0)` (1–2 mm gaps as FD-09). Friction 0.5 all pairs, restitution 0, damping defaults explicit (0.05/0.05), sleeping enabled. Gravity (0,−9.81,0). dt = 1/60 s, `collisionSteps = 2`, 1800 steps (30 s) per configuration.

Configurations: (a) heavy-on-light (gate); (b) heavy-bottom/light-top control (diagnostic — establishes the harness's penetration floor without the adverse ratio).

**Measured.** For the heavy–light contact pair, every step after step 60: manifold penetration depth (max over contact points, via listener); geometric overlap `overlap_y = (0.5+0.5) − (y_heavy − y_light)` (valid while both remain axis-aligned within 1° — measured orientation guard); light-box COM `y` (sinking); both boxes' velocities/activity.

**Ground truth.** Static equilibrium: the pair rests with penetration ≈ solver slop (0.002 m, §1.2), not the 0.02 m bound. The bound exists to catch mass-ratio-driven sinking/explosion, the classic failure mode this rig probes.

**Tolerance / pass-fail.** PASS (config a) iff `max penetration < 0.02 m` **and** `max overlap_y < 0.02 m` over steps 60…1800, light-box settled `y` within 0.02 m of its post-settle (step-60) value, and both boxes asleep or `|v| < 1e-3 m/s` at step 1800. Config (b) is reported with the same metrics (expected ≪ bound).

**Headless.** Rig `FidelityHeavyLight` (`--ratio 50`, `--heavy-kg 100`). Phase-2 optional variant: heavy body built as `OffsetCenterOfMassShapeSettings`-wrapped box — recorded as diagnostic only, not part of the gate criteria above.

---

### FD-11 — CCD anti-tunnelling (LinearCast, 500 m/s)

**Setup (common, exact).** Gravity zero (isolates the cast; at 500 m/s the flight to the wall takes 0.01 s and gravity would move the projectile < 0.5 mm). Projectile: sphere `r = 0.05 m`, `m = 0.5 kg`, friction 0, restitution 0, damping 0/0, sleeping disabled, **`mMotionQuality = LinearCast`** (§1.2 settings `mLinearCastThreshold = 0.75`, `mLinearCastMaxPenetration = 0.25` frozen). At dt = 1/60 s the projectile moves **8.33 m per step** (4.17 m per collision substep at `collisionSteps = 2`) — 400× the wall thickness; without a cast it tunnels with probability ≈ 1.

Wall: plane `x = 0`, dimensions 4 m (Y: 0…4 m) × 4 m (Z: −2…2 m), thickness **0.02 m** where the shape has thickness:

| Wall type | Shape | Geometry |
|---|---|---|
| Box | `BoxShape` half-extents `(0.01, 2, 2)` m, centre `(0, 2, 0)` | faces at `x = ±0.01 m` |
| Mesh | `MeshShape` quad, two triangles, vertices in plane `x=0` | surface at `x = 0` (diagonal triangulation; the cast must not slip through the diagonal edge) |
| Plane | `PlaneShape`, normal `(−1,0,0)`, point `(0,2,0)` | infinite plane `x = 0` (thickness N/A; crossing defined below) |

Projectile starts at `(−5, y0, z0)` with velocity `(+500, 0, 0) m/s`. **Offset-COM sub-variant** (every third trial): projectile shape wrapped in `OffsetCenterOfMassShapeSettings` with geometric centre offset `(0.02, 0.01, 0) m` from the COM (offset < radius, inner radius > 0 as `LinearCast` requires), same COM start/velocity.

**Randomisation (deterministic, platform-independent).** 100 trials, `seed = 0xFD11D` (fixed in the rig; overridable via `--seed` for investigation runs, whose results are then non-gating diagnostics). Per-trial parameters derived by `splitmix64(seed + trial)` integer hashing (no `std::uniform_real_distribution` — its sequence is implementation-defined): `y0 ∈ [0.5, 3.5] m`, `z0 ∈ [−1.75, 1.75] m`, wall type cycles `trial mod 3`, offset-COM when `trial mod 3 == 2`… (exact mapping frozen in rig code and printed in the report). Speed is fixed at 500 m/s for the gate (the brief's value); a `--speed` sweep is diagnostic only.

**Procedure per trial.** Fresh `PhysicsSystem` (or fully reset equivalent), build wall + projectile, `OptimizeBroadPhase`, step up to 30 steps (0.5 s — the wall is reached in the first step; the remaining steps let the stopped/sliding projectile settle). Record contact events for the pair and projectile COM `x` every step.

**Tunnel definition.** A trial tunnels iff at any post-step sample the projectile COM satisfies `x > x_wall_face + r` (box: `0.01 + 0.05`; mesh/plane: `0 + 0.05`) **without** a prior recorded contact for the pair. (For the offset-COM variant the same COM criterion applies.)

**Tolerance / pass-fail.** PASS iff **0 tunnels in 100 trials**. **Positive control (diagnostic, must be reported):** the same 100 trials with `mMotionQuality = Discrete` are expected to tunnel in ≥ 90 % of trials; if the control does not tunnel, the harness's tunnel detection is broken and the gate result is void (reported as harness FAIL, §6.1) — a test that cannot fail is not evidence.

**Headless.** Rig `FidelityCCD` (`--trials 100 --seed …`). In-process trial loop (no process restart per trial); budget 30 s.

---

### FD-12 — Constraints: bounded drift and motor convergence

**Common.** dt = 1/60 s, `collisionSteps = 2`, threads 1, run length **3000 steps** (50 s) per rig unless stated. Damping 0/0 unless stated; sleeping disabled (sleep would freeze drift measurement); masses/shapes per rig below; friction/restitution 0 and bodies spaced so no unintended contacts occur (guard: any unexpected contact ⇒ rig invalid, reported). **Transient exclusion:** gate metrics are max over steps 60…3000 (first 1 s excluded for solver settle); full-run max is always reported. Drift definitions use world-space constraint anchor points recomputed each sample from body COM + rotation (never from solver-internal lambdas).

| Rig | Setup (exact) | Load / excitation | Measured invariant | Ground truth |
|---|---|---|---|---|
| FD-12-DIST | Static anchor at `(0,3,0)`; dynamic sphere `r=0.1`, `m=2 kg` at angle 30° on radius `L=1.5 m`; hard `DistanceConstraint` min=max=1.5 m | Gravity; released from rest (pendulum swing) | `‖p_bob − p_anchor‖ − L` | 0 |
| FD-12-HINGE | Static anchor; dynamic box 1×0.2×0.5 m, `m=5 kg`, hinge axis = world **Y** through `(0,2,0)`, both anchor points coincident at build; hinge angle free | Gravity; released at hinge angle 10° | distance between the two hinge anchor points (world); angle between hinge axes; (motor sub-case below) | 0 m; 0° |
| FD-12-SLIDER | Static anchor; dynamic box 0.5 m cube `m=3 kg`; slider axis inclined 30° below horizontal (`d=(cos30°,−sin30°,0)`), limits `[−3, +3] m` | Gravity component along axis; released from rest at axis coordinate 0 | perpendicular distance from COM to the slider line through the anchor points; rotation drift from build orientation | 0 m; 0° |
| FD-12-CONE | Static anchor cone point at `(0,3,0)`; dynamic body (sphere `r=0.1`, `m=1 kg`) point-coincident, cone half-angle limit **20°** about the cone axis (world −Y) | Gravity; bob displaced to 35° from axis and released (falls into the cone boundary, swings on it) | cone-point coincidence distance; swing angle vs axis | ≤ 20° + tolerance |
| FD-12-SWINGTWIST | Static anchor; dynamic box 0.4 m cube `m=2 kg` attached at a corner point; swing limit cone 25°, twist limits ±30° about the body-up axis | Gravity; body initially rotated 40° swing / 45° twist beyond limits, released from rest | swing angle; twist angle (constraint-space, from body orientations) | within limits + tolerance |
| FD-12-SIXDOF | Static anchor; dynamic box 0.5 m cube `m=4 kg`; SixDOF translation limits X[−0.5,0.5], Y[−0.2,0.8], Z[−0.3,0.3] m, rotation limits ±20° each axis (constraint space at build) | Gravity; body spawned outside limits (X=+0.9 m, rotated 35° about the axis) and released — constraints must pull it back to the allowed box and hold it | per-axis constraint-space translation; per-axis rotation | inside limits + tolerance |
| FD-12-GEAR | Two flywheels: solid cylinders `R=0.4 m`, width 0.15 m, axis Z, `m=5 kg`, centres 0.8 m apart on X at `y=2`, each on its own `HingeConstraint` to a distinct static anchor (axis Z); `GearConstraint` between the flywheels (hinge axes = Z, both hinges registered via `SetConstraints` — the header-documented drift-correction hook). Ratio convention (v5.7.0 header): `Gear1Rotation(t) = −mRatio·Gear2Rotation(t)`, `SetRatio(n₁,n₂)` sets `mRatio = n₂/n₁`. For the required relation **ω₂ = −2·ω₁** set `SetRatio(2, 1)` (`mRatio = 0.5`) | Zero gravity (axes horizontal; isolates the gear relation from bearing loads); gear 1 initial `ω₁ = +2 rad/s`, gear 2 at rest | hinge point drift (each hinge, as FD-12-HINGE); gear relation residual `ε_θ = (θ₂−θ₂,ref) + 2·(θ₁−θ₁,ref)` (angles unwrapped from hinge rotations) | 0; 0 |
| FD-12-RACK | Pinion (constraint body 1): cylinder `R=0.25 m`, axis Z, `m=3 kg`, on `HingeConstraint` to static anchor at `(0,2,0)`, initial `ω = 1 rad/s`. Rack (constraint body 2): box 1×0.15×0.15 m, `m=2 kg`, on `SliderConstraint` along world X through the pinion tangent line. `RackAndPinionConstraint` with hinge/slider registered via `SetConstraints`. Ratio convention (v5.7.0 header): `PinionRotation(t) = mRatio · RackTranslation(t)`; effective pinion radius 0.25 m requires `mRatio = 1/0.25 = 4 rad/m` (set `mRatio` directly, or `SetRatio(1, π/2 m, 1)` which yields 4) | Zero gravity (slider horizontal); pinion released spinning | rack invariant `ε_x = (x_rack−x_ref) − s·0.25·(θ−θ_ref)` where the sign `s = ±1` follows from the configured hinge/slider axes and is recorded at the reference sample (magnitude relation is the gate); slider perpendicular drift | 0 m |
| FD-12-PULLEY | Jolt's `PulleyConstraint` has **no pulley body**: it connects the two constraint bodies to two fixed world points (`mFixedPoint1/2`), keeping `Length1 + mRatio·Length2` within `[mMinLength, mMaxLength]` where `Length_i = dist(BodyPoint_i, FixedPoint_i)` (v5.7.0 header). Rig: body A sphere `r=0.1`, `m=1 kg`, COM `(−0.3, 3, 0)`, body point = COM; body B sphere `r=0.1`, `m=3 kg`, COM `(+0.3, 3, 0)`, body point = COM; fixed points `(−0.3, 4, 0)` and `(+0.3, 4, 0)` (rope over an implied pulley at `y=4`); `mRatio = 1`, min = max = 2.0 m (initial lengths 1.0 + 1.0 m). No other constraints on A/B | Gravity; unequal masses released from rest (B descends, A rises; rope constraint couples them) | total rope length `D(t) = dist(A,F1) + dist(B,F2)` | `D(t) ≡ 2.0 m` |
| FD-12-CHAIN1 | 15 dynamic spheres `r=0.09 m`, `m=0.5 kg`, spacing 0.24 m along +X from static anchor at `(0,3,0)` (body i COM `(0.24·i, 3, 0)`, i=1…15); 15 hard `DistanceConstraint`s (anchor–1, i–i+1), min=max=0.24 m | Gravity; chain released horizontal from rest (whip/snap transient) | per-link `‖p_{i+1}−p_i‖ − 0.24` (p₀ = anchor), max over all links | 0 |
| FD-12-CHAIN2 | 15 box links 0.22×0.08×0.08 m, `m=0.5 kg`, hinged end-to-end (hinge axes world Z at shared edge points), horizontal from anchor | Gravity; released horizontal | per-hinge anchor-point distance; hinge axis angle drift | 0 m; 0° |

**Motor convergence sub-cases** (same 3000-step frame; metrics over the final 600 steps):

| Motor case | Configuration | Convergence criterion (proposed where the brief gives none — frozen at pilot, §7 Q6) |
|---|---|---|
| FD-12-M1 hinge velocity | FD-12-HINGE rig, hinge motor velocity mode, target `ω = +0.8 rad/s` about hinge axis, torque limit finite-and-logged (1e4 N·m) | mean ω over final 600 steps within 1 % of target; hinge invariants still within drift bounds |
| FD-12-M2 slider position | FD-12-SLIDER rig (axis horizontal variant to remove gravity bias, or inclined with gravity logged), slider position motor (`FrequencyAndDamping`, 2 Hz / 1.0 damping ratio from `MotorSettings`), target axis coordinate `+0.6 m` | axis coordinate within 1e-3 m of target over final 600 steps (max, not mean) |
| FD-12-M3 SixDOF translation | FD-12-SIXDOF rig, translation-X position motor target `+0.3 m` (inside limits), rotation motors off | X within 1e-3 m of target over final 600 steps |
| FD-12-M4 gear drive | FD-12-GEAR rig + velocity motor on gear 1 hinge, target `ω₁ = +0.5 rad/s` | mean `ω₂` over final 600 steps within 1 % of `−1.0 rad/s` |

**Tolerance / pass-fail (per brief).** PASS per rig iff, over steps 60…3000:

- translational invariant drift `< 1e-3 m` (max abs), and rotational invariant drift `< 0.5°` (max abs; angle between axes / constraint-space angle excess as defined per rig — for Cone/SwingTwist/SixDOF the *excess beyond the configured limit* is the rotational metric and must be `< 0.5°`, i.e. swing ≤ limit + 0.5°);
- motor cases additionally satisfy their table criteria;
- no unintended contact, no NaN (FD-13A), bodies remain in the rig's bounded region (sanity box per rig, logged).

The existing viewer `Constraints` scene (Distance + Hinge only) is a partial proxy for FD-12-DIST/HINGE smoke evidence; it does not substitute for any FD-12 rig (different lengths, no drift measurement, no motors).

**Headless.** Rigs `FidelityConstraint-<TYPE>` in one registry (§4.4). 13 rigs × 3000 steps of ≤16 bodies; budget 30 s. Field-name-level settings for Cone/SwingTwist/SixDOF/Gear/RackAndPinion/Pulley must be transcribed from the fetched v5.7.0 headers at implementation time (the physical rigs above are the spec; header transcription is recorded in the report's rig dump).

---

### FD-13 — Numerical poison / fuzz

**FD-13A — Finite-state invariant (applies to every FD run, gating everywhere).** Every step, for every body: COM position, rotation quaternion (finite, `|‖q‖−1| < 1e-3`), linear/angular velocity, AABB (finite, `min ≤ max` componentwise), and all harness telemetry aggregates are finite (`std::isfinite` on every component). Count of non-finite values must be **0** in every test; the counter is reported per test. This invariant is evaluated by the harness itself (§1.4 sampling), not left to assert builds.

**FD-13B — Degenerate triangles.** Mesh rigs built from intentionally degenerate `MeshShapeSettings` input (via `JPH::Array`/`VertexList`/`IndexedTriangleList` at the boundary, §1.2 rule 3):

1. zero-area triangles (three collinear vertices; two coincident vertices);
2. a quad whose diagonal vertices are duplicated (degenerate triangulation);
3. a heightfield with a zero-height-gradient flat patch adjacent to a cliff step (1 m discontinuity between neighbours).

Expected behaviour (either branch acceptable, crash/assert/UB never): shape creation returns invalid (`ShapeResult` invalid — harness must check and log) **or** creation succeeds and a dropped sphere (0.25 m, 1 kg, from 2 m) simulates 600 steps on/beside it with FD-13A clean and no penetration > 0.05 m. The branch taken per input is recorded; an invalid-result branch is a PASS for that input (graceful rejection), an abort is FAIL. This test does not assert that Jolt *must* accept degenerate geometry.

**FD-13C — dt spikes clamped by the fixed-step accumulator.** Via `pv_step`-equivalent calls on a free-falling sphere (FD-02a rig at production `dt`): nominal `pv_step(1/60)` ×120 (baseline, displacement recorded), then single calls with `dt ∈ {0.5 s, 10 s}`, a zero-`dt` call, and a negative-`dt` call (−0.1 s; harness must reject or treat as 0 — behaviour recorded). PASS iff: each spike call advances simulation by at most `max_sub_steps` (5) fixed steps — evidenced by COM displacement consistent with ≤ 5 steps of fall (≤ 0.012 m from rest at the spike point) and, once Phase-1 stats counters exist (§4.3: cumulative steps executed / sim-time), by counter delta ≤ 5; accumulator residue after a spike ≤ `5·dt_fixed`; state finite; and 120 subsequent nominal steps reproduce the baseline trajectory **bit-exactly** if the spike calls are interposed at a point where they executed 0 steps… (spikes that execute steps legitimately diverge from baseline — the bit-exact continuation check applies to the zero/negative-`dt` calls only, which must execute 0 steps). No spiral-of-death: a `dt = 10 s` call must return after ≤ 5 fixed steps (wall-clock of the call < 1 s, logged).

**FD-13D — ±10 km coordinates.** FD-09-style mini-rig (ground box top `y=0`, one 0.5 m cube dropped from 1 m, settle 600 steps) built identically at three origins: `(0,0,0)`, `(+10000, 0, −10000)`, `(−10000, 0, +10000)` — ground and body co-translated. PASS iff at each origin: FD-13A clean; cube settles on the ground (penetration < 0.005 m, `|v| < 1e-3 m/s` at end); and the **relative** settled state (COM minus origin, rotation) agrees across origins to `< 0.01 m` / `< 0.5°`. The 0.01 m bound is a *representation-floor* bound for this sub-test only (float32 spacing at 10⁴ m is ≈ 1e-3 m): it is not a relaxation of FD-02 (origin-centred). A `JPH_DOUBLE_PRECISION` build variant, if produced, must instead meet 1e-3 m here (recorded as diagnostic until such a build exists — §7 Q2). Determinism at fixed offset is FD-01's criterion applied at that offset (hash equality across repeats at the same origin).

**FD-13E — Corrupted StateRecorder blobs rejected.** Prerequisite: recorder implementation per `docs/state_recorder_format.md` (Phase 2). From one valid JVSR file (BoxStack, step 500) generate mutations covering every hard-rejection row of recorder-spec §5.1: file < 56 bytes; bad magic; `format_version ≠ 1`; `header_size < 56`; file < declared `header_size`; `jolt_version_id ≠ 50700`; `payload_length = 0`; `header+payload` beyond file size; `payload_length` overflow value (`2^64−1`); ABI hash mismatch (single bit); SHA-256 mismatch (single payload bit flip; single digest-byte flip). Plus a deterministic fuzz sweep: 1000 single-bit flips at `splitmix64`-chosen offsets over the whole file (seed fixed, logged).

PASS iff for **every** listed mutation: load returns failure (0) with non-empty `pv_last_error`, `RestoreState` is never reached (evidenced by state hash before == after the attempt, on a live scene), and the process continues stepping 60 steps finite afterwards. For the fuzz sweep: every flip in magic/header/payload/digest must likewise reject (SHA-256 covers the payload; every header field is validated — recorder spec §5); any accepted flip is a FAIL and is reported with offset/field. Trailing garbage appended after a valid payload is a recorded diagnostic (accept-or-reject is Open Question Q1, §7 — the recorder spec's bounds checks tolerate it; the gate does not bind it either way until Q1 is decided). All FD-13E runs also pass under ASan (Gate B): a corrupted blob must never become a memory error.

**FD-13F — 1000 spawns/despawns.** Ground-only world (FD-09 ground). (F1) Sequential: 1000× { create sphere `r=0.1 m`, `m=0.5 kg` at a deterministic grid position 3 m above ground; step 10; destroy }. (F2) Burst window: maintain ≤ 50 live bodies on a non-overlapping deterministic grid, stepping between spawns, until 1000 created and all destroyed. Grid positions from `splitmix64` seed (logged), spacing ≥ 0.3 m (no spawn-overlap explosions; overlapping spawns are FD-13B's cousin and excluded here by design). PASS iff: no crash/assert; FD-13A clean throughout (incl. peak live-body count); at the end live body count == baseline (ground only); **state hash of the ground-only final state equals the pre-loop ground-only hash** (the loop must leave no residue — same recorder hash definition as FD-01); and the ASan/LSan build reports zero leaks attributable to the loop (Gate B evidence).

**Headless.** Rig `FidelityPoison` with sub-case selector. FD-13E/F2 require Phase-2 recorder + spawn API access from the harness (§4.2).

---

## 4. Capability mapping and phasing

### 4.1 What exists today (verified against the tree)

| Capability | Status | Evidence |
|---|---|---|
| 6 scenes: `MixedPrimitives, BoxStack, CompoundHull, Constraints, MeshHeightfield, SoftBody` | exists | `SceneId`/`BuildScene` in `Scenes.h`/`Scenes.cpp`; `Constraints` scene implements Distance + Hinge only |
| Headless CLI `--headless --scene NAME\|idx --frames N --dump-png PATH --width/--height/--list-scenes` | exists | `src/main.cpp`; steps `pv_step(1/60)` + renders per frame; unknown flags rejected |
| Fixed-timestep accumulator (`fixed_dt=1/60`, `max_sub_steps=5`, clamped) + `collisionSteps=2` | exists | `src/PhysicsViewer.cpp` `pv_step` |
| Solver settings (§1.2) | exists (frozen set) | `initSystem` in `src/PhysicsViewer.cpp` |
| `JobSystemThreadPool` at `hardware_concurrency−1` | exists, **not configurable** | `initSystem`; no `--threads` flag |
| `PVStats` energy/momentum/sleep fields | present but **proxy-grade** (§1.7) | `compute_telemetry`: unit mass, zero angular momentum, `y>0` PE |
| Body snapshots ABI (id + position + quaternion only) | exists with enumeration caveat: `pv_get_body_snapshots` probes `BodyID(i)` by index, while the render path documents that zero-serial `BodyID(i)` does not match real bodies — enumeration must go through `GetBodies()` sorted (§4.2) | `src/PhysicsViewer.cpp` |
| `StateRecorder` save/load (`pv_state_*`) | **specified, not implemented** | `docs/state_recorder_format.md` §7 (proposal) |
| Velocity/AABB/sleep/mass query ABI; per-step trace; state hash; fidelity CLI flags | **do not exist** | no such symbols in `PhysicsViewer.h` |

### 4.2 Phase 0 — prerequisites (blockers, no FD gate credit)

1. **Telemetry correction** (§1.7): real mass/inertia (`MotionProperties` via locked bodies), rotational KE, angular momentum `Σ I_world·ω`, PE datum `−m·g_vec·p` for all `y` (incl. negative), sleep = inactive dynamic bodies (not "static"), island count from the island builder or removed from gate use. Acceptance: agreement with harness-computed §1.5 values per §1.7 tolerances on FD-02/FD-08 rigs.
2. **Snapshot enumeration fix**: `pv_get_body_snapshots` (or its replacement) enumerates via sorted `GetBodies()`; harness-facing body queries (velocity, angular velocity, AABB, active flag, mass) available to the fidelity harness (§4.3 choice).
3. **Configurable job system**: thread count parameter reaches `JobSystemThreadPool` construction (env/flag/API), `1` ⇒ single-threaded job system. FD-01c cannot run before this.
4. **Canonical state hash utility** (§FD-01 definition) shared by viewer and harness, plus the recorder implementation itself (recorder spec) for FD-01d/FD-13E.

### 4.3 Proposed CLI / ABI additions (spec only — names/signatures, no code here)

CLI *(proposed)* on `jolt_viewer`: `--fidelity <FD-ID[,…]|all|list>`, `--steps N`, `--dt SECONDS`, `--threads N`, `--seed U64`, `--trace PATH.csv`, `--report PATH.json`, `--state-out PATH.jvsr`, `--state-in PATH.jvsr`, `--save-at-step N`, `--no-render` (implied by `--fidelity` unless `--dump-png` also given). Defaults: `--dt` per-test (§3), `--threads 1`, `--seed` per-test. Validation failures exit 2.

ABI *(proposed, minimal)*: the four recorder functions of recorder-spec §7 (`pv_state_save`, `pv_state_load`, `pv_state_save_memory`, `pv_state_load_memory`); `PVStats` extended at the end with `uint64_t steps_executed_total; uint32_t last_call_steps; double sim_time_s;` (FD-13C direct evidence). Everything else (rig construction, sampling, hashing) lives in the fidelity harness, which §4.4 requires to share rig builders with the viewer rather than grow the public ABI.

### 4.4 New fidelity scenes / rigs still to build

Single source of truth requirement: each rig is one builder function `build_fidelity_rig(system, rig_id, params)` used both by the harness and (optionally) registered as a viewer scene; no geometry duplicated between harness and scene registry. Proposed rigs (all new — none exists today):

| Rig | Tests | Notes |
|---|---|---|
| `FidelityFreeFall`, `FidelityProjectile` | FD-02, FD-03 | parameterised (`--angle/--speed`) |
| `FidelityIncline` | FD-04 | `--incline-deg`, `--mu` |
| `FidelitySurfaceVelocity` | FD-05 | modes direct/conveyor/drum; listener class owned by rig |
| `FidelitySpringSHO` | FD-06 | soft DistanceConstraint (§FD-06) |
| `FidelityElasticCollision` | FD-07 | shape pair/masses/velocities parameterised |
| `FidelityPendulum`, `FidelityCradle` | FD-08 | |
| `FidelityTower20` | FD-09 | `--boxes`, `--box-kg` (FD-10 is its 2-box specialisation with ratio parameter) |
| `FidelityCCD` | FD-11 | wall type + offset-COM parameterised; splitmix64 trial generator inside rig |
| `FidelityConstraint-<TYPE>` × 9 + `FidelityChain` (distance/hinge) | FD-12 | Transcribes v5.7.0 settings fields; motor variants as parameters |
| `FidelityPoison` | FD-13B/C/D/F | FD-13E lives in the recorder loader tests |

Existing scenes used as-is: `BoxStack`/`MixedPrimitives` for FD-01; `Constraints` as non-gating smoke proxy only (§FD-12 note). `SoftBody`, `CompoundHull`, `MeshHeightfield` contribute only their Gate B/C render/sanitizer evidence — no FD test gates on them (Gate D's "soft body stays above floor" wording is covered by that existing evidence plus FD-13A finiteness; a dedicated soft-body energy rig is out of scope here, §7 Q8).

### 4.5 Phasing

| Phase | Contents | Tests unblocked |
|---|---|---|
| 0 | §4.2 prerequisites (telemetry, enumeration, threads config, hash utility) | none gated yet; FD-13A invariant active from here on |
| 1 | Fidelity harness skeleton (physics-only execution, `--report/--trace`, exit codes §5.4) + rigs for analytic tests | FD-02, FD-03, FD-06, FD-07, FD-08 |
| 2 | Recorder implementation (recorder spec) + `StateRecorder` hash in harness; incline/conveyor/drum/tower/heavy-light rigs; thread flag wired to job-system construction | FD-01 (all), FD-04, FD-05, FD-09, FD-10, FD-13C/E |
| 3 | CCD rig; remaining constraint rigs + motors + chains; poison rigs (degenerate, ±10 km, spawn/despawn) | FD-11, FD-12, FD-13B/D/F |

Gate D requires Phases 0–3 complete with every FD test PASS on the same evidence run (§5). Phasing never permits declaring Gate D on a subset.

---

## 5. Reporting format (aligned to `docs/verification_dossier_template.md`)

### 5.1 Dossier (human record — template fields verbatim, completion rules)

The Gate D evidence dossier is the template with every field completed as follows (blank fields, or `N/A` without a reason, are a reporting FAIL):

- **Ticket ID**: ticket/change implementing the fidelity harness + evidence-run ID.
- **Date**: ISO-8601 UTC date of the evidence run.
- **Feature summary**: "Gate D physics fidelity evidence run" + build type + rig/test list executed.
- **Files changed**: harness/rig files in the change under test (for a pure evidence re-run: "none — evidence only", with git revision).
- **Build evidence (commands + exit codes + warning counts)**: exact cmake/build commands for Debug/Release/ASan builds used, exit codes, warning counts (must be 0).
- **Sanitizer evidence**: ASan+UBSan (LSan on) runs of FD-01e and FD-13 (all sub-cases), command lines, exit codes, report counts (must be 0). Physics-only runs still link the ASan build's physics.
- **VVL evidence**: Vulkan validation counts for any render-including runs in the evidence set (FD-01 PNG diagnostic if rendered); for physics-only FD runs state explicitly "not applicable — no rendering in fidelity rigs (see Gate C dossier)".
- **Physics fidelity evidence (assertion results)**: the per-test table of §5.3 (measured vs expected vs tolerance vs PASS/FAIL), plus this spec's document identity (path + git blob hash) so tolerances are traceable to this revision.
- **Determinism evidence (hashes)**: FD-01 `H1000/H500/H500′/H500+500` per sub-case incl. thread sweep, ABI signature hash, `JPH_VERSION_ID`.
- **Soak evidence**: reference to the Gate E soak run; FD-08's 5000-step and FD-09's 3600-step runs are *inputs* to soak thinking, not substitutes for it.
- **Known deviations**: every FAIL, advisory alert (e.g. FD-08 energy-loss), pilot-confirmed tolerance (§7), and configuration deviation from §1.2 — verbatim, never summarised away. "None" only if literally true.
- **Verdict (PASS/FAIL per gate)**: Gate D verdict per §5.5, plus affected Gates A/B/C/E verdicts cross-referenced.
- **Sign-off**: run operator + reviewer identities/dates.

### 5.2 Machine-readable report (JSON, `--report`)

One JSON object per evidence run with, at minimum:

```json
{
  "spec": "docs/fidelity_suite.md",
  "ticket_id": "", "date_utc": "", "build_type": "Release",
  "compiler": "", "jolt_version_id": 50700, "abi_signature_hash": "0x........",
  "physics_settings": { "mNumVelocitySteps": 10, "mNumPositionSteps": 6,
                        "mPenetrationSlop": 0.002, "mSpeculativeContactDistance": 0.001,
                        "mBaumgarte": 0.2 },
  "tests": [
    { "id": "FD-02", "case": "a", "rig": "FidelityFreeFall",
      "dt_s": 0.0000166667, "steps": 300000, "threads": 1, "seed": null,
      "collision_steps": 1, "gravity": [0, -9.81, 0],
      "measured": { "y_final_m": 27.3754, "vy_final_m_s": -49.05 },
      "expected": { "y_final_m": 27.375, "vy_final_m_s": -49.05 },
      "error_abs": { "y_final_m": 0.0004 }, "error_rel": {},
      "tolerance": { "y_final_m": 0.001 }, "verdict": "PASS",
      "state_hash256": "…", "trace": "fd02a.csv", "nan_count": 0 }
  ],
  "overall_verdict": "PASS"
}
```

Numeric values are illustrative of shape only. Hashes are lowercase hex SHA-256. Every sub-case of §3 appears as its own entry (FD-04-H1…K3, FD-07-S1×ratios, FD-12 rigs, FD-13 sub-cases, …) with its own measured/expected/tolerance/verdict.

### 5.3 Per-test evidence table (inside dossier "Physics fidelity evidence")

One row per sub-case: `ID | Case | dt | steps | threads | seed | measured (key quantity) | expected | error | tolerance | verdict | hash/trace ref`. Analytically-derived quantities (accel fits FD-04, period/log-decrement FD-06, momentum/KE deltas FD-07, energy ratios FD-08, drift/jitter FD-09, penetration maxima FD-10, tunnel count FD-11, invariant maxima FD-12, counters FD-13) must appear with the fitted/aggregated values, not only PASS/FAIL.

### 5.4 Artifacts and exit codes

Per evidence run, retained side by side: `report.json`, dossier (§5.1), per-test traces (CSV: `step, t, body_id, pos_xyz, vel_xyz, angvel_xyz, active` — emitted only where a subsection names time-series measurement; FD-01 emits hashes + mismatch dumps), JVSR files for FD-01d/FD-13E, PNGs only for render diagnostics. Exit codes per §1.8. Trace/report paths recorded in the dossier; artifacts are evidence — deleting a failing trace invalidates the run.

### 5.5 Verdict rule

**Gate D = PASS iff** every FD-01…FD-13 test (every sub-case) reports PASS in one evidence run on the Release build, FD-01e + FD-13 also PASS on the ASan build, FD-13A count is 0 everywhere, and the dossier (§5.1) is complete. Any FAIL, BLOCKED (e.g. recorder unimplemented), missing artifact, or blank dossier field ⇒ Gate D FAIL. A PASS claim with altered tolerances/settings relative to this spec revision is a reporting failure, not a Gate D pass.

---

## 6. Failure handling

### 6.1 Permitted responses to a failure (exhaustive)

1. Report the failure verbatim (§5.1 known deviations) with measured/expected/error and artifacts retained.
2. Investigate root cause (solver settings actually applied, seeding, sampling phase, body-config leakage, thread-count plumbing, harness bugs) and re-run **unchanged**.
3. Fix the *implementation* (viewer, telemetry, harness bug) under a new ticket and re-run the whole evidence set.

Not permitted: widening any tolerance; dropping sub-cases/cases (e.g. FD-04-H3, FD-07 1:100, FD-12-CONE); converting absolute tolerances to relative ones; suppressing warnings/assertions; excluding samples beyond the stated transient windows; running gate cases at non-stated `dt`/threads/settings without recording them as the (non-gating) diagnostics they are; declaring Gate D on a subset (§4.5). Changing a tolerance in *this spec* is a spec revision requiring its own review — it never retroactively passes an evidence run.

### 6.2 Pilot runs

Each rig gets one pilot run before its first gate run to (a) freeze pilot-confirmed items (§7), (b) verify harness sampling/detection (e.g. FD-11 positive control, FD-05 manifold sign conventions, FD-12 header transcription), (c) confirm runtime budgets. Pilot results are labelled diagnostic in the report and never quoted as gate evidence.

---

## 7. Open questions / pilot decisions

- **Q1 (recorder trailing bytes).** Does a JVSR file with garbage after `header+payload_length` bytes hard-reject or load? Recorder-spec bounds checks tolerate it; FD-13E treats it as diagnostic until decided. Decide before FD-13E gate runs.
- **Q2 (10 km precision build).** FD-13D's 0.01 m bound assumes the default single-precision build. If a `JPH_DOUBLE_PRECISION` build becomes a release artefact, tighten FD-13D to 1e-3 m for that build (diagnostic until then).
- **Q3 (FD-05 behavioural tolerances).** Conveyor 1 %, direct-probe 1 %, and drum behavioural bounds in FD-05 are proposed values (the brief specified the test, not numbers). Pilot-confirm, then freeze in rig code; changes after freezing follow §6.1.
- **Q4 (FD-07 momentum floor).** The brief's absolute 1e-5 kg·m/s / kg·m²/s may sit at/below the float32 solver floor for the 1:100 case. Pilot must report the achieved floor. Per §6.1 the bound stands regardless; a pilot miss is escalated as a spec-vs-physics conflict for human decision, not silently re-toleranced by the implementer.
- **Q5 (FD-12 settings transcription).** Pulley/Gear/RackAndPinion semantics above were verified against the fetched v5.7.0 headers (`PulleyConstraint.h`: fixed world points, no pulley body; `GearConstraint.h`: `SetConstraints` drift hook, `mRatio = teeth2/teeth1` with `Gear1 = −mRatio·Gear2`; `RackAndPinionConstraint.h`: body1 = pinion, body2 = rack, `SetConstraints` hook). Remaining transcription debt: exact field names for Cone/SwingTwist/SixDOF limits and motor settings must be taken from those headers at implementation time and dumped in the report rig table; the physical rigs/limits in §FD-12 are the spec.
- **Q6 (FD-12 motor criteria).** M1–M4 convergence bounds are proposals (brief: "motor convergence", no numbers). Pilot-confirm and freeze (§6.1).
- **Q7 (reference hardware).** Runtime budgets (§2) need a named reference machine/CI runner to be enforceable. Until fixed, budgets are targets; FD-02's 300 000-step gate runs and FD-09 are the pacing items.
- **Q8 (soft-body fidelity rig).** Gate D's wording mentions soft bodies; this suite gates rigid-body fidelity plus FD-13A finiteness, leaving soft-body render/soak evidence to Gates B/C/E via the existing `SoftBody` scene. A soft-body energy/settling rig (cloth drape height, volume drift) is a possible FD-14 proposal — out of scope here, flagged so the omission is a decision, not an oversight.
- **Q9 (carried from recorder spec).** Body-config persistence across save/restore (recorder §6.4/§10.1), ABI hash function choice (FNV-1a proposed), `.jvsr` extension, and `pv_last_error` structured codes — all inherited open questions; FD-01d's validity depends only on the body-config decision (immutable-config rule in §FD-01 is the working assumption).

---

*End of specification. Implementation of any part of this suite is future work under separate tickets; this file changes no code, header, build file, script, or other document.*

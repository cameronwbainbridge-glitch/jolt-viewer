# Gate D Physics Fidelity Harness — Execution Design

**Status:** spec only — implements nothing, modifies no existing file.  
**Scope:** exclusively `/home/cam/jolt_viewer/docs/fidelity_harness.md`.  
**Companion spec (read first):** `docs/fidelity_suite.md` (§3 tests, §4 capability mapping/phasing, §5 reporting, §7 open questions; tests FD-01..FD-13 with setups/formulas/tolerances).  
**Target:** `jolt_viewer` built against Jolt Physics v5.7.0, C++20, Linux x86_64.

This document designs *how* FD-01..FD-13 can be EXECUTED as automated tests given the viewer's current capabilities. It chooses an execution vehicle per test group, defines the minimal internal API surface for custom rigs, fixes assertion mechanics, reporting, runner integration, phased slices, and risks. It writes no code.

---

## 0. Capabilities that exist today (verified against the tree)

| Capability | State | Relevance to FD execution |
|---|---|---|
| 6 built-in scenes (`SceneId`, `BuildScene` in `Scenes.h`/`Scenes.cpp`) | exists | FD-01 uses `BoxStack`/`MixedPrimitives` as-is; no other FD test can reuse a built-in scene (all have contacts/Jolt-default damping) |
| Headless CLI `--headless --scene --frames --dump-png --hash-state --save-state/--load-state --threads --step-offset` | exists (`src/main.cpp`) | FD-01a/b/c can run via `--hash-state` today; `--hash-state` hashes final state only (id,pos,rot,vel,active per body), no per-step dump |
| `pv_get_body_state` (`PVBodyState`: id,pos,rot,linvel,angvel,active) | exists | per-body state query available through the C ABI; `active = added && !IsActive` (static bodies report `active=0` — see §6.2) |
| `pv_get_stats` (`PVStats`: KE/PE/momenta with real mass, island_count proxy) | exists, proxy-grade (§1.7 of suite) | not fidelity-grade: unit-mass proxy in older computation paths, angular momentum zero, PE `y>0` guard, island_count = body count. No FD test may gate on `pv_get_stats` energy/momentum until Phase 0 telemetry correction lands; harness-computed values per §1.5 of the suite are the gate oracle |
| Fixed-step accumulator (`fixed_dt=1/60`, `max_sub_steps=5`, clamped), `collisionSteps=2` | exists (`pv_step`) | production dt path; FD-02 gate needs `--dt 1/60000` which the CLI does not accept today (fixed 1/60) |
| Job system `JobSystemThreadPool` at `hardware_concurrency−1` | exists, not configurable | FD-01c thread sweep needs `--threads N` plumbed to `JobSystemThreadPool` construction (Phase 0 prerequisite #3) |
| `pv_state_save/load[_memory]` (JVSR) | specified, NOT implemented | FD-01d and FD-13E are BLOCKED until the recorder lands (Phase 2) |
| `tests/abi_smoke.c` (C, C ABI only) | exists, stub-level per its README | C-only, links `libPhysicsViewer.a`, cannot create bodies or call Jolt C++ API |

**Critical constraint from `src/Scenes.cpp`:** scenes are built *internally* by `BuildScene`; the C ABI has **no body/shape creation API**. Any custom rig (drop sphere, incline, two-body collision, CCD wall) must either become a new built-in scene (option a) or be built by the test harness talking Jolt directly (option b).

---

## 1. Execution vehicle options and recommendation

### 1.1 Option (a) — New built-in fidelity SceneIds in `Scenes.cpp`, driven headless via the CLI + external assertions

Mechanism: add `SceneId` values (e.g. `FIDELITY_FREE_FALL`, …) and `BuildScene` branches; run `jolt_viewer --headless --scene FIDELITY_* --frames N --hash-state [--dump-png]`; an external script/comparator re-derives ground truth from the STATE_HASH output or a PNG and asserts.

**Gap to close:** the CLI cannot dump per-body positions/velocities per step. STATE_HASH covers only the final step (id,pos,rot,linvel,angvel,active hashed once). Evaluation of adding `--dump-bodies PATH`:

- *Proposed semantics:* CSV `step,t,body_id,pos_x,pos_y,pos_z,rot_x,rot_y,rot_z,rot_w,linvel_x,linvel_y,linvel_z,angvel_x,angvel_y,angvel_z,active`, emitted either per step (large) or final-step-only (small), produced from `pv_get_body_state`.
- *Trade-off:* cheap to add (one CLI flag + one `fwrite` loop over `pv_get_body_state`), reuses the frozen C ABI, single binary, ASan-compatible, fast build. *Cons:* still cannot create custom bodies (scenes are internal to `Scenes.cpp` — every custom rig needs a new `SceneId` branch and a `BuildScene` edit), cannot sample mid-run except via repeated `--load-state` restores (expensive and state-hash coupled), cannot access contact manifolds (penetration for FD-10/FD-11), cannot inject impulses mid-run except `pv_apply_impulse` (exists), telemetry remains proxy-grade until Phase 0.
- *Verdict:* sufficient for FD-01 (determinism, final-state hash only) and as a diagnostic render/PNG path. **Not sufficient as the primary vehicle for any other FD test**, because every other test needs custom body parameters (explicit mass override, damping 0/0, sleeping disabled, exact friction), per-step sampling, contact-manifold access, or harness-computed energy from real mass/inertia.

### 1.2 Option (b) — New C++ test executable `tests/fidelity_tests.cpp` linking `PhysicsViewer` + Jolt directly

Mechanism: a new test target links the `PhysicsViewer` static library (which PUBLIC-links `Jolt`) and calls Jolt's C++ API directly — test-only code may bypass the C ABI and call Jolt/Scenes internals (`BuildScene` is the C++ API in `Scenes.h`). The harness constructs its own `PhysicsSystem` (replicating `initSystem`: gravity, frozen `PhysicsSettings` §1.2 of the suite, job system, broad-phase/layer interface), builds rigs via a shared internal rig builder, steps with `system->Update(dt, collisionSteps, tempAlloc, jobSystem)`, samples per-body state through `BodyInterface` after each `Update`, computes energies/momenta per §1.5 of the suite, and writes `--report` JSON + `--trace` CSV.

**Pros:** full Jolt access (custom bodies with exact parameters, `LinearCast` motion quality, constraints of all 9 types, contact listeners for penetration, `OffsetCenterOfMassShapeSettings`, degenerate `MeshShapeSettings`); per-step sampling at the exact sample instant (§1.4 of the suite); harness-computed KE/PE/p/L from real mass/inertia (not the proxy telemetry); separate test target keeps Gate A strict flags out of the viewer build and lets the fidelity binary be built in Debug/Release/ASan independently; fast iteration (no renderer, no Vulkan init).
**Cons:** new test target build time (links Jolt); test code must stay in sync with `Scenes.cpp` rig builders — mitigated by the *single source of truth* rule (§4.4 of the suite): one builder function `build_fidelity_rig(system, rig_id, params)` used by both harness and (optionally) viewer scene registration; no geometry duplicated between harness and scene registry.
**Gate B note:** the test binary is a normal C++ target; ASan/UBSan runs are straightforward and required for FD-01e + FD-13.

### 1.3 Option (c) — Extend `tests/abi_smoke.c`

`abi_smoke.c` is C11, links only `libPhysicsViewer.a`, and speaks the frozen C ABI. It cannot create bodies (no creation API in the ABI), cannot call Jolt's C++ API (no constraints, no `LinearCast`, no contact listeners), cannot compute per-body energy from real mass (no mass query in the ABI), and its README already documents stub-level symbols. **Rejected as the primary vehicle for every FD test.** It remains the ABI regression smoke (existing gate) only.

### 1.4 Trade-off summary

| Criterion | (a) CLI + SceneIds | (b) tests/fidelity_tests.cpp (Jolt direct) | (c) abi_smoke.c |
|---|---|---|---|
| Custom body creation (mass override, damping, sleeping, motion quality) | ✗ (scenes internal) | ✓ | ✗ |
| Per-step sampling of pos/rot/vel/angvel | ✗ (STATE_HASH final only) | ✓ | ✗ |
| Contact manifold / penetration access | ✗ | ✓ | ✗ |
| Harness-computed energy/momentum (real mass) | ✗ (proxy telemetry) | ✓ | ✗ |
| Constraints of all 9 FD-12 types | ✗ | ✓ | ✗ |
| Reuses frozen C ABI (no header churn) | ✓ | ✗ (bypasses ABI, allowed for test-only code) | ✓ |
| Single binary, no new build target | ✓ | ✗ | ✓ |
| ASan/UBSan straightforward | ✓ | ✓ | ✓ |
| Build time impact | minimal | new test target links Jolt | none |

### 1.5 Recommended vehicle per test group

| Test group | Tests | Primary vehicle | Justification |
|---|---|---|---|
| Determinism | FD-01 (all subcases) | **(a) CLI** (`--hash-state`; `--save-state/--load-state` for FD-01d) | FD-01 gates on SHA-256 of final full state — exactly what `--hash-state` produces; existing `BoxStack`/`MixedPrimitives` scenes need no custom bodies; external sha256 compare is the recorder-spec hash definition. FD-01d blocked until recorder (Phase 2). FD-01e is just re-running (a) on Debug/Release/ASAN builds. |
| Analytical kinematics | FD-02, FD-03, FD-04, FD-06 | **(b) tests/fidelity_tests.cpp** | Need custom bodies (explicit mass override, damping 0/0, sleeping disabled, `Discrete`), per-step sampling, gate dt different from production (1/60000, 1/2400) — impossible via CLI today; ground truth must be harness-computed, never simulator-derived. |
| Conservation | FD-07, FD-08 | **(b)** | Need momentum/KE from real mass + inertia (§1.5 formulas); FD-08 needs hard `DistanceConstraint` and per-cycle apex energy; harness-computed, telemetry diagnostic only. |
| Stability / sleep | FD-09, FD-10 | **(b)** | Need per-body sleep state with static/excluded discrimination (`IsActive()` + `GetMotionType()`, not `active` alone — §6.2), contact-manifold penetration maxima, impulse wake (FD-09). |
| CCD | FD-11 | **(b)** | Need `mMotionQuality = LinearCast`, per-trial fresh `PhysicsSystem`, 100-trial in-process loop, splitmix64 trial generator, contact-pair event recording, Discrete positive control. |
| Constraints | FD-12 | **(b)** | Need all 9 constraint types + 15-link chains + motors; settings transcribed from v5.7.0 headers; drift measured from world-space anchor points recomputed each sample. |
| Fuzz / poison | FD-13 | **(b)** for A/B/C/D/F; **(b) recorder-loader test** for E | Degenerate meshes, dt spikes, ±10 km, spawn/despawn all need direct Jolt. FD-13E (corrupt JVSR rejection) needs the recorder (Phase 2) — blocked until then. |

No test group is assigned to (c) as primary; `abi_smoke.c` stays an ABI smoke gate only.

---

## 2. Body creation and internal API surface for custom rigs

### 2.1 Where bodies get created

For every custom setup (drop sphere FD-02, projectile+incline FD-03/FD-04, two-body collisions FD-07, conveyor/drum FD-05, SHO anchor+bob FD-06, pendulum/cradle FD-08, tower FD-09, heavy-light FD-10, CCD wall+projectile FD-11, constraint rigs FD-12, poison rigs FD-13): bodies are created **by the fidelity harness** (vehicle b), directly via Jolt's C++ API, into a harness-owned `PhysicsSystem` that replicates the viewer's `initSystem` minimal configuration:

- gravity `(0, -9.81, 0)` (or zero where §3 says),
- frozen `PhysicsSettings` from §1.2 of the suite (`mNumVelocitySteps = 10`, `mNumPositionSteps = 6`, `mPenetrationSlop = 0.002`, `mSpeculativeContactDistance = 0.001`, `mBaumgarte = 0.2`, all other fields v5.7.0 defaults),
- job system per `--threads` (`JobSystemSingleThreaded` for N=1, `JobSystemThreadPool` with N threads otherwise),
- broad-phase layer interface + object-vs-broadphase layer filter matching the viewer's two-layer setup (LAYER_NON_MOVING / LAYER_MOVING),
- a harness contact listener for penetration/contact-event measurement where needed (FD-09, FD-10, FD-11).

**Single source of truth (§4.4 of the suite):** rig geometry is built by one internal builder function shared between the harness and (optionally) viewer scene registration. No geometry is duplicated between `tests/` and `src/Scenes.cpp`.

### 2.2 Minimal new internal API (names and signatures only — no implementation here)

Additions live in `include/PhysicsViewer/Scenes.h` (declarations) and `src/Scenes.cpp` (implementations). The `pv_*` C ABI is **not** extended for body creation; the only ABI additions program-wide are the four recorder functions already specified in `docs/state_recorder_format.md` §7 (`pv_state_save/load[_memory]`), needed for FD-01d/FD-13E and blocked until Phase 2.

```cpp
// include/PhysicsViewer/Scenes.h  (additions only)

enum class FidelityRigId : uint32_t {
    FREE_FALL, PROJECTILE, INCLINE, SURFACE_VELOCITY, SPRING_SHO,
    ELASTIC_COLLISION, PENDULUM, CRADLE, TOWER20, HEAVY_LIGHT, CCD,
    CONSTRAINT_DIST, CONSTRAINT_HINGE, CONSTRAINT_SLIDER, CONSTRAINT_CONE,
    CONSTRAINT_SWINGTWIST, CONSTRAINT_SIXDOF, CONSTRAINT_GEAR,
    CONSTRAINT_RACK, CONSTRAINT_PULLEY, CHAIN_DIST, CHAIN_HINGE,
    POISON_DEGENERATE_MESH, POISON_DT_SPIKE, POISON_10KM, POISON_SPAWN,
    COUNT
};

// Parameter POD for a rig (harness-owned fields: dt, steps, threads, seed,
// per-rig overrides such as mass, mu, angle, speed). Layout frozen at impl time.
struct FidelityRigParams {
    // ... dt_s, steps, threads, seed, gravity[3], rig-specific scalars ...
};

// Builds one fidelity rig directly into a caller-owned PhysicsSystem.
// The harness constructs the system itself (gravity, PhysicsSettings, job system,
// layers) replicating initSystem(); this function only populates bodies/constraints.
// Returns false on invalid rig params (never aborts).
bool BuildFidelityRig(FidelityRigId rig, JPH::PhysicsSystem& system,
                      const FidelityRigParams& params);

// Human-readable name (for --list-rigs and report rig field).
const char* FidelityRigName(FidelityRigId rig);
uint32_t FidelityRigCount();
```

**File ownership:**

| File | Owns | Changes for this design |
|---|---|---|
| `include/PhysicsViewer/Scenes.h` | `Scenes.h`/`Scenes.cpp` owner | declares `FidelityRigId`, `FidelityRigParams`, `BuildFidelityRig`, `FidelityRigName/Count` (additive only) |
| `src/Scenes.cpp` | `Scenes.cpp` owner | implements all rig builders as shared single source of truth |
| `tests/fidelity_tests.cpp` | NEW — fidelity harness owner | test main, rig invocation, per-step sampling, assertions, JSON report, exit codes |
| `tests/fidelity_rig.cpp/.h` (optional) | harness owner | rig parameter parsing + runner loop if split from `fidelity_tests.cpp` |
| `CMakeLists.txt` | build owner | adds `fidelity_tests` target linking `PhysicsViewer` (+ Jolt directly) |
| `scripts/verify_all.sh` | scripts owner | gains a `fidelity` step (§4.4) |

**Not changed (unless justified later):** `include/PhysicsViewer/PhysicsViewer.h` (no new `pv_*` creation/dump functions), `src/main.cpp` (no fidelity CLI flags needed under vehicle b; FD-01 uses existing `--hash-state`/`--save-state`/`--load-state`).

---

## 3. Assertion mechanics

### 3.1 Where ground-truth math lives

- **Gate oracle: C++ test code** (`tests/fidelity_tests.cpp`). Every analytical expectation (free-fall `y(t)`, projectile range/apex, incline acceleration, SHO period/log decrement, elastic-collision momentum/KE, energy ratios, drift bounds, penetration bounds, tunnel counts) is hard-coded in the test binary from `docs/fidelity_suite.md` §3 formulas, *never* derived from the simulator under test, and *never* read from a golden file produced by a previous run.
- **Cross-check only (diagnostic, never the gate):** a Python checker script (like `scripts/png_check.py`) may validate `report.json` schema, recompute expected tables from the published formulas as an independent implementation, and compare against the report. A Python-side disagreement flags a harness bug; it never overrides the C++ verdict.
- **State hash for FD-01:** computed by the CLI (`computeStateHash` in `src/main.cpp`) over recorder payload bytes per `docs/state_recorder_format.md` §3.3; the external harness compares hex strings byte-exactly. This is the one case where the "ground truth" is a hash equality rather than a numeric formula.

### 3.2 Tolerance handling

- Tolerances are binding exactly as written in `docs/fidelity_suite.md` §3. **Never loosen**, never convert absolute → relative, never drop sub-cases (§6.1 of the suite).
- Pilot-confirmed tolerances (FD-05 behavioural bounds Q3, FD-12 motor bounds Q6) are proposed values: one pilot run freezes them in rig code; after freezing they are treated as spec tolerances; changes follow §6.1 (investigation only, human decision).
- FD-04-H3 (7% margin to friction limit), FD-07 1:100 (1e-5 at float32 solver floor, Q4), FD-12-CONE: explicit no-relaxation cases; a miss is a reported FAIL with measured floor, not a retune.
- Both `err_abs` and `err_rel` (§1.5 of the suite) are reported per measurement; the pass criterion names which binds.
- Build-type pinning: a result is tagged with `build_type`; hashes/numerics are **never** compared across build types (Debug vs Release divergence observed for FD-01: `ee361705…` vs `7250f0c6…`). FD-01e records equality within each build only.

### 3.3 NaN/Inf guards (FD-13A) — placement

- FD-13A is a *run-wide invariant*, not a separate test: after every `Update`, for every body, the harness checks `std::isfinite` on every component of COM position, rotation quaternion (`|‖q‖ − 1| < 1e-3`), linear/angular velocity, AABB (`min ≤ max` componentwise), and all harness telemetry aggregates. The non-finite count must be **0** in every test; reported per test as `nan_count`.
- Placement: inside the harness sampling loop (vehicle b), immediately after sampling and before any assertion uses the values — so a poison input aborts the trial with a harness FAIL rather than propagating NaN into a comparison.
- Debug-build Jolt asserts (lock asserts, etc.) are accidental oracles: they may abort in Debug where Release proceeds. Gate evidence runs on Release; Debug/ASan runs are sanitizer evidence only (FD-01e, FD-13) and never used to relax tolerances.

---

## 4. Reporting and runner integration

### 4.1 Machine-readable report JSON (`--report`)

One JSON object per evidence run, field-aligned with `docs/verification_dossier_template.md` and `docs/fidelity_suite.md` §5.2:

```json
{
  "spec": "docs/fidelity_suite.md",
  "spec_rev": "<git blob hash of fidelity_suite.md>",
  "ticket_id": "", "date_utc": "",
  "build_type": "Release", "compiler": "",
  "jolt_version_id": 50700, "abi_signature_hash": "0x........",
  "physics_settings": { "mNumVelocitySteps": 10, "mNumPositionSteps": 6,
                        "mPenetrationSlop": 0.002, "mSpeculativeContactDistance": 0.001,
                        "mBaumgarte": 0.2 },
  "thread_count": 1, "collision_steps": 2,
  "tests": [
    { "id": "FD-02", "case": "a", "rig": "FREE_FALL",
      "dt_s": 0.0000166667, "steps": 300000, "threads": 1, "seed": null,
      "collision_steps": 1, "gravity": [0, -9.81, 0],
      "measured": { "y_final_m": 27.3754, "vy_final_m_s": -49.05,
                    "lateral_drift_m": 0.0 },
      "expected": { "y_final_m": 27.375, "vy_final_m_s": -49.05 },
      "error_abs": { "y_final_m": 4e-4 }, "error_rel": {},
      "tolerance": { "y_final_m": 0.001, "vy_final_m_s": 0.001 },
      "verdict": "PASS", "nan_count": 0,
      "state_hash256": null, "trace": "fd02a.csv" }
  ],
  "overall_verdict": "PASS"
}
```

Every sub-case of §3 appears as its own entry (FD-04-H1…K3, FD-07-S1 × ratios × variants, FD-12 rigs, FD-13 sub-cases, …) with measured/expected/error/tolerance/verdict. Analytically-derived quantities (accel fits FD-04, period/log-decrement FD-06, momentum/KE deltas FD-07, energy ratios FD-08, drift/jitter FD-09, penetration maxima FD-10, tunnel count FD-11, invariant maxima FD-12, counters FD-13) appear with fitted/aggregated values, not only PASS/FAIL (§5.3 of the suite).

### 4.2 Text evidence table and dossier

Per evidence run, retained side by side: `report.json`, the human dossier (§5.1 of the suite — template fields verbatim, no blank fields), per-test traces (CSV `step,t,body_id,pos_xyz,vel_xyz,angvel_xyz,active`, emitted only where a subsection names time-series measurement), JVSR files for FD-01d/FD-13E, PNGs only for render diagnostics. Artifacts are evidence; deleting a failing trace invalidates the run.

Verdict rule (§5.5 of the suite): Gate D = PASS iff every FD-01…FD-13 sub-case PASSes in one evidence run on Release, FD-01e + FD-13 also PASS on ASan, FD-13A count is 0 everywhere, and the dossier is complete. Any FAIL, BLOCKED (e.g. recorder unimplemented → FD-01d/FD-13E), missing artifact, or blank dossier field ⇒ Gate D FAIL.

### 4.3 Exit-code conventions (§1.8 of the suite)

| Code | Meaning |
|---|---|
| 0 | All selected tests PASS |
| 1 | A fidelity assertion FAILED (a FAIL must never exit 0) |
| 2 | Harness/config error (bad flag, missing file) |
| 3 | Crash / timeout / sanitizer abort |

### 4.4 `scripts/verify_all.sh` — new `fidelity` step

Add `step_fidelity()` following the existing `run_step` pattern (preserves `--only`, `SKIP_BUILD`, `RESULTS`, `OVERALL` semantics; existing steps untouched):

- Build Release (or reuse `$ROOT/build-release`) with Gate A strict flags (0 warnings required — a warning is a step FAIL).
- Run `fidelity_tests` for the slice under development (or the full suite when the slice set is complete) with `--report /tmp/opencode/fidelity_report.json --trace ...` per slice.
- Assert exit code 0 (exit 1 ⇒ step FAIL); run a small Python schema/consistency checker on `report.json` (keys per §4.1, `overall_verdict == "PASS"`, `nan_count == 0` everywhere).
- Record `RESULTS["fidelity"] = PASS/FAIL/SKIPPED`.
- Placement: after `determinism`, before `asan_build`, so it does not disturb the existing gate order. Sanitizer evidence for FD-01e/FD-13 rides on the `asan_run` step (or a new `asan` sub-step) against the ASan build.

### 4.5 Runtime budgets per test (physics-only, Release, reference workstation — Q7 pending)

From §2 of the suite; exceeding a budget is a harness FAIL, never a reason to reduce steps or widen a tolerance.

| ID | Steps @ production dt (diagnostic) | Gate dt / steps | Budget |
|---|---|---|---|
| FD-01 | 14 × 1000 | 1/60, 1000 steps × 14 runs | 30 s |
| FD-02 | 300 (1/60) + 3000 (1/600) diagnostics | 1/60000, 300 000 steps × 2 subcases | 60 s |
| FD-03 | 1/60 diagnostic | 1/2400, ≈ 30 000 steps | 10 s |
| FD-04 | 6 × 300 | 1/60, 6 × 300 | 10 s |
| FD-05 | ≈ 1 000 + direct probes (no stepping) | per rig | 10 s |
| FD-06 | 3 × 1200 | 1/60 | 10 s |
| FD-07 | 8 × ≤ 300 | 1/60, collisionSteps 2 | 10 s |
| FD-08 | 2 × 5000 | 1/60 | 15 s |
| FD-09 | 3600 + 60 | 1/60 | 30 s |
| FD-10 | 2 × 1800 | 1/60 | 15 s |
| FD-11 | 100 × 30 | per trial | 30 s |
| FD-12 | 13 × 3000 | 1/60 | 30 s |
| FD-13 | ≈ 40 000 + 1000 load attempts | per sub-case | 30 s |

Total target: ≤ 300 s physics-only (plus separate Gate A/B/C evidence). FD-02's gate uses reduced dt (1/60000); the production-dt diagnostic is *also* run and reported against the discrete integrator ground truth (§1.6 of the suite).

---

## 5. Phased implementation slices (F1–F7)

Slices are ordered and atomic; each is Gate-A/B/C verifiable (A = strict-flag build with 0 warnings, B = ASan run clean of the slice's tests, C = graphics not used by fidelity rigs — physics-only; FD-01's PNG diagnostic rides the existing CLI render path). No slice is considered done until its verification commands pass.

### Slice F1 — Harness skeleton + FD-02 free fall (pilot proving vehicle b)

**Goal:** Standalone `fidelity_tests` target builds under Gate A strict flags in Debug/Release/ASan; FD-02a/b gate run (dt 1/60000, 300 000 steps, 1 thread) PASSes; production-dt diagnostics (1/60 → 300 steps, 1/600 → 3000 steps vs discrete formula) PASS; `report.json` conforms to §4.1; exit codes 0/1/2/3 honored; nan_count = 0.

**Files touched / owned:**
- NEW `tests/fidelity_tests.cpp` — harness core (test main, rig invocation, per-step sampling loop, assertions, JSON report writer, trace writer, exit codes) — harness owner.
- NEW `include/PhysicsViewer/FidelityRig.h` — rig builder declarations (`BuildFidelityRig`, `FidelityRigId/Params`) — shared with `src/Scenes.cpp` (single source of truth).
- NEW `src/FidelityRig.cpp` — `FREE_FALL` rig implementation (direct Jolt: one sphere, no ground, explicit parameters per FD-02) — `Scenes.cpp` owner.
- MODIFY `CMakeLists.txt` — add `fidelity_tests` target linking `PhysicsViewer` and Jolt — build owner.

**Verification commands:**
```
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release && cmake --build build -j$(nproc)   # 0 warnings, -Werror clean
./build/fidelity_tests --rig FD-02a --dt 1/60000 --steps 300000 --threads 1 \
    --report /tmp/opencode/fd02a.json --trace /tmp/opencode/fd02a.csv   # expect exit 0, PASS
./build/fidelity_tests --rig FD-02b --dt 1/60000 --steps 300000 --threads 1 ...   # expect PASS
# production-dt diagnostics (non-gating bound, reported):
./build/fidelity_tests --rig FD-02a --dt 1/60 --steps 300 ...   # discrete formula, err < 1e-3 m
./build/fidelity_tests --rig FD-02a --dt 1/600 --steps 3000 ... # discrete formula, err < 1e-3 m
# Gate A + B evidence: same commands under Debug and ASan builds (ASan clean)
```

**Expected PASS criteria (FD-02):** `|y(5s) − 27.375| < 1e-3 m` and `|v_y(5s) − (−49.05)| < 1e-3 m/s` and `|x−x0|, |z−z0| < 1e-9 m`, both subcases; discrete-model diagnostics < 1e-3 m at 1/60 and 1/600.

**Dependencies:** none on Phase 0 telemetry (§1.7 of the suite: FD-02 gates on harness-computed position, not `pv_get_stats`). Entry: tree builds. Exit: skeleton reusable by F2; FD-02 PASS on Release.

### Slice F2 — FD-03 / FD-04 / FD-06 kinematics

**Goal:** Add `PROJECTILE`, `INCLINE`, `SPRING_SHO` rigs + assertions; all sub-cases PASS at their gate dt.

**Files:** `tests/fidelity_tests.cpp` (projectile/incline/SHO rigs, range/apex interpolation, accel least-squares fit, period/log-decrement measurement); `include/PhysicsViewer/FidelityRig.h` + `src/FidelityRig.cpp` (rig params + builders).

**Verification:** build Release; run FD-03 × 5 angles (|range err| < 0.2%, |apex err| < 0.2%, |z| < 1e-9), FD-04 × 6 cases (hold displacement < 1e-4 m; fitted accel within 1%), FD-06 × 3 cases (period/log-decrement < 1.5%). `report.json` entries per sub-case.

**Dependencies:** F1.

### Slice F3 — FD-07 / FD-08 conservation + energy

**Goal:** Add `ELASTIC_COLLISION`, `PENDULUM`, `CRADLE` rigs; KE/PE/p/L computed per §1.5 of the suite from real mass/inertia; all sub-cases PASS.

**Files:** `tests/fidelity_tests.cpp` (collision pairs at mass ratios 1:1/1:10/1:100, hard `DistanceConstraint` pendulum and cradle, per-cycle apex energy).

**Verification:** FD-07 (|Δp|, |ΔL| < 1e-5 per component; KE drift < 0.5%; COM uniformity < 1e-4 m); FD-08 (E_final/E0 ≤ 1.001 both rigs; per-cycle apex ≤ 1.001; energy-loss advisory recorded, non-failing). `pv_get_stats` telemetry compared diagnostically only (§1.7 of the suite), never gating.

**Dependencies:** F1.

### Slice F4 — FD-09 / FD-10 stability and sleep

**Goal:** Add `TOWER20`, `HEAVY_LIGHT` rigs; sleep/wake and penetration assertions PASS.

**Files:** `tests/fidelity_tests.cpp` (20 × 100 kg stack, contact-listener penetration maxima, impulse wake via `AddImpulse` at COM).

**Verification:** FD-09 (top-box drift < 0.02 m, jitter < 1e-3 m, all 20 asleep ≤ step 3600, wake ≤ 1 step, bounded after impulse); FD-10 (penetration < 0.02 m both configs). Sleep computed via `IsActive()` + `GetMotionType() == Dynamic` — never `island_count`, never `active` alone (§6.2).

**Dependencies:** F1. Risk: sleep-state conflation (§6.2).

### Slice F5 — FD-11 CCD anti-tunnelling

**Goal:** Add `CCD` rig; 0 tunnels in 100 trials; Discrete positive control ≥ 90% tunnels else harness FAIL (void gate).

**Files:** `tests/fidelity_tests.cpp` (CCD rig: splitmix64 trial generator seeded `0xFD11D`, 3 wall types box/mesh/plane, offset-COM variant every third trial, contact-pair event recording, tunnel criterion COM x > face + r).

**Verification:** 100 trials → 0 tunnels; positive control reported; bit-exact determinism of trial sequence across runs.

**Dependencies:** F1.

### Slice F6 — FD-12 constraints + motors

**Goal:** Add 9 constraint rigs + 2 chains + 4 motor sub-cases; settings transcribed from v5.7.0 headers and dumped in report rig table (Q5); motor bounds frozen after pilot (Q6).

**Files:** `tests/fidelity_tests.cpp` (all constraint types, chains, motors; drift from world-space anchor points recomputed per sample).

**Verification:** per rig (translational drift < 1e-3 m max, rotational drift < 0.5° max; cone/swingtwist/sixdof excess beyond limit < 0.5°); motor cases meet pilot-frozen criteria; no unintended contact; no NaN.

**Dependencies:** F1, F2 (DistanceConstraint pattern from FD-06).

### Slice F7 — FD-13 fuzz / poison incl. corrupt JVSR

**Goal:** Add poison rigs; FD-13A clean everywhere; FD-13E blocked until recorder (Phase 2) — recorded as BLOCKED, not PASS/SKIP.

**Files:** `tests/fidelity_tests.cpp` (degenerate meshes, dt spikes, ±10 km origins, spawn/despawn hash-residue check); recorder-loader test for FD-13E lives in the same or a companion test target, owned by harness owner, implemented in Phase 2.

**Verification:** FD-13B (invalid `ShapeResult` accepted as graceful rejection, or 600-step clean sim — branch logged); FD-13C (spike calls ≤ max_sub_steps 5 steps, bit-exact continuation for zero/negative dt); FD-13D (origin invariance < 0.01 m / 0.5°); FD-13E (100% of mutations rejected pre-restore — BLOCKED until `pv_state_*` implemented); FD-13F (final hash == pre-loop hash, LSan clean).

**Dependencies:** F1; FD-13E depends on Phase 2 recorder (`docs/state_recorder_format.md` §7).

**Slice ordering:** F1 → F2 → F3 → F4 → F5 → F6 → F7. Each slice's verification commands must pass before the next starts; F7-E remains BLOCKED until Phase 2.

---

## 6. Risks and open questions

### 6.1 `island_count` is a body-count proxy — tests that must NOT rely on it

`PVStats.island_count` is set equal to the dynamic body count (`compute_telemetry` in `src/PhysicsViewer.cpp`), not a real island count. **No FD test (FD-01…FD-13) may gate on `island_count`.** It is reported as diagnostic only. FD-09 sleep counting must use per-body `IsActive()` combined with `GetMotionType() == Dynamic` (vehicle b), so the static ground is excluded from the "all 20 asleep" decision.

### 6.2 Sleep-state visibility: `active` conflates static with sleeping

`PVBodyState.active` = `added && !IsActive()`; static bodies report `active = 0`, indistinguishable from a sleeping dynamic body through the C ABI. FD-09's "all 20 boxes asleep" assertion therefore **must not** be driven via `pv_get_body_state.active` alone; vehicle (b) uses Jolt's `IsActive()` plus motion type per body. If a future ABI-driven path is used, static bodies must be excluded by known BodyID / motion type. The wake-on-impulse step (FD-09 #5) uses `pv_apply_impulse` (exists in ABI) then re-checks activity.

### 6.3 Debug vs Release hash divergence — pin build type per run

Observed for FD-01: Debug hash `ee361705…` vs Release `7250f0c6…`. The harness records `build_type` in every report entry and **never compares hashes or numerics across build types**. FD-01e records equality within each build type only; cross-build inequality is expected and is not a FAIL. The report's `abi_signature_hash` + `JPH_VERSION_ID` are recorded per run (suite §1.2).

### 6.4 Debug Jolt asserts as accidental test oracles

Debug builds contain Jolt lock/sanity asserts (e.g. nested `BodyLockRead` assert) that can abort where Release proceeds. Gate evidence runs on Release; Debug/ASan runs are used only for FD-01e + FD-13 sanitizer evidence. An abort in Debug is not Release evidence and never justifies tolerance changes.

### 6.5 Inherited open questions (from fidelity_suite.md §7 and state_recorder_format.md)

- Q1: JVSR trailing bytes after `header+payload_length` — reject or accept? FD-13E treats it diagnostic until decided.
- Q2: `JPH_DOUBLE_PRECISION` build — FD-13D tightens to 1e-3 m for that build (diagnostic until such a build exists).
- Q3: FD-05 behavioural tolerances (conveyor 1%, direct probe 1%, drum bounds) — pilot-confirm, then freeze in rig code.
- Q4: FD-07 momentum floor 1e-5 kg·m/s at float32 solver floor for 1:100 — pilot reports achieved floor; bound stands regardless (§6.1 of suite).
- Q5: exact Cone/SwingTwist/SixDOF field names transcribed from v5.7.0 headers at impl time, dumped in report rig table.
- Q6: FD-12 motor convergence bounds (M1–M4) — pilot-confirm and freeze.
- Q7: reference hardware/CI runner to make runtime budgets enforceable; until then budgets are targets; FD-02's 300 000-step gate and FD-09 are pacing items.
- Q8: soft-body fidelity rig out of scope (Gate D wording covered by existing `SoftBody` evidence + FD-13A; possible FD-14).
- Q9: recorder open questions (body-config persistence across save/restore, ABI hash function, `.jvsr` extension, `pv_last_error` codes) — FD-01d assumes immutable body config.

---

## Appendix A — Per-test vehicle / tolerance / runner matrix (FD-01..FD-13)

| ID | Primary vehicle | Bodies created by | Assertion oracle | Binding tolerance | NaN guard | dt / steps (gate) | dt / steps (production diagnostic) | Budget | Gate builds | Blocked until |
|---|---|---|---|---|---|---|---|---|---|---|
| FD-01 | (a) CLI `--hash-state` / `--save-state`/`--load-state` | Existing scenes `BoxStack`/`MixedPrimitives` (`Scenes.cpp`) | External sha256 compare of STATE_HASH | Exact SHA-256 equality | n/a (hash) | 1/60, 14 × 1000 steps | n/a | 30 s | Release; Debug/Release/ASAN (FD-01e) | FD-01d: recorder (Phase 2) |
| FD-02 | (b) `fidelity_tests.cpp` | Harness, direct Jolt (1 sphere, no ground) | C++ test code | \|y err\| < 1e-3 m; \|v err\| < 1e-3 m/s; lateral < 1e-9 m | FD-13A every step | 1/60000, 300 000 × 2 | 1/60 → 300; 1/600 → 3000 (discrete formula < 1e-3 m) | 60 s | Release | — |
| FD-03 | (b) | Harness, direct Jolt (sphere + static ground) | C++ test code | range & apex rel err < 0.2% each; \|z\| < 1e-9 m | FD-13A | 1/2400, ≈ 30 000 | 1/60 vs discrete (0.2% vs discrete values) | 10 s | Release | — |
| FD-04 | (b) | Harness, direct Jolt (ramp + cube) | C++ test code | hold displacement < 1e-4 m; fitted accel within 1% | FD-13A | 1/60, 6 × 300 | n/a | 10 s | Release | — |
| FD-05 | (b) | Harness, direct Jolt + harness ContactListener | C++ test code | direct ≤ 1% of U; conveyor 1%; drum pilot-confirmed (Q3) | FD-13A | per rig ≈ 1 000 | n/a | 10 s | Release | — |
| FD-06 | (b) | Harness, direct Jolt (soft DistanceConstraint) | C++ test code | period & log-decrement rel err < 1.5% | FD-13A | 1/60, 3 × 1200 | n/a | 10 s | Release | — |
| FD-07 | (b) | Harness, direct Jolt (pairs, mass ratios 1:1/1:10/1:100) | C++ test code (harness-computed §1.5) | \|Δp\|, \|ΔL\| < 1e-5 per component; KE drift < 0.5% | FD-13A | 1/60, 8 × ≤ 300 | n/a | 10 s | Release | — |
| FD-08 | (b) | Harness, direct Jolt (hard DistanceConstraint) | C++ test code (harness-computed §1.5) | E_final/E0 ≤ 1.001; per-cycle apex ≤ 1.001 | FD-13A | 1/60, 2 × 5000 | n/a | 15 s | Release | — |
| FD-09 | (b) | Harness, direct Jolt (20 × 100 kg stack) | C++ test code (IsActive + motion type, not island_count) | drift < 0.02 m; jitter < 1e-3 m; asleep ≤ 3600; wake ≤ 1 step | FD-13A | 1/60, 3600 + 60 | n/a | 30 s | Release | — |
| FD-10 | (b) | Harness, direct Jolt (2-box 50:1) | C++ test code | max penetration < 0.02 m | FD-13A | 1/60, 2 × 1800 | n/a | 15 s | Release | — |
| FD-11 | (b) | Harness, direct Jolt (LinearCast sphere vs box/mesh/plane) | C++ test code | 0 tunnels / 100; Discrete control ≥ 90% tunnels else void | FD-13A | 100 × 30 | n/a | 30 s | Release | — |
| FD-12 | (b) | Harness, direct Jolt (9 rigs + chains + motors) | C++ test code | drift < 1e-3 m / < 0.5°; motor criteria pilot-frozen (Q6) | FD-13A | 1/60, 13 × 3000 | n/a | 30 s | Release | — |
| FD-13 | (b) (A/B/C/D/F); (b) recorder-loader (E) | Harness, direct Jolt | C++ test code | 0 non-finite; 100% corruptions rejected; spike ≤ 5 steps; residue hash == 0 | FD-13A is the guard | per sub-case ≈ 40 000 + 1000 loads | n/a | 30 s | Release + ASan | FD-13E: recorder (Phase 2) |

*Run-wide:* FD-13A (non-finite count 0) gates every test; telemetry `pv_get_stats` values are diagnostic only until Phase 0 correction (§1.7 of the suite); no tolerance may be weakened (§6.1 of the suite).

---

**End of design.** No code is written or modified by this document; implementation proceeds through slices F1–F7 under separate tickets.
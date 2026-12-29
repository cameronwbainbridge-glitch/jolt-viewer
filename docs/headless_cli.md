# Headless CLI and Transport Controls — Implementation Spec

**Scope:** `docs/headless_cli.md` only. This is a design/implementation specification; it introduces no source changes.
**Status:** proposed (not yet implemented).
**Target:** `jolt_viewer` (C++20, Linux x86_64, Jolt Physics v5.7.0).

## House rules (non-negotiable)

1. **SI units everywhere** — positions, velocities, impulses, time (seconds) all use SI units. No unit conversions at the CLI/ABI boundary.
2. **Never weaken tolerances or suppress warnings** — builds must remain warning-free (`-Wall -Wextra -Wpedantic`, warnings-as-errors via `PV_STRICT_FLAGS`).
3. **Boolean ABI convention** (already in `src/main.cpp` line 72): every `pv_*` query/action returns non-zero (1) on success and 0 on failure.
4. No existing file is modified by this spec. New flags are additive; unknown-flag rejection already present in `src/main.cpp` is preserved unchanged.

---

## 0. Context and assumptions (read-only inputs)

The following files are treated as read-only input; this spec documents against their current contents and flags assumptions where the concurrent StateRecorder work (`src/PhysicsViewer.cpp` / `include/PhysicsViewer/PhysicsViewer.h`) is in flight.

| Input | Relevance |
|---|---|
| `src/main.cpp` | Current CLI: `--help`, `--list-scenes`, `--headless`, `--frames N`, `--scene NAME`, `--dump-png PATH`, `--width`, `--height`. Headless loop: `pv_step(v, 1.0f/60.0f)` + `pv_render_frame` per frame. Exit codes 0/1/2/3 already in use. |
| `include/PhysicsViewer/PhysicsViewer.h` | `pv_*` C ABI. Transport state present: `pv_set_playing`/`pv_get_playing`, `pv_set_paused`/`pv_get_paused` (both exist — see §3.1), `pv_set_single_step`/`pv_get_single_step`, `pv_request_step`, `pv_set_time_scale`/`pv_get_time_scale`, `pv_step(dt)`, `pv_reset()`. `PVStats` fidelity telemetry present. No `pv_state_*`, no per-body velocity/sleep query, no seed-bearing reset. |
| `docs/state_recorder_format.md` | Proposed `pv_state_save`/`pv_state_load`/`pv_state_save_memory`/`pv_state_load_memory` ABI (JVSR format, 56-byte header, SHA-256, rejection before `RestoreState`). **Not yet implemented** — assumed to land as specified in §7 of that doc. |
| `docs/fidelity_suite.md` | Gate D tests FD-01…FD-13; FD-01 requires save@500 → restore → 1000 bit-exact determinism driven headless; proposes `--threads N`, `--dt`, `--fidelity` flags (those fidelity flags are out of scope for this CLI spec and live in the fidelity harness). |
| `docs/gates.md` | Gates A–E; Gate A zero-warning build, Gate B sanitizers clean, Gate C Vulkan validation 0/0. |

**Assumptions about in-flight work (flagged for the implementing worker):**

A1. `pv_state_save`/`pv_state_load`/`pv_state_save_memory`/`pv_state_load_memory` land in `include/PhysicsViewer/PhysicsViewer.h` + `src/PhysicsViewer.cpp` exactly as `docs/state_recorder_format.md` §7 (bool convention, `pv_last_error` on failure). Slice 5 below cannot be verified until they exist.

A2. `pv_get_body_snapshots` currently returns `id + position + rotation` only (no linear/angular velocity, no active/sleeping flag). `--hash-state` (§1.3) requires velocity + sleep per body; this spec therefore proposes a body-query extension (`pv_get_body_state`, §3.2). Until it exists, `--hash-state` parses and validates but must not be wired to real data — or it is deferred to the slice that adds the extension.

A3. `pv_reset()` takes no seed. A seeded reset is proposed as `pv_reset_with_seed(viewer, uint64_t)` (§3.2).

A4. `pv_set_playing` and `pv_set_paused` both exist. This spec defines `paused ≡ !playing` and documents the equivalence; it does not remove either symbol.

A5. The job-system thread pool is currently `hardware_concurrency() − 1` and not configurable. `--threads` / `JV_THREADS` is proposed in §1.6.

---

## 1. New CLI flags

All new flags are headless-mode flags unless stated otherwise. Defaults are unchanged where a flag already exists (`--frames 1`, `--width 1280`, `--height 720`).

### 1.1 `--steps N` (new)

Exact fixed physics steps to execute. Distinct from `--frames` (render frames):

- `--frames N` = number of render iterations (one `pv_render_frame` per iteration).
- `--steps M` = number of fixed physics steps (`pv_step(v, fixed_dt)`) executed **per render iteration**.
- Total physics steps executed = `frames × steps`; total renders = `frames`.
- Default: `--steps 1`. Passing `--frames N` without `--steps` behaves exactly as today (1 step per frame).
- `N` must satisfy `N >= 1`; a value `< 1`, non-numeric, or missing → usage error, exit 1 (§1.8).
- The step `dt` is the fixed simulation `dt` (currently `1/60 s`, see §4.1). `--steps` never uses wall-clock `dt` and never applies `time_scale`.

### 1.2 `--dump-frame PATH` (new; aliases `--dump-png`)

`--dump-frame PATH` is the canonical spelling for dumping the final rendered frame. `--dump-png PATH` is retained as a deprecated alias with identical behavior.

Relationship / aliasing rules:
- Exactly one of `--dump-frame` / `--dump-png` may be given. Both given → usage error, exit 1.
- The dump happens once, after the last render iteration of the headless loop (current behavior preserved: dump of the final frame).
- With `--steps M --frames N`, the dumped frame is the frame after the final iteration's `M` steps.
- Empty `PATH` → usage error, exit 1. Failure to write → reported on stderr, process continues and exits 0 (matches current `--dump-png` tolerance; a render failure itself is exit 3, §2).

### 1.3 `--hash-state` (new)

Prints a canonical SHA-256 of the simulation state to stdout.

**When computed:** after completing the full headless run (executed steps are counted into the logical `step_count` per §1.4/§1.9). Requires `--headless`; given without `--headless` → usage error, exit 1.

**Canonical byte layout (all multi-byte integers little-endian; float bit patterns are IEEE-754 binary32/binary64 little-endian; SI units):**

| Offset | Field | Type | Size | Meaning |
|---:|---|---|---:|---|
| 0 | `step_count` | `uint64_t` | 8 | Logical step count: `stepOffset + steps executed this process` (`--step-offset`, §1.9; default offset 0). Executed steps include the `--benchmark` warm-up when combined (§1.4). Without offset or benchmark this equals `frames × steps`. |
| 8 | `fixed_dt` | `double` | 8 | Fixed step `dt` in seconds (e.g. `0.016666...` for 1/60), little-endian float64. |
| 16 | `scene_name_len` | `uint32_t` | 4 | Byte length of the scene name. |
| 20 | `scene_name` | `char[]` | `scene_name_len` | Scene name ASCII (from `SceneInfos()[idx].name`), not NUL-terminated. |
| 20 + L | `body_count` | `uint32_t` | 4 | Number of bodies in the hash. |
| … | per body, sorted by BodyID index ascending | | | |
| | `body_id` | `uint32_t` | 4 | Body ID. |
| | `position` | 3 × `float` | 12 | COM position xyz (m), float32 bit patterns. |
| | `rotation` | 4 × `float` | 16 | Rotation quaternion xyzw (dimensionless), float32 bit patterns. |
| | `linear_velocity` | 3 × `float` | 12 | Linear velocity xyz (m/s), float32 bit patterns. |
| | `angular_velocity` | 3 × `float` | 12 | Angular velocity xyz (rad/s), float32 bit patterns. |
| | `active` | `uint8_t` | 1 | `1` = active/awake, `0` = sleeping. |

**Body iteration order:** bodies are sorted by `BodyID` index ascending (the index component of `JPH::BodyID`; serial is not part of the sort and ties cannot occur for live bodies). Enumeration must go through the live body list (`GetBodies()`-equivalent, sorted), **not** by probing `BodyID(i)` — see assumption A2.

**Stdout format (exact, one line):**

```
STATE_HASH=<64 lowercase hex chars> steps=<n> scene=<name>
```

Example (current Debug golden, `MixedPrimitives` at 1000 logical steps — `frames=1`, `steps=1000`, no offset, no benchmark warm-up):
```
STATE_HASH=ee361705e3e96d0cb247ab867a55007d74dc51cdd6c33b60798b74f012cd1311 steps=1000 scene=MixedPrimitives
```

**Build-type pinning:** hashes are never compared across build types. The Release golden for the same run diverges (begins `7250f0c6…`); Debug and Release hashes differ by construction and cross-build inequality is expected, not a determinism failure. Pin the binary/build type per §4.3 and compare only within the same build type. Full verified per-build-type goldens (30 and 1000 steps, Debug and Release) are tabulated in §4.3.

`<n>` equals the logical `step_count` in the hashed bytes (`stepOffset + executed steps`, §1.9 — including benchmark warm-up steps when `--benchmark` is also given, §1.4). `<name>` is the scene name. The hash covers exactly the byte layout above (header prefix + per-body records), nothing else. Hash computation itself must not allocate inside the measured/stepped loop; a fixed-size scratch buffer is fine.

Failure to compute the hash (e.g. body query unavailable) → exit 5 (§2).

### 1.4 `--benchmark` (new)

Measures physics-step and frame-submit latency headless.

**Behavior:** requires `--headless` (given without it → usage error, exit 1, §1.8). `--benchmark` does **not** change any default: `--frames` still defaults to 1 and `--steps` still defaults to 1 (§1, §1.1, §1.7 unchanged). The measured run is exactly `frames × steps` as usual — for a 600-step measured benchmark the caller passes `--steps 600` explicitly (e.g. `--headless --benchmark --steps 600`). Before the measured loop it runs a fixed warm-up of 10 untimed `pv_step` calls, then measures every subsequent `pv_step` and `pv_render_frame` call. Uses `std::chrono::steady_clock` only (monotonic; no wall-clock). **No heap allocation inside the measured loop** (pre-allocate any scratch buffers before timing begins).

**Warm-up accounting (canonical contract for this flag):** the 10 warm-up steps are discarded from the timing samples and from the `BENCH steps=` field, but they unavoidably advance the physics and therefore **are** counted in the executed-step total. Consequently: `BENCH steps=` = measured steps = `frames × steps` (warm-up excluded), while the logical step count used by `--hash-state` when combined (`stepOffset + executed`, §1.9) includes the warm-up. A `--benchmark --hash-state` run therefore hashes the same final state and prints the same `steps=` as a non-benchmark run of `frames × steps + 10` steps (hash-proven). No other section redefines this accounting; §1.3 and §1.9 cross-reference it.

**Measured quantities (per call, in ms):**
- `step_ms`: time inside `pv_step(viewer, fixed_dt)`.
- `frame_ms`: time inside `pv_render_frame(viewer)` ("frame submit" — render submission, not present if `--dump-frame`/`--dump-png` is also given? Rendering still happens per iteration; `frame_ms` measures `pv_render_frame` regardless.)

**Stdout format (exact, one line):**

```
BENCH steps=<n> step_ms_median=<x> step_ms_mean=<x> step_ms_p95=<x> frame_ms_median=<x> bodies=<b>
```

- `<n>` = number of measured steps (`frames × steps`; warm-up excluded — see the canonical warm-up contract above). For example, `--headless --benchmark --steps 600` prints `BENCH steps=600 step_ms_median=<x> step_ms_mean=<x> step_ms_p95=<x> frame_ms_median=<x> bodies=<b>`; the timing fields are measured values, not determinism goldens.
- `<x>` = milliseconds, `%.3f` format.
- `step_ms_p95` = p95 of the measured step times (nearest-rank method over the sorted sample).
- `<b>` = body count from `pv_get_body_count(viewer)` after the run.

Failure (e.g. timing wrapper error) → exit 5.

`--benchmark` may be combined with `--hash-state`: the `BENCH` line prints first, then `STATE_HASH` of the final state.

### 1.5 `--save-state PATH` / `--load-state PATH` (new; JVSR)

JVSR save/load per `docs/state_recorder_format.md` (§3–§5), driven through the `pv_state_*` ABI (assumption A1).

- `--load-state PATH`: before stepping, load the scene selected by `--scene` (default: first scene, index 0), then restore runtime state from the JVSR file at `PATH`. The file's scene must match the loaded scene (loader validates ABI/version/digest per recorder spec §5; semantic scene-name match is the caller's responsibility — documented behavior, not an ABI check).
- `--save-state PATH`: after the run completes, save the current simulation state to `PATH` (atomic write: temp + rename per recorder spec §4).
- Both may be combined: `--load-state A.jvsr --steps 500 --save-state B.jvsr` (restore at step 0, run, save at step 500 — the FD-01 flow across two processes).
- Save or load failure (file missing, unreadable, JVSR rejection, `pv_state_*` returns 0) → exit 4. Empty `PATH` → exit 1.
- `--load-state` without `--scene` uses scene index 0; `--scene` is still parsed normally and is **not** an error when combined with `--load-state` — the scene provides the body configuration, the state file overwrites runtime state (consistent with recorder spec §6.4: body config is not saved by Jolt).

### 1.6 `--threads N` (new) + `JV_THREADS`

Controls the job-system worker-thread count passed to `JobSystemThreadPool` construction (read from `JV_THREADS` at viewer creation; assumption A5 describes the pre-implementation hardcoded `hardware_concurrency() − 1` state).

- `N` must be in `[1, 1024]`; `N == 1` ⇒ one job-system worker thread; `N >= 2` ⇒ thread pool with `N` threads.
- Default (neither flag nor valid env var): `max(1, hardware_concurrency() − 1)`.
- Env var `JV_THREADS` sets the default when it holds a strict base-10 integer in `[1, 1024]` (whole string consumed). Unset, empty, non-numeric, trailing-garbage, or out-of-range `JV_THREADS` values fall back **silently** to the default above — never an error, never clamped to a valid-looking count.
- `--threads N` overrides `JV_THREADS`: the CLI calls `setenv("JV_THREADS", …, overwrite=1)` before `pv_create()`, so viewer creation reads the flag value verbatim. A `setenv` failure → exit 1 (§1.8).
- Invalid flag value (missing, non-numeric/trailing garbage, `< 1`, `> 1024`, or overflow) → exit 1. This differs from the env var: invalid `JV_THREADS` is silent-default, invalid `--threads` is a usage error.
- Allowed in both windowed and headless modes; unlike `--steps`/`--hash-state`/`--save-state`/`--load-state` it is **not** gated on `--headless`.
- This flag is plumbing for the FD-01 thread sweep (§4.2); it does not change the stepping semantics of `--steps`.

### 1.7 Flag spellings summary

| Flag | Type | Default | Section |
|---|---|---|---|
| `--steps N` | int, `N >= 1` | 1 | §1.1 |
| `--frames N` | int (existing) | 1 | §1.1 |
| `--dump-frame PATH` | string (new canonical) | unset | §1.2 |
| `--dump-png PATH` | string (deprecated alias) | unset | §1.2 |
| `--hash-state` | bool | off | §1.3 |
| `--benchmark` | bool | off | §1.4 |
| `--save-state PATH` | string | unset | §1.5 |
| `--load-state PATH` | string | unset | §1.5 |
| `--step-offset N` | uint64, `N >= 0` (digits only) | 0 | §1.9 |
| `--threads N` | int, `N` in `[1, 1024]` | `max(1, hw_conc − 1)` (valid `JV_THREADS` overrides; `--threads` overrides env) | §1.6 |
| `--headless`, `--scene`, `--width`, `--height` | existing | unchanged | — |

### 1.8 Precedence and conflict rules (authoritative)

1. `--help` / `--list-scenes` short-circuit everything (exit 0), as today.
2. Unknown flag → exit 1 (existing behavior preserved).
3. Missing value for any value-taking flag → exit 1.
4. `--steps`/`--frames` value non-numeric or `< 1` → exit 1.
5. `--dump-frame` and `--dump-png` both given → exit 1.
6. `--steps` or `--hash-state` given without `--headless` → exit 1.
7. `--threads` value missing, non-numeric, `< 1`, `> 1024`, or overflow → exit 1.
8. `--steps` and `--frames` compose multiplicatively: `total_steps = frames × steps`. No conflict between them.
9. `--save-state`/`--load-state` I/O or JVSR failures are runtime failures (exit 4), not parse failures.
10. `--benchmark` and `--hash-state` are composable; `BENCH` prints before `STATE_HASH`.
11. `--step-offset` value missing, non-numeric, or overflowing `uint64_t` → exit 1. `--step-offset` given without `--hash-state` → exit 1 (rule 6 already requires `--headless` for `--hash-state`, so `--step-offset` is headless-only in effect; §1.9).
12. `--threads` is allowed with or without `--headless` (windowed and headless). An explicit `--threads` overrides `JV_THREADS` via `setenv` before `pv_create()`; an invalid `JV_THREADS` env value silently falls back to the default and is not a usage error (§1.6).

Error messages (exact behavior, wording is implementation's choice but must be stable):
- `Unknown argument: <flag>` → exit 1 (existing).
- `Missing value for --<flag>` → exit 1.
- `Invalid value for --<flag>: '<value>'` → exit 1.
- `Invalid value for --step-offset: '<value>'` → exit 1, and `--step-offset requires --hash-state` → exit 1 (§1.9).
- `Unknown scene '<name>'` → exit 1 (existing).
- `pv_create failed` → exit 2 (existing).
- `initGraphics failed` → exit 2 (existing — code 2 covers both creation and graphics init; no change).
- `renderFrame failed` → exit 3 (existing).
- `state save/load failed: <pv_last_error>` → exit 4 (new).
- `hash/benchmark internal failure` → exit 5 (new).

### 1.9 `--step-offset N` (new; requires `--hash-state`)

Syntax: `--step-offset N`, where `N` is a strict base-10 `uint64_t` (digits only). Default: `0`.

Validation (all usage errors, exit 1 — §1.8 rules 3/11, §2):

- Missing value → exit 1.
- Empty, non-numeric (any non-digit character, including a sign or trailing garbage), or overflow (`N > UINT64_MAX`) → exit 1. Zero and leading zeros are accepted.
- Given without `--hash-state` → exit 1. Because `--hash-state` itself requires `--headless` (§1.3/§1.8 rule 6), `--step-offset` is headless-only in effect; it has no windowed use.

Semantics: `logicalSteps = stepOffset + executedSteps`, where `executedSteps` is the number of physics steps executed by this process (`frames × steps`, plus the 10 `--benchmark` warm-up steps when combined — see the canonical warm-up contract in §1.4). The same `logicalSteps` value is fed both to the hashed `step_count` field at offset 0 of the canonical layout (§1.3) and to the printed `steps=` field of the `STATE_HASH` line. `--step-offset` does not change how many steps are actually executed; it only shifts the logical count reported to, and hashed for, `--hash-state`.

FD-01 rationale: scene-restore workflows span processes, so the second process starts at a nonzero logical step. Run 500 steps, save (`--save-state`), then load and continue — `--load-state … --steps 500 --step-offset 500 --hash-state` — and the logical count reaches 1000, so the hash equals an uninterrupted 1000-step run bit-exactly (verified). Without the offset the resumed process would hash and print `steps=500` even though the physics state is identical, because the `step_count` bytes differ. This is the FD-01d two-process flow (§1.5, Slice 5).

---

## 2. Exit-code table

| Code | Meaning | Source | New or existing |
|---:|---|---|---|
| 0 | Success | Clean run, all selected actions completed | Existing |
| 1 | Usage error | Unknown flag, missing/invalid value, `N < 1`, conflicting flags, unknown scene, `--steps`/`--hash-state` without `--headless`, empty state path, `--step-offset` missing/invalid/overflowing `uint64_t`, `--step-offset` without `--hash-state` | Existing (extended) |
| 2 | `pv_create` failure (also `pv_init_graphics` failure) | `pv_create()` returned null or graphics init returned 0 | Existing (unchanged; code 2 covers both) |
| 3 | Render failure | `pv_render_frame()` returned 0 during the run | Existing (unchanged) |
| 4 | State load/save failure | JVSR file missing/unreadable, magic/version/ABI/digest rejection, `pv_state_load`/`pv_state_save` returned 0 | New |
| 5 | Hash/benchmark internal failure | Canonical hash could not be computed (body-query/allocation failure), benchmark sample allocation failure, or incomplete/empty timing samples / stats computation failure | New |

**Alignment note:** existing `main.cpp` already returns 2 for both `pv_create` and `initGraphics` failure and 3 for `pv_render_frame` failure; this spec keeps those codes unchanged and adds only 4 and 5. No existing code's meaning is altered.

---

## 3. Transport controls ABI

### 3.1 Confirmed existing `pv_*` transport functions

| Name | Signature | Bool convention | Semantics |
|---|---|---|---|
| `pv_set_playing` | `void pv_set_playing(PVViewer*, bool playing)` | n/a (setter) | Set transport playing state. |
| `pv_get_playing` | `bool pv_get_playing(PVViewer*)` | return is the state | Query playing state. |
| `pv_set_paused` | `void pv_set_paused(PVViewer*, int paused)` | n/a (setter) | Set paused; `paused != 0` ≡ `playing == false` (§3.4). |
| `pv_get_paused` | `int pv_get_paused(PVViewer*)` | non-zero = paused | Query paused state. |
| `pv_set_single_step` | `void pv_set_single_step(PVViewer*, bool single_step)` | n/a | Enable single-step mode. |
| `pv_get_single_step` | `bool pv_get_single_step(PVViewer*)` | return is the state | Query single-step mode. |
| `pv_request_step` | `void pv_request_step(PVViewer*)` | n/a | Advance exactly one fixed `dt` when single-step is active. |
| `pv_set_time_scale` | `void pv_set_time_scale(PVViewer*, float scale)` | n/a | Scale applied to `dt` in the playing/accumulator path. |
| `pv_get_time_scale` | `float pv_get_time_scale(PVViewer*)` | — | Query current time scale (default 1.0). |
| `pv_step` | `void pv_step(PVViewer*, float dt)` | n/a | Fixed-timestep accumulator step (§4.1). |
| `pv_reset` | `void pv_reset(PVViewer*)` | n/a | Reset simulation (un-seeded; see §3.2). |

### 3.2 Proposed additions

| Name | Signature | Bool convention | Purpose |
|---|---|---|---|
| `pv_reset_with_seed` | `int pv_reset_with_seed(PVViewer* viewer, uint64_t seed)` | 1 = success | Seeded reset: re-builds the scene physics with the given seed for the RNG/initialization path, enabling deterministic reset comparison (FD-01a). |
| `pv_get_body_state` | `uint32_t pv_get_body_state(PVViewer*, PVBodyState* out, uint32_t max_count)` | count returned | Per-body state query: id, position, rotation, linear velocity, angular velocity, active/sleeping. Needed by `--hash-state` (§1.3); requires a new `PVBodyState` POD in the header (assumption A2). |

**`PVBodyState` POD (layout-stable, appended to the header):**

```c
typedef struct PVBodyState {
    uint32_t id;
    PVVec3 position;
    PVQuat rotation;
    PVVec3 linear_velocity;
    PVVec3 angular_velocity;
    uint8_t active;      /* 1 = awake, 0 = sleeping */
    uint8_t pad[3];      /* keep struct 4-aligned; hash layer reads fields individually */
} PVBodyState;
```

### 3.3 Bool convention

Restated for all transport functions: setters return void (infallible) or `int` where noted (`pv_reset_with_seed`); queries return the state directly (`bool` or `int` non-zero = true/on). Callers treat non-zero as success for the `int`-returning `pv_state_*` family.

### 3.4 How `--steps` interacts with paused / `time_scale` in headless mode (determinism rationale)

**Rule:** In headless `--steps` mode, the loop calls `pv_step(viewer, fixed_dt)` exactly `frames × steps` times with the literal fixed `dt` (`1/60 s`). It does **not** consult `pv_get_playing()`, `pv_get_paused()`, `pv_get_single_step()`, or `pv_get_time_scale()`, and it does **not** multiply `dt` by `time_scale`.

**Why:** `--steps` is a count of fixed physics steps, not a duration of simulated time. Applying `time_scale` would change the physical meaning of each step (and could make `dt` non-representable), breaking bit-exact repeatability across runs and across machines with different transport state. Paused/single-step are windowed-interactive concepts; in `--steps` mode the simulation advances unconditionally at `time_scale == 1.0` effectively. This is what makes `STATE_HASH` repeatable run-to-run (FD-01): identical binary + identical inputs ⇒ identical `pv_step` call sequence ⇒ bit-identical state.

Time-scale and paused remain fully honored in windowed mode and in `--benchmark` wall-clock pacing (where `dt = fixed_dt × time_scale` may be used for submit pacing — documented as non-gating behavior).

---

## 4. Determinism rules for headless

### 4.1 Fixed dt only

- Headless stepping uses a single fixed `dt` (`1/60 s`, matching the current accumulator in `src/PhysicsViewer.cpp`). No frame-clock `dt`, no variable `dt`, no `--dt` in this CLI spec (a `--dt` flag exists only in the fidelity harness per `docs/fidelity_suite.md` §4.3).
- The accumulator (`fixed_dt = 1/60`, `max_sub_steps = 5`, clamped) is unchanged; `--steps N` issues `N` accumulator steps of exactly `fixed_dt` each.

### 4.2 Thread count

- Implemented: `JobSystemThreadPool` worker count is configurable via `--threads N` / `JV_THREADS` (§1.6; assumption A5 describes the pre-implementation state).
- Plumbing: `--threads N` (§1.6) overrides the `JV_THREADS` env-var default via `setenv` before `pv_create()`; `N == 1` ⇒ one worker thread. Invalid `JV_THREADS` silently falls back to `max(1, hardware_concurrency() − 1)`; an invalid `--threads` flag exits 1.
- **Hash comparisons must pin the thread count:** two runs are only comparable when `--threads` (or `JV_THREADS`) and the binary/build flags are identical. FD-01c sweeps `{1, 2, 4, 8}` and requires all `H1000` equal — thread scheduling must not change results; any difference is a determinism FAIL, not a tolerance case.

### 4.3 What must be pinned for hash equality (FD-01 style)

For `STATE_HASH` runA == runB to be meaningful, pin all of: same binary, same build type/flags (identical `abi_signature_hash` per recorder spec §3.2), same `JPH_VERSION_ID`, same scene, same logical steps (`stepOffset + executed`, §1.9 — including benchmark warm-up when `--benchmark` is combined, §1.4), same `fixed_dt`, same `--threads`, same solver settings (`docs/fidelity_suite.md` §1.2 frozen set). Body configuration must be immutable after scene load for the run (recorder spec §6.4 — Jolt does not save per-body config).

**Verified `STATE_HASH` goldens — `MixedPrimitives`** (logical steps counted per §1.1/§1.3: `--frames 1 --steps N`, no `--step-offset`, no `--benchmark` warm-up; thread count via the `JV_THREADS` default per §1.6):

| Logical steps | Build type | `STATE_HASH` |
|---:|---|---|
| 30 | Debug | `2214fa9728bf570bcf1e67647eb586d6172e5c7c2cc60defb37137ee5a7622b6` |
| 30 | Release | `f6237cc65667717ec7eee790747d66aace887c95b7bed52d61e2e4483c386604` |
| 1000 | Debug | `ee361705e3e96d0cb247ab867a55007d74dc51cdd6c33b60798b74f012cd1311` |
| 1000 | Release | `7250f0c646ebc6d7798270155feb8e1c8ba4f64cd8256581691f90ac93e7c4cd` |

Goldens are pinned to (build type, compiler, thread count via `JV_THREADS` default, scene, logical steps). **NEVER compare hashes across build types** — never compare across build types as an equality check: Debug and Release builds of identical source diverge (FP contraction/optimization) while each build type is bit-stable within itself, so a cross-build-type mismatch is expected, not a determinism failure. Conversely, a mismatch **within the same build type** (same compiler and pinned thread count/scene/steps) after an unrelated change is a real regression signal and must be investigated, not dismissed as build noise. The §1.3 example is the 1000-step Debug golden above.

### 4.4 Prohibited in deterministic runs

- Wall-clock `dt` entering `pv_step`.
- `time_scale != 1.0` applied to `--steps` counts (see §3.4).
- Render-interpolated poses used for measurement (measurements sampled from physics state immediately after each `Update`).

---

## 5. Implementation slicing

Each slice is independently Gate-A/B/C-verifiable (zero-warning build under `-Wall -Wextra -Wpedantic` + `PV_STRICT_FLAGS`, sanitizer-clean run, headless scene run). Slices are ordered; later slices depend on earlier ones and/or on the in-flight StateRecorder work (assumptions A1/A2).

### Slice 1 — CLI parsing additions (`src/main.cpp` only)

Parse `--steps`, `--dump-frame`, `--hash-state`, `--benchmark`, `--save-state`, `--load-state`, `--step-offset`, `--threads`; enforce §1.8 validation rules; keep unknown-flag rejection (exit 1). No stepping or ABI changes in this slice.

**Files touched:** `src/main.cpp` only.
**Verification:**
- `cmake -S . -B build -DCMAKE_BUILD_TYPE=Debug && cmake --build build -j$(nproc)` → 0 warnings, 0 errors (Gate A); repeat for `Release`.
- `./build/jolt_viewer --help` lists all new flags; exit 0.
- `./build/jolt_viewer --bogus` → exit 1; `./build/jolt_viewer --steps` → exit 1 (missing value).
- `./build/jolt_viewer --steps 0` → exit 1; `--steps -3` → exit 1; `--steps abc` → exit 1.
- `./build/jolt_viewer --dump-frame /tmp/opencode/a.png --dump-png /tmp/opencode/b.png` → exit 1.
- `./build/jolt_viewer --steps 5` (no `--headless`) → exit 1; `--hash-state` (no `--headless`) → exit 1.

### Slice 2 — Headless stepping loop (`src/main.cpp` only)

Rework the headless loop to the multiplicative `frames × steps` structure: per iteration, `steps` calls of `pv_step(viewer, fixed_dt)` then one `pv_render_frame`; `--dump-frame`/`--dump-png` after the final iteration; summary line unchanged plus optional `BENCH`/`STATE_HASH` (stubs in later slices). Deterministic per §3.4 (no `time_scale`, no paused/single-step consultation in this path).

**Files touched:** `src/main.cpp` only.
**Verification:**
- `./build/jolt_viewer --headless --scene BoxStack --steps 1000` → exit 0, summary line printed.
- `./build/jolt_viewer --headless --scene BoxStack --frames 2 --steps 3` runs (exit 0); observable effect: 6 steps total (verified via timing or slice-4 hash length, not this slice).
- Gate B: `cmake -S . -B build-asan -DCMAKE_BUILD_TYPE=Debug -DSANITIZERS=ON` (or existing `build-asan`) → run every scene headless with `--steps 120`, zero sanitizer reports.

### Slice 3 — Transport ABI (`include/PhysicsViewer/PhysicsViewer.h` + `src/PhysicsViewer.cpp`)

Add declarations: `pv_reset_with_seed`, `pv_get_body_state`, `PVBodyState` POD; document `paused ≡ !playing` equivalence (no symbol removal). Implement in `src/PhysicsViewer.cpp`. Coordinates with the concurrent StateRecorder worker on `PhysicsViewer.cpp` (do not touch `pv_state_*` here — that is slice 5 / the other worker).

**Files touched:** `include/PhysicsViewer/PhysicsViewer.h`, `src/PhysicsViewer.cpp`.
**Verification:**
- Gate A build clean (0 warnings).
- `pv_reset_with_seed(viewer, 42)` returns 1; two resets with the same seed produce identical post-reset state hashes (once slice 4 exists; pre-4, verify via `pv_get_body_count` stability).
- ASan run of every scene headless → clean (Gate B).

### Slice 4 — `--hash-state` (`src/main.cpp` + `src/PhysicsViewer.cpp`)

Compute the canonical byte layout (§1.3) after the run using `pv_get_body_state` sorted by BodyID index; print `STATE_HASH=... steps=... scene=...` to stdout. Depends on slice 3's `pv_get_body_state` (assumption A2). Exit 5 if the body query is unavailable or hashing fails.

**Files touched:** `src/main.cpp`, `src/PhysicsViewer.cpp`.
**Verification (hash repeatability — runA == runB):**
- `./build/jolt_viewer --headless --scene BoxStack --steps 1000 --hash-state` → `STATE_HASH=<hex> steps=1000 scene=BoxStack`, exit 0.
- Same command in a second process → identical 64-hex string (byte-exact, no tolerance).
- `--steps 500 --hash-state` → `steps=500`; `--frames 2 --steps 3 --hash-state` → `steps=6`.
- `--hash-state` without `--headless` → exit 1 (from slice 1 validation).

### Slice 5 — `--save-state` / `--load-state` (`src/main.cpp` + `src/PhysicsViewer.cpp`)

Wire `--save-state PATH` / `--load-state PATH` to `pv_state_save`/`pv_state_load` (assumption A1 — lands with the concurrent StateRecorder work). Load before stepping (scene from `--scene`, default index 0), save after the run. Exit 4 on any save/load or JVSR rejection; `pv_last_error` surfaced on stderr.

**Files touched:** `src/main.cpp`, `src/PhysicsViewer.cpp`.
**Verification:**
- `./build/jolt_viewer --headless --scene BoxStack --steps 500 --save-state /tmp/opencode/s500.jvsr` → exit 0, file created.
- `./build/jolt_viewer --headless --scene BoxStack --load-state /tmp/opencode/s500.jvsr --steps 500 --step-offset 500 --hash-state` → `STATE_HASH` equal to a single uninterrupted `--steps 1000 --hash-state` run (FD-01d core, two processes; `--step-offset 500` makes the logical count 1000, §1.9).
- Corrupted JVSR (truncated / bad magic / flipped payload byte) → exit 4, non-empty `pv_last_error`, process continues.
- Missing state file → exit 4.

### Exact verification commands (per slice)

Common build (Gate A):
```
cmake -S /home/cam/jolt_viewer -B /home/cam/jolt_viewer/build -DCMAKE_BUILD_TYPE=Release
cmake --build /home/cam/jolt_viewer/build -j$(nproc)   # 0 warnings, 0 errors
```
Same with `Debug` and the existing `build-asan` for Gate B. Warning count check:
```
cmake --build build 2>&1 | grep -iE 'warning|error' | wc -l   # must be 0
```

Headless scene run:
```
./build/jolt_viewer --headless --scene BoxStack --steps 120   # exit 0
./build/jolt_viewer --headless --list-scenes                   # exit 0, lists scenes
```

Hash repeatability (runA == runB):
```
A=$(./build/jolt_viewer --headless --scene BoxStack --steps 1000 --hash-state | grep -o 'STATE_HASH=[0-9a-f]*')
B=$(./build/jolt_viewer --headless --scene BoxStack --steps 1000 --hash-state | grep -o 'STATE_HASH=[0-9a-f]*')
[ "$A" = "$B" ]   # byte-exact equality required
```

### Slice ordering and gates

Order: 1 → 2 → 3 → 4 → 5. Slices 1 and 2 are pure `main.cpp` and can start immediately. Slice 3 shares `src/PhysicsViewer.cpp` with the in-flight StateRecorder work — the implementer of this spec must coordinate with that worker to avoid merge conflicts; `PhysicsViewer.h` declarations are additive and conflict-free. Slices 4 and 5 depend on slice 3 and on `pv_state_*` existing (assumptions A1/A2).

Each slice must pass Gate A (build), Gate B (ASan headless run of every scene) and Gate C (headless Lavapipe with validation layer, 0/0) before the next slice begins, per `docs/gates.md`. Gate D (FD-01 determinism incl. save@500 → restore → 1000) is evidenced by slice 4 + slice 5 runs; Gate E (soak ≥1000 frames per scene) is a `main.cpp` behavior check on slice 2.

---

## Done criteria (for this spec)

`docs/headless_cli.md` exists containing sections 1–5 with: exact flag spellings (`--steps`, `--dump-frame`, `--hash-state`, `--benchmark`, `--save-state`, `--load-state`, `--step-offset`, `--threads`); exact stdout formats (`STATE_HASH=<hex> steps=<n> scene=<name>`, `BENCH steps=... step_ms_median=... step_ms_mean=... step_ms_p95=... frame_ms_median=... bodies=...`); exact error behavior on missing/invalid argument values; argument-validation rules (`N >= 1` bounds, unknown-flag rejection preserved); conflict/precedence table; exit codes 0–5 aligned with existing `main.cpp`; transport ABI table confirming `pv_set_playing/paused`, `pv_set_single_step`, `pv_request_step`, `pv_set_time_scale` and proposing `pv_reset_with_seed` + `pv_get_body_state`; determinism rationale for why `time_scale` must not affect `--steps`; fixed-dt and thread-pinning rules (`--threads` / `JV_THREADS`, hash comparisons must pin it); ordered atomic slices with files touched and exact verification commands.

## Open questions

1. **`--hash-state` data dependency:** `pv_get_body_state` (slice 3) does not exist yet. Decide whether slice 4 ships behind that ABI or whether `--hash-state` is temporarily computed from the JVSR payload hash (`pv_state_save_memory`) as an interim — note that would diverge from the canonical layout in §1.3.
2. **`--dump-frame` failure semantics:** current `--dump-png` tolerates a write failure (continues, exit 0). Keep that for `--dump-frame`, or make write failure exit 4? Spec chooses tolerance (§1.2); confirm.
3. **`--threads` plumbing:** `JV_THREADS` env var vs flag-only; default `max(1, hardware_concurrency() − 1)` needs `src/PhysicsViewer.cpp` job-system change — confirm the job-system constructor accepts a thread count (it does not today, assumption A5).
4. **`pv_reset_with_seed` seed consumption:** which subsystems consume the seed (spawn jitter, sampling, contact randomization) must be enumerated so FD-01a resets are truly bit-exact.
5. **`--load-state` scene-name match:** loader validates JVSR integrity but not that the file's scene equals `--scene`; a mismatch silently restores over the wrong body configuration. Documented as caller responsibility; consider adding an optional scene-name field in the JVSR header extension (future spec revision).

---

*End of specification. This file changes no code, header, build file, script, or other document.*

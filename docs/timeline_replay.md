# In-Memory StateRecorder Ring-Buffer Timeline — Step-Backward Transport Control

**Scope:** `docs/timeline_replay.md` only. This is a design/implementation specification; it introduces no source changes and modifies no existing file.
**Target:** jolt_viewer (C++20, Linux x86_64, Jolt Physics v5.7.0).
**Status:** proposed (not yet implemented).

---

## 1. Purpose, context, and read-only inputs

jolt_viewer today can only step time forward. This spec designs an **in-memory ring buffer of full simulation state snapshots** that enables step-backward transport control ("rewind") and timeline jumps, bit-exactly, with zero cost when disabled.

Inputs treated as read-only; this spec documents against their current contents:

| Input | Relevance |
|---|---|
| `docs/state_recorder_format.md` | JVSR format: 56-byte header (magic `JVSR`, `format_version` 1, `header_size` 56, `jolt_version_id` 50700, `abi_signature_hash`, `payload_length` u64, SHA-256[32]) + raw `StateRecorderImpl` payload. §5 verification chain (all rejection BEFORE `RestoreState`). §6 ring-buffer notes (single-part, `All` + `nullptr` filter, body-config caveat §6.4). §7 memory ABI. §8 = FD-01 save@500 determinism test. |
| `include/PhysicsViewer/PhysicsViewer.h` | `pv_state_save_memory(PVViewer*, uint8_t* out_buffer, uint32_t out_buffer_size, uint32_t* out_written)` and `pv_state_load_memory(PVViewer*, const uint8_t* buffer, uint32_t buffer_size)` already implemented — the memory image is byte-identical to a `.jvsr` file (header + payload). Transport present: `pv_set_playing/pv_get_playing`, `pv_set_single_step`, `pv_request_step`, `pv_set_time_scale`, `pv_step(dt)`, `pv_set_paused`, `pv_reset`, `pv_reset_with_seed(viewer, uint64_t)`, `pv_load_scene`. `PVStats` (4-aligned POD, ends `…, island_count, avg_collision_step_ms, solver_residual_drift`). |
| `src/PhysicsViewer.cpp` | Accumulator: `fixed_dt = 1/60`, `max_sub_steps = 5`; `pv_step` freezes when `!playing && !step_requested`; otherwise `accumulator += dt*time_scale` (clamped to `5*fixed_dt`) then `while (accumulator >= fixed_dt && sub_steps < max_sub_steps) { system->Update(fixed_dt, 2, …); accumulator -= fixed_dt; sub_steps++; simTime += fixed_dt; }`. **The snapshot hook lives immediately after each `system->Update` call inside that loop** — i.e., at logical-step boundaries. `PVViewer` has no step counter today (only `simTime`). |
| `docs/headless_cli.md` | §1.9 `--step-offset N`: `logicalSteps = stepOffset + executedSteps`, fed to the `--hash-state` canonical layout and `steps=` field. §1.5/§5 Slice 5 verification proves the FD-01d two-process flow bit-exact. §4 determinism rules: fixed dt only, pin `--threads`/`JV_THREADS`, same binary/ABI hash, body config immutable. |
| Measured JVSR sizes | See §2.3. BoxStack 20 steps = **8062 B total** (56 + 8006 payload, files `/tmp/opencode/slice4.jvsr`, `slice4b.jvsr`). BoxStack late-state benchmark save = 7682 B (`bench_s2.jvsr`). Light-scene mid-state saves ≈ **2067–2165 B** (`fd01_mid.jvsr`, `fd01_dbg_mid.jvsr`); another sample 2815 B (`test.jvsr`). |

**Design invariant carried throughout:** every snapshot is a *complete JVSR memory image* exactly as produced by `pv_state_save_memory`, so the existing SHA-256/ABI verification chain (FD-13E-proven rejection-before-`RestoreState`) applies to ring restores unchanged, and any ring entry can be dumped to a `.jvsr` file byte-identically for debugging.

---

## 2. Ring buffer structure

### 2.1 Slot and entry layout

The ring is a `PVViewer`-internal C++ structure (no ABI exposure of the container itself):

```cpp
struct RingEntry {
    uint64_t logical_step;      // timeline position of this snapshot (see §5.2)
    uint32_t image_size;        // total bytes: 56-byte JVSR header + payload
    uint32_t stride_count;      // diagnostic: capture-stride counter remainder (pad/usage)
    double   sim_time;          // simTime at capture (bit-exact restore, §5.2)
    float    accumulator;       // accumulator residue at capture (< fixed_dt)
    float    _pad;               // keep POD 8-aligned, zeroed
    std::vector<uint8_t> image; // JVSR image bytes (pv_state_save_memory output)
};
struct StateRing {
    std::vector<RingEntry> slots;   // fixed slot array, entries reused
    uint32_t head = 0;              // index of oldest entry
    uint32_t count = 0;             // live entries [head, head+count)
    uint32_t cursor = 0;            // offset from head of the timeline cursor (0 = oldest)
    uint64_t logical_step = 0;      // timeline position (monotone unless rewound)
    uint64_t bytes_used = 0;        // rolling sum of image_size over live entries
    uint32_t dropped_total = 0;     // cumulative dropped captures (OOM, cursor-protect, …)
    bool     enabled = false;
    uint32_t max_snapshots = 600;   // count cap (§2.2)
    uint64_t byte_budget  = 64ull << 20; // byte cap, 64 MiB (§2.2)
    uint32_t stride = 1;
    uint32_t stride_phase = 0;
    bool     first_size_known = false;
    uint32_t effective_max = 0;     // derived at first capture (§2.4)
};
```

Per-entry metadata required by the brief: `logical_step` (uint64) and payload/image size (uint32 `image_size`), plus the two scalars needed for a *faithful* boundary restore (`sim_time`, `accumulator`) — see §5.2 for why `simTime` is stored rather than recomputed (float-accumulation is not reproducible by multiplication).

### 2.2 Capacity policy — concrete defaults

Two independent caps, both enforced:

| Parameter | Default | Justification |
|---|---|---|
| `max_snapshots` (count cap) | **600** | 10 s of timeline at the fixed physics rate (`fixed_dt = 1/60` → 60 logical steps/s). Matches FD-suite run scales (1000-step FD-01 runs stay mostly covered) and the recorder spec §6.5's "bounded ring" guidance, made concrete. |
| `byte_budget` (byte cap) | **64 MiB (67,108,864 B)** | Worst-case scene-class estimate (SoftBody, §2.3) ≈ 30 KB/image → 600 × 30 KB ≈ 17.6 MiB; 64 MiB gives ~3.6× headroom over the heaviest estimated scene at full 600-entry depth. Measured BoxStack is ~4.6 MiB at full depth. The cap exists for pathological/unknown scenes; the adaptive derivation (§2.4) is what actually right-sizes each scene. |
| `stride` | **1** | Step-back-1 granularity with no re-simulation; see §3.2 for the trade-off and the stride>1 simulate-forward path. |

Both caps are runtime-settable via the proposed ABI (§4.1). Minimums: `max_snapshots` clamped to `[2, 100000]`; `byte_budget` clamped to `≥ 128 KiB` (a budget smaller than one snapshot degenerates the ring to "cursor only" — legal, documented in §6).

### 2.3 Measured and estimated per-image sizes

Measured (`/tmp/opencode/*.jvsr`, current build, single precision):

| Sample | Total bytes | Payload | Scene class |
|---|---:|---:|---|
| `slice4.jvsr` / `slice4b.jvsr` | 8062 | 8006 | BoxStack, 20 steps (56 bodies: ground + 55 boxes) — ~143 B/body incl. contact share |
| `bench_s2.jvsr` | 7682 | 7626 | BoxStack, late-step (benchmark) save — payload shrinks as bodies sleep |
| `fd01_mid.jvsr` / `fd01_dbg_mid.jvsr` | 2067 / 2165 | 2011 / 2109 | light-scene mid-state (~2 KB class) |
| `test.jvsr` | 2815 | 2759 | light-scene mid-state |

BoxStack full-window cost: 600 × 8.0 KB ≈ **4.6 MiB**. Light scenes ≈ 1.2 MiB.

Estimated (must be re-measured at R1 bring-up; flagged in Open Questions):

- **SoftBody** is the worst case: a 17×17 vertex cloth (289 vertices, 512 faces) + ground. `SaveState(All)` serializes per-vertex runtime state (previous position, velocity, local position, per-vertex constraint state) — order ~50–100 B/vertex → **~15–30 KB/image** plus contact state. 600 × 30 KB ≈ **17.6 MiB** worst estimate. Shared settings (`SoftBodySharedSettings`, shapes, heightfield samples) are body *configuration*, not runtime state, and are not serialized — MeshHeightfield/CompoundHull therefore stay in the ~2–8 KB class.
- **MixedPrimitives**: per the brief, same magnitude as BoxStack (~8 KB); measured light-class samples bound it below that.

### 2.4 Adaptive sizing (derive effective capacity from the first snapshot)

At the **first capture after enable/scene-load**, measure the image size `S1` and derive:

```
effective_max = clamp( min( max_snapshots, byte_budget / max(S1, 1) ), 2, max_snapshots )
```

This is the fast-path bound computed once. Because payloads can grow after the first step (contact manifolds form) or shrink (bodies sleep), the **hard guarantee** is enforced per push by the rolling-sum guard in §2.5: before inserting a new image of size `S`, evict oldest while `bytes_used + S > byte_budget` or `count >= effective_max`. `effective_max` is NOT recomputed on later captures (stable capacity, predictable eviction); the rolling guard absorbs growth.

### 2.5 Push and eviction rules (overwrite oldest; never the cursor)

Capture (push) algorithm, executed at the hook site (§3.1) on the physics thread:

```
function ring_capture(ring, viewer):
    if !ring.enabled: return                      // §6: zero-cost gate
    // 1. Serialize current state into a scratch buffer via pv_state_save_memory
    //    (const PhysicsSystem::SaveState; full §4 chain of the recorder spec).
    image = save_memory(viewer)                   // may fail → §6 row 1
    // 2. Branch truncation: discard all entries strictly newer than the cursor
    //    (stepping forward after a rewind overwrites the future — §4.3).
    while (count > 0 && offset_of_newest() > ring.cursor):
        evict_newest()                            // future dies on first re-capture
    // 3. Cursor protection: if the ring is at capacity and the ONLY entry the
    //    rewind anchor points at (cursor == oldest live entry) would be evicted,
    //    drop the incoming snapshot instead and count it.
    if (count >= effective_max || bytes_used + size(image) > byte_budget):
        if (count <= 1):                          // cursor is the only entry
            ring.dropped_total++; return
        evict_oldest()
        while (bytes_used + size(image) > byte_budget && count > 1):
            evict_oldest()
    // 4. Store.
    slot = next_free(); slot.logical_step = ring.logical_step
    slot.sim_time = viewer->simTime; slot.accumulator = viewer->accumulator
    slot.image = image; bytes_used += size(image); count++
```

Key properties:

- **Eviction is overwrite-oldest** (`head++`, slot reuse; `std::vector` move-assigned — no per-push allocation after warm-up beyond the image buffer itself).
- **The cursor snapshot is never evicted.** When the ring is full and the cursor is the oldest entry (paused deep in a rewind), the incoming snapshot is **dropped and counted** (`dropped_total++`) rather than invalidating the rewind anchor. The user's rewind position always remains restorable.
- Invariant: live entries carry **strictly increasing `logical_step`** from `head` to newest. Any operation that would break it is a bug (asserted in Debug).

### 2.6 Clear semantics

`ring_clear()` (called by `pv_load_scene`, `pv_reset`, `pv_reset_with_seed`, and on ABI disable→enable transitions) resets `head/count/cursor/logical_step/bytes_used/stride_phase`, frees entry images (capacity of the slot array may be retained for reuse), and **resets `dropped_total`** so per-scene stats are comparable. The `enabled` flag itself persists across scene loads (a user who turned the ring on keeps it on), but no snapshots survive a scene change — a snapshot from another scene would be rejected by nothing (ABI/SHA pass — the *system* wrote it) yet be semantically wrong (different body set), so clearing is mandatory, not optional.

---

## 3. Capture policy

### 3.1 Where snapshots are taken: at logical-step boundaries

**Recommendation: capture after each fixed sub-step, immediately after `system->Update(fixed_dt, 2, …)` returns inside the accumulator loop of `pv_step`.**

Rationale:

1. **A logical step ≡ one `Update(fixed_dt)` call.** That is the deterministic unit Jolt defines and the unit all FD-01 hashing, `--steps`, and `--step-offset` semantics are expressed in. One `pv_step` call may execute 0–5 logical steps (spike-clamped, FD-13C); snapshots must be addressable per logical step, not per `pv_step` call.
2. **Boundary completeness.** After `Update` returns, the system is at a clean step boundary — exactly the state FD-01d proved bit-exact-restorable. Mid-`Update` capture is impossible (`SaveState` is const but the system is mid-solve); per-rendered-frame capture would miss sub-steps (a frame that runs 3 sub-steps would offer only the last).
3. **Alignment with restore.** `pv_state_load_memory` restores a full boundary state; capturing at the same kind of boundary makes rewind a pure inverse of capture.

The rejected alternative — one snapshot per rendered frame (final sub-step only) — costs the same per capture but makes up to `max_sub_steps − 1` logical steps unreachable per frame and breaks the `logical_step ↔ snapshot` bijection needed for `jump_to_step`.

Additionally, **a step-0 snapshot is captured at scene load / reset** (when enabled): the state right after scene build, before any `Update`. This anchors `jump_to_step(0)` and makes the ring's `oldest_step` start at 0. It is subject to normal eviction.

### 3.2 Stride: memory vs rewind granularity

`stride = N` captures every N-th logical step (capture when `(logical_step % N) == 0`, plus always step 0).

| | stride 1 (default) | stride N > 1 |
|---|---|---|
| Window at 600 entries | 10 s | N × 10 s |
| Step-backward-by-K | O(1) restore | restore nearest ≤ target, then **simulate forward deterministically** (≤ N−1 `Update` calls) |
| Memory | S × 600 | S × 600 (window longer, granularity coarser) |
| Exactness | bit-exact | **still bit-exact** — FD-01d proves re-stepping from a restored state reproduces the uninterrupted trajectory byte-for-byte (same binary, same threads) |

Simulate-forward is *exact*, not approximate: replaying `Update(fixed_dt)` from a verified snapshot reproduces the identical state the simulation originally had at that step. The only cost is latency (≤ N−1 steps × step time) and the requirement that body configuration is immutable (recorder spec §6.4).

Default **stride 1**: for the 10 s interactive rewind window, granularity-1 stepping is worth the memory (BoxStack: 4.6 MiB, well under budget). Raise the stride (ABI §4.1) for long-horizon scrubbing on memory-tight scenes.

---

## 4. Transport semantics

### 4.1 Proposed ABI (names + signatures only)

Appended to the `extern "C"` block of `include/PhysicsViewer/PhysicsViewer.h`, following the existing conventions (int returns are 1 = success / 0 = failure; `pv_last_error` is the error channel; setters with validation return `int`):

```c
/* --- Timeline ring buffer: enable / configure --- */
int      pv_ring_enable(PVViewer* v, int enable);          /* 1 ok; enable mid-run starts at current step (no backfill) */
int      pv_ring_get_enabled(PVViewer* v);                 /* non-zero = enabled */
int      pv_ring_set_max_snapshots(PVViewer* v, uint32_t max_snapshots); /* clamp [2,100000]; 1 ok */
uint32_t pv_ring_get_max_snapshots(PVViewer* v);
int      pv_ring_set_byte_budget(PVViewer* v, uint64_t byte_budget);    /* clamp >= 128 KiB; 1 ok */
uint64_t pv_ring_get_byte_budget(PVViewer* v);
int      pv_ring_set_stride(PVViewer* v, uint32_t stride); /* clamp [1,1024]; 1 ok */
uint32_t pv_ring_get_stride(PVViewer* v);

/* --- Timeline transport --- */
/* Rewind k_steps logical steps from the cursor. Auto-pauses on success.
 * 0 + pv_last_error if k_steps == 0, ring empty, or target < oldest_step. */
int      pv_ring_step_back(PVViewer* v, uint32_t k_steps);
/* Jump to an exact logical step: restore newest snapshot <= target, then
 * simulate forward deterministically to target (stride>1). Auto-pauses on success.
 * 0 if target > newest_step or target < oldest_step. */
int      pv_ring_jump_to_step(PVViewer* v, uint64_t logical_step);

/* --- Status query --- */
int      pv_ring_get_status(PVViewer* v, PVRingStatus* out); /* 1 = filled; 0 on null args */
```

**`PVRingStatus` POD** (layout-stable, appended to the header like `PVBodyState`; 64 B / 8-aligned; u64 fields first so natural alignment holds):

```c
typedef struct PVRingStatus {
    uint64_t oldest_step;      /* logical step of oldest live snapshot (== cursor if 1 entry) */
    uint64_t newest_step;      /* logical step of newest live snapshot */
    uint64_t cursor_step;      /* current timeline position */
    uint64_t bytes_used;       /* rolling sum of live image bytes */
    uint64_t byte_budget;      /* configured byte cap */
    uint32_t snapshot_count;   /* live entries */
    uint32_t max_snapshots;    /* configured count cap */
    uint32_t effective_max;    /* derived capacity (§2.4) */
    uint32_t dropped_total;    /* cumulative dropped captures since enable/scene load */
    uint32_t stride;           /* configured stride */
    uint32_t enabled;          /* 1 = enabled */
} PVRingStatus;
#ifdef __cplusplus
static_assert(sizeof(PVRingStatus) == 64 && alignof(PVRingStatus) == 8, "…");
#endif
```

### 4.2 Interplay with playing / paused / single_step / time_scale

- **Auto-pause on rewind.** `pv_ring_step_back` and `pv_ring_jump_to_step` set `playing = false` on success and leave it paused. Rationale: resuming playback immediately after a rewind would begin overwriting the restored branch at 60 logical steps/s, destroying the "what-if" window before the user can act. The user resumes explicitly (`pv_set_playing(true)`). Rewind while playing is therefore *allowed* (no error) — it just pauses as part of the operation. (The stricter alternative — reject rewind while playing — is rejected as needlessly hostile to scripted/headless drivers.)
- **`single_step` / `pv_request_step` after rewind** work unchanged: each request advances exactly per the existing single-step path from the restored state, capturing snapshots per §4.3 branch rules — this is the primary interactive "what-if" mechanism.
- **`time_scale` is orthogonal.** It changes how fast logical steps accumulate in wall time; the ring is defined in logical steps only. Rewind by K steps means K × `fixed_dt` seconds of simulated time regardless of the time scale in effect when those steps ran. No rewind operation consults `time_scale`.
- **`paused ≡ !playing`** (headless_cli §3.4 equivalence) is preserved; the ring adds no third transport state. `cursor_step` is the only new notion and is a timeline position, not a play state.

### 4.3 Branch semantics (stepping forward after rewind overwrites the future)

The ring models a single timeline with a cursor:

1. **Normal playback:** `cursor_step == newest_step`; every capture appends.
2. **After rewind:** `cursor_step < newest_step`; snapshots `cursor_step+1 … newest_step` are still present (the "future") and remain restorable — rewinding further or jumping forward within `[oldest, newest]` moves the cursor without destroying anything.
3. **First capture after a rewind** (playing resumed, or single-step requested): all entries strictly newer than the cursor are discarded (§2.5 step 2), and the new snapshot at `cursor_step + 1` overwrites that slot. The old future is gone — **branching is destructive; the ring holds one timeline, not a tree.** This is the documented contract; storing alternate branches is explicitly out of scope (see §8).
4. `pv_ring_jump_to_step(target)` with `cursor < target <= newest` is a *forward move within retained history*: it restores the snapshot at `target` if present (stride 1) or the nearest ≤ target + simulate-forward (stride > 1), and moves the cursor. It does not branch; subsequent capture still truncates from the new cursor.

**Determinism note for `--hash-state`:** the canonical hash path (`step_count = stepOffset + executedSteps`, headless_cli §1.9) is **unchanged** by this spec. `logical_step` is a timeline coordinate, not the hash's `step_count`; the two agree only in never-rewound runs. Any future headless surface for rewind (R3, §7.4) must keep the hash canonical path untouched and use JVSR payload digest comparisons for rewind tests (§7.3).

---

## 5. Determinism contract

### 5.1 Restore exactness

Ring restores go through `pv_state_load_memory`, which runs the full recorder-spec §5 chain — magic, version, header size, Jolt version, payload bounds, **ABI signature hash**, **SHA-256 digest** — all *before* Jolt's `RestoreState` sees any byte. The FD-01d precedent (save@500 → restore → continue 500 == uninterrupted 1000, bit-exact, proven via the file JVSR path with `--step-offset`) covers the identical operation; the memory image is byte-identical to the file image, so the same guarantee transfers. In-process ring images additionally cannot be corrupted in transit (no storage medium), so the digest check is a belt-and-braces invariant assert, not an expected failure path.

Conditions for bit-exact rewind+continue (all already pinned by headless_cli §4.2/§4.3): same binary and build flags (identical `abi_signature_hash`), same `JPH_VERSION_ID`, same `--threads`/`JV_THREADS`, same scene, same `fixed_dt`, frozen solver settings, **body configuration immutable since scene load** (recorder spec §6.4 — Jolt does not serialize friction/restitution/motion quality; `pv_apply_impulse` after a rewind is fine because it is part of the call sequence, but config edits break exactness). Thread-count pinning is unchanged by this spec.

### 5.2 Logical step counter and time scalars

`PVViewer` gains a `uint64_t logical_step` counter. Management rules:

- **Increment:** after each `system->Update` in the accumulator loop (same site as the capture hook), and once per simulate-forward step inside `pv_ring_jump_to_step`.
- **Reset to 0:** by `pv_load_scene` / `pv_reset` / `pv_reset_with_seed` (alongside `ring_clear`).
- **Rewind:** set from the restored entry's `logical_step` metadata (never recomputed by arithmetic).
- **`simTime` restore:** taken from the entry's stored `sim_time` — *not* recomputed as `step × fixed_dt`, because the live value is accumulated by repeated `+= fixed_dt` and float addition is not associative; recomputation would produce a differently-rounded double. The stored value is bit-identical to what the timeline had.
- **`accumulator` restore:** taken from the entry's stored residue (`< fixed_dt` at capture), so the next `pv_step` after a resume fires sub-steps exactly as the original timeline would have. (In `--steps` headless mode the residue cycles deterministically and this is a no-op semantically; in windowed mode it makes rewind faithful mid-accumulator.)
- **Existing pause drift** (`simTime += dt*time_scale` while frozen, current `pv_step` behavior) is out of scope to change and continues to apply after a restore; it never affects physics state or hashes.
- **`--hash-state` / `--step-offset` interplay:** none at the ABI level — the hash's `step_count` remains `stepOffset + executedSteps` computed by `main.cpp`; `logical_step` is internal plus `PVRingStatus` surface. A rewound headless run that wanted hash comparability today would use `--step-offset` to pin `step_count` manually; §7.3's tests compare JVSR payload digests instead, which sidesteps `step_count` entirely.

---

## 6. Failure modes

| # | Failure | Detection | Handling | State after |
|---|---|---|---|---|
| 1 | Snapshot allocation/serialization failure inside `pv_step` (OOM, `SaveState` throws) | `try`/`catch` around the capture body; `pv_state_save_memory` returning 0 | **Never crash, never stall the sim loop.** Drop the snapshot, `dropped_total++`, continue stepping. Do not set `pv_last_error` (transient, would be stale on next successful op); the drop is visible via `PVRingStatus.dropped_total` / `PVStats.ring_dropped`. | Timeline has a gap (missing steps are not restorable); subsequent captures proceed normally |
| 2 | Ring at capacity AND cursor == oldest (cursor protection fires, §2.5 step 3) | push-time check | Drop incoming, `dropped_total++`; rewind anchor preserved | Ring frozen at capacity until cursor moves forward (entry freed) or user rewinds no longer anchors the oldest entry |
| 3 | Restore-time verification failure in `pv_state_load_memory` (theoretically impossible for self-produced in-process images; defensive) | recorder §5 chain rejects **before** `RestoreState` | Rewind returns 0, `pv_last_error` set, **physics state untouched** (nothing was handed to Jolt), cursor unchanged | Identical to pre-call |
| 4 | `RestoreState` returns false *after* verification passed (Jolt rejected the stream) | return value | Recovery: re-restore the pre-rewind cursor snapshot (its image is the state the user just left). If recovery also fails: **disable the ring**, return 0, `pv_last_error` explains; scene state is undefined → user must `pv_reset`. Recovery-failure is a can't-happen absent UB and is treated as fatal-ish (feature off, sim may be inconsistent) | Case A: state = pre-rewind (user safe); Case B: undefined + ring disabled |
| 5 | Rewind target older than oldest snapshot (`k_steps > cursor − oldest`, or `jump_to_step < oldest_step`) | bounds check before any restore | Return 0, `pv_last_error` = "rewound past oldest snapshot (oldest=…)" — **no restart-from-frame-0 fallback** (rejected, §8) | Untouched |
| 6 | Rewind on empty ring / ring disabled | `count == 0` / `enabled == 0` | Return 0, `pv_last_error` set | Untouched |
| 7 | `k_steps == 0` or `stride`/`max_snapshots`/`byte_budget` out of range | ABI arg validation | Return 0 with `pv_last_error`; setters clamp (§4.1) and return 1 | Untouched |
| 8 | Scene load / reset while snapshots exist | `pv_load_scene` / `pv_reset` / `pv_reset_with_seed` hooks | `ring_clear()` — images freed (different scene/epoch snapshots are semantically invalid even though they'd pass integrity checks), `logical_step = 0`, step-0 snapshot captured if enabled. `enabled` flag persists; `dropped_total` resets (per-scene stat) | Empty ring at step 0 |
| 9 | **Ring disabled** | capture-site gate `if (ring.enabled)` | **Zero snapshot cost when disabled**: one not-taken branch at the hook site per logical step; no allocation, no serialization, no SHA-256, no clock reads. Disabled is the default; `--benchmark` and FD gates are unaffected unless the ring is explicitly enabled | Baseline behavior, bit-identical stepping |
| 10 | Byte budget below one image (`byte_budget < S1`) | §2.4 clamp + rolling guard floor of 1 entry | Ring degenerates to cursor-only: captures drop (counted) once the single live entry is the cursor | Rewind becomes a no-op; reported via `effective_max == 2` floor and `dropped_total` growth |

---

## 7. Telemetry, verification plan, and implementation slices

### 7.1 `PVStats` additions (append-only, ABI-breaking care)

`PVStats` is a 4-aligned POD consumed by `tests/abi_smoke.c`. **Only `uint32_t` fields are appended at the end** (appending `uint64_t` would raise `alignof(PVStats)` 4 → 8 and silently re-layout the struct for C consumers — that is the specific ABI break this rule avoids):

```c
    /* === Timeline ring counters (appended; alignment stays 4; see
     * docs/timeline_replay.md §7.1). Full detail: pv_ring_get_status(). */
    uint32_t ring_snapshots;    /* live entries */
    uint32_t ring_dropped;      /* cumulative drops since enable/scene load */
    uint32_t ring_effective_max;/* derived capacity, 0 when disabled */
    uint32_t ring_stride;       /* configured stride */
```

Existing fields are untouched; the struct grows 72 → 88 B and recompiling consumers is required (same additive pattern as `PVBodyState`). Full status (oldest/newest/cursor steps, byte usage) lives in the separate `PVRingStatus` POD (§4.1), which is a fresh type and carries the u64 fields with explicit `static_assert` on size/alignment.

### 7.2 Verification plan

All tests drive the `pv_*` C ABI directly (extending the `tests/` harness pattern; Gate A/B/C apply to every slice).

**T1 — rewind equality (the core FD-01-style proof).** In one process: `--scene BoxStack`, ring enabled (cap 600, stride 1), step 1000 logical steps → `pv_ring_step_back(500)` → fresh `pv_state_save_memory` image → **payload SHA-256 == payload SHA-256 of a separate uninterrupted 500-step run's final image** (compare payload digests, or whole images: headers are identical for the same build). Then continue 500 logical steps → image digest == uninterrupted 1000-step image digest. Both equalities byte-exact, zero tolerance, per FD-01's precedent.

**T2 — memory growth bound.** 10,000 logical steps, `byte_budget = 16 MiB`, every scene class: assert via `pv_ring_get_status` that `bytes_used ≤ byte_budget` and `snapshot_count ≤ effective_max` at all sampled points; process RSS (sampled from `/proc/self/status` VmRSS at steps 1000/5000/10000) plateaus (bounded variance, no monotone growth). ASan build: zero findings (Gate B) — proves images are freed on eviction/clear, no leaks.

**T3 — stride simulate-forward exactness.** `stride = 10`, step 1000, `pv_ring_jump_to_step(777)` → image digest == uninterrupted 777-step image digest (restore of snapshot 770 + 7 deterministic forward steps).

**T4 — branch overwrite semantics.** Step 1000, rewind 500, single-step forward 100 → assert: cursor == 600, entries strictly increasing, exactly the entries 500..600 live (old 601..1000 discarded), `snapshot_count` coherent, next capture lands at 601.

**T5 — disabled-overhead equivalence.** Ring disabled stepping == baseline stepping: 1000-step image digest equals a ring-on 1000-step digest (proves capture, being `const`, never perturbs state) and `effective_max == 0`.

**T6 — degradation without crash.** `byte_budget = 128 KiB` (below one SoftBody/BoxStack image): stepping completes, no crash, `dropped_total > 0` reported, rewind returns 0 with `pv_last_error`. Rewind past oldest → 0, state untouched (T1's images verify by hash before/after the failed call).

Exact commands (per repo conventions):

```
cmake -S /home/cam/jolt_viewer -B build -DCMAKE_BUILD_TYPE=Debug && cmake --build build -j$(nproc)   # 0 warnings (Gate A)
cmake --build build 2>&1 | grep -iE 'warning|error' | wc -l    # 0
./build/jolt_viewer --headless --scene BoxStack --steps 120     # exit 0 (ring default-off, unchanged)
# ring test binary (tests/, ASan build): T1–T6 pass; ASan/UBSan zero findings (Gate B)
```

Gate E note: soak runs (≥1000 frames/scene) should be executed once with ring enabled to exercise eviction paths at depth.

### 7.3 Implementation slices (ordered, with file ownership)

**R1 — memory ring core** (`src/PhysicsViewer.cpp`, `include/PhysicsViewer/PhysicsViewer.h`).
`RingEntry`/`StateRing` internal structures; capture/serialize body (wrapping the existing `pv_state_save_memory` implementation); clear/evict/branch-truncate/cursor-protection logic; `PVViewer` members (`logical_step`, ring); `PVStats` appended counters (§7.1); step-0 capture on scene load/reset paths; `enabled = false` default; capture-site gate stubbed (hook not yet wired). No transport ABI yet.
*Verification:* Gate A (0 warnings Debug+Release) and Gate B (ASan, every scene, ring code compiled-in but inert) — functional tests land with R2's hook.

**R2 — transport ABI + accumulator hook** (`src/PhysicsViewer/PhysicsViewer.cpp`, `include/PhysicsViewer/PhysicsViewer.h`, new `tests/ring_abi_test.cpp` + `tests/run_abi_smoke.sh` extension, both owned by this stream).
Hook wired immediately after `system->Update` in the `pv_step` accumulator loop (after `logical_step++`); `pv_ring_*` ABI + `PVRingStatus`; rewind/jump/auto-pause/branch semantics; failure handling (§6); tests T1–T6.
*Verification:* full §7.2 command set + Gates A/B; T1/T3 digest equality is the Gate D-adjacent evidence for the ring (FD-01 remains the owning gate for save/restore itself).

**R3 — ImGui/headless surface — DEFERRED, dependency note only.**
Timeline scrubber (oldest↔newest markers, cursor drag → `pv_ring_jump_to_step`), rewind button (→ `pv_ring_step_back`), ring enable toggle + stride/budget fields in the overlay; optional headless `--rewind N` flag if a scripted use case emerges (must not touch the `--hash-state` canonical path, §4.3). **No files are owned by this spec**; R3 is the Phase 7 UI slice and depends only on R2's ABI. Listed here so the dependency is on record.

---

## 8. Alternatives considered

1. **File-based JVSR snapshots (one `.jvsr` per step).** Rejected: disk I/O latency (ms-scale per step) breaks interactive rewind and the `pv_step` frame budget; disk churn for a strictly in-process feature; no integrity benefit (SHA-256 works identically over a memory image). Files remain the *export* path — a ring entry is byte-identical to a `.jvsr` file, so dumping any slot for debugging is free.
2. **Direct `JPH::StateRecorderImpl` reuse vs JVSR memory images.** Chose JVSR images. Reusing live `StateRecorderImpl` objects would skip serialization, but: (a) the load path would bypass the proven §5 verification chain unless re-implemented (FD-13E evidence lives on the JVSR path); (b) each live recorder holds a growing `std::stringstream` that must be `Rewind()`-managed correctly across many slots — error-prone; (c) images are inspectable/dumpable and identical to the file format, one representation everywhere. The SHA-256 cost per capture (~8 KB payload ≈ tens of µs) is negligible at 60 Hz. (Hybrid — raw payload bytes without the JVSR header — rejected for the same single-representation reason; the 56-byte header is noise.)
3. **Full-state copy via body snapshots (`pv_get_body_state` array).** Rejected: captures positions/rotations/velocities/active flags only — **contacts, constraints, solver warm-start state, soft-body vertex state, and island bookkeeping are missing**, so restores would not be bit-exact and FD-01-style equality would fail. Only `StateRecorder(All, nullptr)` captures the complete restorable state (recorder spec §6.3: validation requires exactly this combination).
4. **Restart-from-frame-0 fallback when the target predates the oldest snapshot** (recorder spec §6.2's `replay_to` fallback). Rejected for the interactive ring: O(n) re-simulation latency grows with history and provides a silently different UX (seconds of hitching vs a clean error). The ring returns 0 + `pv_last_error` and leaves state untouched (§6 row 5). The fallback remains valid for any future offline "render step N" tool that can afford the cost.
5. **Branch tree instead of destructive overwrite.** Rejected for v1: multi-branch history multiplies memory and complicates the ABI (branch handles) for a niche feature. The destructive single-timeline rule (§4.3) is simple, predictable, and cheap; a future extension can layer branches on top of the same entry format.

---

## 9. Open questions

1. **SoftBody measured size.** The ~15–30 KB/image estimate (§2.3) must be replaced with a measurement at R1 bring-up; if it exceeds ~100 KB, the default `byte_budget` (64 MiB) still holds via adaptive derivation, but the doc's headroom claims should be updated.
2. **Capture cost ceiling.** `SaveState(All)` cost scales with body/contact/soft-vertex count. If any scene class shows capture cost > ~10% of a 16.7 ms frame budget, the default stride for that class (or a capture-time budget check with stride auto-bump) needs a rule. Measure in R2's T2 run.
3. **`--rewind` headless flag.** Whether R3 needs a scripted rewind at all, and if so how it reports (payload digest line vs reusing `--hash-state` with an explicit `--step-offset`). Canonical-hash purity (§4.3) currently argues for a separate `RING_HASH`-style output; undecided.
4. **`dropped_total` persistence.** Currently reset on scene load (per-scene stat). Alternatively keep it cumulative-since-enable for long-run diagnostics; decide when the ImGui surface (R3) shows it.
5. **Rewind during playing at high `time_scale`.** Auto-pause (§4.2) makes this well-defined, but capture density at `time_scale > 1` (multiple logical steps per rendered frame) means the UI scrubber granularity may feel coarse; UI concern only, R3.
6. **Concurrent capture off the physics thread.** This spec assumes all capture/restore on the physics thread (the existing save/load assumption, recorder spec §10.5). If a future UI wants snapshot scrubbing without freezing `pv_step`, a double-buffer/copy-on-restore scheme is needed — out of scope, noted.

---

*End of specification. This file changes no code, header, build file, script, or other document.*

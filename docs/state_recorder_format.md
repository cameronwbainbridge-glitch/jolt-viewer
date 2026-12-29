# StateRecorder Save/Load Format — ABI-Signed, SHA-256-Verified

**Scope:** `docs/state_recorder_format.md` only. This is a design/implementation specification; it introduces no source changes.

**Target:** jolt_viewer built against Jolt Physics v5.7.0.

**Status:** proposed (not yet implemented).

---

## 1. Purpose and scope

jolt_viewer must be able to save the complete state of a `JPH::PhysicsSystem` to a portable file, verify its integrity and ABI compatibility on load, and restore it. This spec defines:

- the on-disk binary file layout (header + signed payload),
- the save sequence using `JPH::StateRecorderImpl`,
- the load/verify sequence with every rejection condition,
- in-memory ring-buffer timeline replay notes (multi-part/`SetIsLastPart` gotchas, validation incompatibility),
- proposed C ABI additions to the `pv_*` API (names + signatures only),
- the Gate D determinism test (step-500 save/restore vs uninterrupted 1000 steps),
- a failure-modes table.

No existing file is modified by this spec.

---

## 2. Requirements (house rules)

These are non-negotiable and must be reflected in the implementation:

1. **SI units everywhere** — positions, velocities, impulses, time (seconds) all use SI units. No unit conversions at the save/load boundary.
2. **SHA-256 over the payload** — every saved file carries a SHA-256 digest of the payload bytes; load must verify it before Jolt sees any bytes.
3. **Reject on magic/version/ABI mismatch, truncation, or checksum mismatch BEFORE `RestoreState` sees any bytes.** Jolt's `RestoreState` is never called on a buffer that has failed any header/digest check.
4. **Never weaken tolerances or suppress warnings** — builds must remain warning-free (`-Wall -Wextra -Wpedantic`, warnings-as-errors).
5. **Single part per file** — each file is a complete, self-contained, final part (`SetIsLastPart(true)`). Multi-part splitting is out of scope for this file format.

---

## 3. Binary file layout

### 3.1 Header table

The file is a fixed-size header immediately followed by the raw payload bytes. All integers are little-endian. Multi-byte fields are written/read as raw little-endian bytes (no reliance on struct packing/padding).

| Offset | Field | Type | Size | Meaning |
|---:|---|---|---:|---|
| 0 | `magic` | `char[4]` | 4 | File magic. Always the four ASCII bytes `"JVSR"` (Jolt Viewer State Recorder). |
| 4 | `format_version` | `uint16_t` | 2 | Format version of this layout. Value `1` for this spec. |
| 6 | `header_size` | `uint16_t` | 2 | Total header size in bytes. Value `56` for this spec (allows future backward-compatible extension). |
| 8 | `jolt_version_id` | `uint32_t` | 4 | `JPH_VERSION_ID` of the library that wrote the file (`50700` for v5.7.0). |
| 12 | `abi_signature_hash` | `uint32_t` | 4 | Hash of the ABI flags (see §3.2). Detects ABI-incompatible builds. |
| 16 | `payload_length` | `uint64_t` | 8 | Number of payload bytes that follow the header. |
| 24 | `sha256` | `uint8_t[32]` | 32 | SHA-256 digest over the payload bytes only (§3.3). |
| 56 | `payload` | `uint8_t[]` | `payload_length` | Raw bytes from `StateRecorderImpl::GetData()` / `GetDataSize()`. |

**Total fixed header size: 56 bytes.**

### 3.2 ABI signature hash

`abi_signature_hash` is a 32-bit FNV-1a hash over a canonical ABI descriptor string, recomputed at load and compared to the stored value. The descriptor must include every Jolt ABI flag that changes the binary state layout:

```
"OLB=<n>;DP=<d>;DR=<r>;PE=<p>;OS=<o>;TS=<t>;CPD=<c>"
```

| Token | Source | Meaning |
|---|---|---|
| `OLB` | `JPH_OBJECT_LAYER_BITS` | number of object-layer bits |
| `DP` | `JPH_DOUBLE_PRECISION` | 0/1 — double-precision math |
| `DR` | `JPH_DEBUG_RENDERER` | 0/1 — debug renderer enabled |
| `PE` | `JPH_PROFILE_ENABLED` | 0/1 — profiling enabled |
| `OS` | `JPH_OBJECT_STREAM` | 0/1 — object stream / reflection enabled |
| `TS` | `JPH_TRACK_SIMULATION_STATS` | 0/1 — simulation-stat tracking |
| `CPD` | `JPH_CROSS_PLATFORM_DETERMINISTIC` | 0/1 — cross-platform deterministic mode (optional, include if defined) |

`JPH_VERSION_ID` is intentionally **not** part of this hash; it is stored in its own header field (`jolt_version_id`) and compared independently.

A mismatch on `abi_signature_hash` or `jolt_version_id` means the reading library was compiled with different ABI settings than the writing library, and the file **must** be rejected before `RestoreState`.

### 3.3 SHA-256 coverage

- Digest input: exactly the `payload_length` payload bytes (the raw `StateRecorderImpl` stream contents).
- Digest output: 32 bytes stored at header offset 24.
- Coverage is **payload only**, not the header. The header fields are validated independently (§5).
- The digest is computed at save time and verified at load time **before** the payload is handed to Jolt.

---

## 4. Save sequence (pseudocode)

This runs on the viewer's physics thread while the simulation is paused/quiescent. The file is written atomically (temp file + rename) so a crash never leaves a partially written file in place.

```
function state_recorder_save(viewer, path) -> bool
    physics = viewer->physics_system          // JPH::PhysicsSystem*

    // Preconditions (assert / early-return false if violated)
    assert(physics != null)
    assert(viewer->is_paused())               // callers must pause before saving

    // 1. Build a fresh, single-part, non-validating recorder.
    //    Validation mode is for in-process determinism checks only (§6); it is
    //    disabled for file saves.
    recorder = JPH::StateRecorderImpl()
    recorder.SetValidating(false)
    recorder.SetIsLastPart(true)              // one complete part per file

    // 2. Save the FULL state. Filter == nullptr means every body/contact/
    //    constraint is saved (required: validation only works with All + nullptr).
    physics.SaveState(recorder,
                      JPH::EStateRecorderState::All,
                      nullptr)

    // 3. Extract the raw payload bytes.
    payload      = recorder.GetData()         // std::string (binary-safe)
    payload_size = recorder.GetDataSize()     // size_t, == payload.size()

    // 4. Compute SHA-256 over the payload.
    digest[32] = SHA256(payload, payload_size)

    // 5. Compute the ABI signature hash from this build's flags.
    abi_hash = abi_signature_hash()           // §3.2

    // 6. Assemble the header (little-endian, raw bytes).
    header.magic             = "JVSR"
    header.format_version    = 1
    header.header_size       = 56
    header.jolt_version_id   = JPH_VERSION_ID // 50700 for v5.7.0
    header.abi_signature_hash= abi_hash
    header.payload_length    = payload_size
    memcpy(header.sha256, digest, 32)

    // 7. Write atomically: header then payload to a temp file in the same dir,
    //    then rename temp -> path. On failure, remove temp and return false.
    ok = write_file_atomic(path, header_bytes(56), payload, payload_size)
    return ok
```

Notes:

- `PhysicsSystem::SaveState` is `const`; it does not mutate the simulation.
- Body configuration (friction, restitution, motion quality, etc.) is **not** saved by Jolt (`StateRecorder` docs). Callers that need exact restore must persist body config separately (see §6 ring-buffer notes).
- `GetDataSize()` uses `tellp()` on the underlying `stringstream`; it reflects the number of bytes written.

---

## 5. Load/verify sequence (pseudocode)

Every rejection condition is checked **before** `RestoreState` is called. On any rejection, return `false` and set `pv_last_error`; the physics system is left untouched.

```
function state_recorder_load(viewer, path) -> bool
    physics = viewer->physics_system
    assert(physics != null)

    // 1. Read the entire file into memory.
    file_bytes = read_file(path)              // byte vector, may be empty
    if file_bytes.size() < HEADER_SIZE (56):
        reject("truncated: file smaller than header")

    // 2. Parse and validate the header field by field, bounds-checking each read.
    magic = file_bytes[0:4]
    if magic != "JVSR":
        reject("bad magic: not a JVSR state file")

    format_version = read_u16le(file_bytes, 4)
    if format_version != 1:
        reject("unsupported format version: %u", format_version)

    header_size = read_u16le(file_bytes, 6)
    if header_size < 56:
        reject("header_size too small: %u", header_size)
    if file_bytes.size() < header_size:
        reject("truncated: file smaller than declared header_size")

    jolt_version_id = read_u32le(file_bytes, 8)
    if jolt_version_id != JPH_VERSION_ID:
        reject("Jolt version mismatch: file=%u, build=%u",
               jolt_version_id, JPH_VERSION_ID)

    abi_hash_stored = read_u32le(file_bytes, 12)
    payload_length  = read_u64le(file_bytes, 16)

    // Sanity bounds on payload_length (guard against absurd / overflow values).
    if payload_length == 0:
        reject("empty payload")
    if header_size + payload_length > file_bytes.size():
        reject("truncated: payload length %llu exceeds remaining %llu bytes",
               payload_length, file_bytes.size() - header_size)
    if header_size + payload_length overflows uint64:
        reject("payload length overflow")

    // 3. Verify ABI signature hash BEFORE touching Jolt.
    abi_hash_computed = abi_signature_hash()    // §3.2, this build's flags
    if abi_hash_computed != abi_hash_stored:
        reject("ABI signature hash mismatch: file=%08x, build=%08x",
               abi_hash_stored, abi_hash_computed)

    // 4. Verify SHA-256 over the payload BEFORE Jolt sees any bytes.
    payload = file_bytes[header_size : header_size + payload_length]
    digest_computed[32] = SHA256(payload, payload_length)
    memcpy(digest_stored, file_bytes + 24, 32)
    if memcmp(digest_computed, digest_stored, 32) != 0:
        reject("checksum mismatch: SHA-256 digest does not match stored digest")

    // 5. Only now feed the verified payload to Jolt.
    recorder = JPH::StateRecorderImpl()
    recorder.WriteBytes(payload.data(), payload_length)  // append to stream
    recorder.Rewind()                                    // REQUIRED: reset get pos to 0
    //    RestoreState reads from the current get position; without Rewind() it
    //    would start at end-of-stream and read nothing / fail.

    // 6. Restore full state. Filter == nullptr to match the full-state save.
    ok = physics.RestoreState(recorder, nullptr)
    if !ok:
        reject("RestoreState returned false (Jolt rejected the stream)")

    return true
```

### 5.1 Rejection conditions (complete list)

| # | Condition | Checked at | Rejection message | `RestoreState` reached? |
|---|---|---|---|---|
| 1 | File smaller than 56-byte header | step 1 | truncated header | No |
| 2 | `magic != "JVSR"` | step 2 | bad magic | No |
| 3 | `format_version != 1` | step 2 | unsupported format version | No |
| 4 | `header_size < 56` | step 2 | header too small | No |
| 5 | File smaller than declared `header_size` | step 2 | truncated header | No |
| 6 | `jolt_version_id != JPH_VERSION_ID` | step 2 | Jolt version mismatch | No |
| 7 | `payload_length == 0` | step 3 | empty payload | No |
| 8 | `header_size + payload_length` > file size | step 3 | truncated payload | No |
| 9 | `header_size + payload_length` overflows | step 3 | payload length overflow | No |
| 10 | `abi_signature_hash` mismatch | step 3 | ABI mismatch | No |
| 11 | SHA-256 digest mismatch | step 4 | checksum mismatch | No |
| 12 | `RestoreState` returns `false` | step 6 | restore failed | Yes (but failed) |

Conditions 1–11 are "hard rejections": the file is never handed to Jolt. Condition 12 is the only case where Jolt's `RestoreState` runs, and only after all integrity/ABI checks pass.

### 5.2 Ordering guarantee

The sequence enforces: **magic → version → header size → Jolt version → payload bounds → ABI hash → SHA-256 → `Rewind()` → `RestoreState`**. A failure at any earlier step short-circuits; later steps are not attempted.

---

## 6. In-memory ring-buffer timeline replay notes

For timeline replay (rewind to an earlier frame, then re-step forward), jolt_viewer keeps an in-memory ring buffer of recent state snapshots rather than re-simulating from frame 0.

### 6.1 Snapshot representation

Each ring-buffer slot holds either:

- a `JPH::StateRecorderImpl` (in memory), or
- its serialized byte form (`GetData()` + `GetDataSize()`) — i.e. the same `payload` bytes as §4 without the JVSR wrapper.

Snapshots are pushed after every physics step; the oldest slot is evicted when the buffer is full.

### 6.2 Replay algorithm

```
function replay_to(viewer, target_step)
    slot = ring_buffer.find_latest_slot_at_or_before(target_step)
    if slot == null:
        restart from frame 0 and step to target_step   // fallback
    else
        physics.RestoreState(slot.recorder_or_buffer, nullptr)  // after Rewind
        for i = (slot.step + 1) .. target_step:
            physics.Step(...)   // re-step forward to target
```

### 6.3 Multi-part / `SetIsLastPart` gotchas

- **This file format is single-part only.** Every saved file/snapshot sets `SetIsLastPart(true)`. Multi-part saving (`SetIsLastPart(false)` for intermediate parts) is not used.
- Jolt requires that when restoring multiple parts, **only the last part** has `IsLastPart == true`, and that parts contain **disjoint sets of bodies, constraints, and contacts** (achieved via `StateRecorderFilter`). Restoring the same contact twice is undefined behavior.
- **Validation is incompatible with multi-part restore.** `SetValidating(true)` only works with `EStateRecorderState::All` and `filter == nullptr`, and cannot be combined with restoring a simulation state in multiple parts. Ring-buffer replay that relies on validation must therefore be single-part/full-state only.
- Because the ring buffer uses full-state snapshots (`All`, `filter == nullptr`), validation compatibility is preserved; no multi-part logic is needed.

### 6.4 Critical gotcha: body configuration is NOT saved

`PhysicsSystem::SaveState` saves runtime state only. Per-body **configuration** (friction, restitution, motion quality, etc.) is explicitly **not** saved. Consequence for ring-buffer replay:

- If body config changes between the moment a snapshot was taken and the moment it is restored, the restored simulation will not reproduce the original trajectory.
- **Requirement:** either (a) body config is immutable after scene load, or (b) the ring buffer stores a parallel per-body config snapshot and reapplies it after `RestoreState`. This must be documented where the ring buffer is implemented; it is out of scope for this file-format spec.

### 6.5 In-memory buffer size

A bounded ring (e.g. 60–300 slots depending on state size) is recommended; each slot may be large (full rigid-body + contact + constraint state). Memory usage should be tracked against Gate B (sanitizers, no leaks).

---

## 7. Proposed C ABI additions to `pv_*` API

Names and signatures **only** — no implementation. These would be added to `include/PhysicsViewer/PhysicsViewer.h` inside the existing `extern "C"` block.

```c
/* --- State save/load (file-based) ---
 * Returns 1 on success, 0 on failure. On failure, pv_last_error() carries
 * a human-readable description of the rejection condition (§5.1).
 * The simulation should be paused before calling pv_state_save / pv_state_load.
 */
int pv_state_save(PVViewer* viewer, const char* path);
int pv_state_load(PVViewer* viewer, const char* path);

/* --- State save/load (in-memory, for ring-buffer timeline replay) ---
 * out_buffer is caller-owned; out_written receives the number of bytes
 * written (the JVSR header + payload, i.e. a complete single-part file image
 * that can be passed directly to pv_state_load_memory or written to disk).
 * pv_state_load_memory accepts either a in-memory image or the raw bytes of
 * a .jvsr file.
 */
int pv_state_save_memory(PVViewer* viewer,
                         uint8_t* out_buffer,
                         uint32_t out_buffer_size,
                         uint32_t* out_written);
int pv_state_load_memory(PVViewer* viewer,
                         const uint8_t* buffer,
                         uint32_t buffer_size);
```

Design notes:

- File-based functions use the `.jvsr` extension by convention; the extension is not enforced.
- The in-memory image produced by `pv_state_save_memory` is byte-identical to what `pv_state_save` writes to disk, so a memory buffer can be round-tripped through a file without re-serialization.
- All four functions perform the full §5 verification chain on load; `pv_state_save_memory` performs the full §4 save chain.
- `pv_last_error()` (already present in the ABI) is the error channel; no new error-type enum is introduced by this spec.

---

## 8. Gate D determinism test

**Gate D — Physics Fidelity** already covers settling, tunneling, constraints, soft body. This spec adds the determinism sub-test that Gate D/E reference for save/restore.

### 8.1 Test procedure

Build and run with **identical Jolt flags** (in particular `JPH_DOUBLE_PRECISION`, `JPH_CROSS_PLATFORM_DETERMINISTIC`, `JPH_OBJECT_LAYER_BITS`, etc.) so the ABI signature hash matches across runs.

**Run A — uninterrupted baseline:**
```
step 1..1000  (dt fixed, scene fixed, no save/restore)
H1000 = hash(PhysicsSystem final state)   // e.g. SHA-256 of a fresh StateRecorderImpl save
```

**Run B — save/restore at step 500:**
```
step 1..500
snapshot = pv_state_save_memory(viewer)          // or StateRecorderImpl save
// (fresh process or fresh PhysicsSystem, same scene build)
pv_state_load_memory(viewer, snapshot)           // restore at step 500
step 501..1000                                   // re-step 500 more steps
H500+500 = hash(PhysicsSystem final state)
```

### 8.2 Pass criteria

1. `H1000 == H500+500` — bit-identical final state hashes (exact match; **no tolerance**).
2. The state at step 500 in Run B, immediately after `pv_state_load_memory`, must equal the state at step 500 in Run A. Compare via `StateRecorderImpl::IsEqual` or by hashing a fresh save at that point — exact byte match required.
3. `pv_state_load_memory` returns 1 with no `pv_last_error` message.
4. The test must pass on Debug, Release, and ReleaseASAN builds; sanitizers must report zero issues (Gate B).

### 8.3 Failure handling

If any criterion fails, Gate D does not pass. Do not weaken tolerances, skip the comparison, or suppress warnings to make it pass. Investigate sources of nondeterminism (unordered containers, thread scheduling, FMA differences, body config not restored) before retrying.

---

## 9. Failure modes table

| Failure mode | How it is detected | Where rejected | Result |
|---|---|---|---|
| Corrupted / wrong file type | `magic != "JVSR"` | §5 step 2 | Hard reject, no Jolt call |
| Newer/older format | `format_version != 1` | §5 step 2 | Hard reject |
| Truncated file (header) | size < 56 or size < `header_size` | §5 steps 1–2 | Hard reject |
| Jolt version mismatch | `jolt_version_id != JPH_VERSION_ID` | §5 step 2 | Hard reject |
| ABI mismatch (different build flags) | `abi_signature_hash` mismatch | §5 step 3 | Hard reject |
| Truncated payload | `header_size + payload_length` > file size | §5 step 3 | Hard reject |
| Empty payload | `payload_length == 0` | §5 step 3 | Hard reject |
| Payload length overflow | `header_size + payload_length` overflows | §5 step 3 | Hard reject |
| Checksum mismatch | SHA-256 digest mismatch | §5 step 4 | Hard reject |
| `RestoreState` failure | returns `false` | §5 step 6 | Reject after Jolt call |
| Validation + multi-part misuse | `SetValidating(true)` with parts/filter | n/a (by design) | Prevented at API boundary |
| Body config not restored | config changed since snapshot | §6.4 (documented) | Logical divergence, not a file error |

---

## 10. Open questions

1. **Body configuration persistence:** Jolt does not save friction/restitution/motion quality. Should the ring buffer (and `pv_state_*`) store and reapply per-body config, or is body config treated as immutable after scene load? Decision needed before implementing timeline replay (§6.4).
2. **Hash function for `abi_signature_hash`:** FNV-1a 32-bit is proposed. Any preference for CRC32 or a simple bit-packed flag mask instead?
3. **Ring-buffer capacity:** Default number of slots and per-slot memory budget to be set against Gate B (ASan leak-free) limits.
4. **File extension:** `.jvsr` proposed by convention; not enforced. Confirm or choose another.
5. **Threading model:** Save/load assumed to run on the physics thread with the simulation paused. Confirm there is no cross-thread save/load requirement that would need locking around `PhysicsSystem::SaveState`/`RestoreState`.
6. **`pv_last_error` message format:** Free-form string proposed; should error codes be added alongside for programmatic handling?

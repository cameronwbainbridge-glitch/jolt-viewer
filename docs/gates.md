# Release Gates (Gate A–E)

Every atomic feature slice must pass all gates before the next feature starts. Hard prohibitions: never weaken acceptance criteria or tolerances, never suppress warnings, never skip gates. Feature N must pass 100% before Feature N+1 starts.

## Gate Definitions

- **Gate A — Zero-Warning Build**: clean Debug + Release rebuild with `-Wall -Wextra -Wpedantic` completes with 0 compiler warnings and 0 errors.
- **Gate B — Sanitizers Clean**: ASan+UBSan build runs every scene headless with zero sanitizer reports (no leaks, no UB, no errors).
- **Gate C — Vulkan Validation 0/0**: every scene runs headless (Lavapipe) with `VK_LAYER_KHRONOS_validation` enabled, ending with 0 errors and 0 warnings, including clean shutdown/teardown.
- **Gate D — Physics Fidelity**: physics fidelity suite passes (stacks settle stable, nothing tunnels through ground, constraints hold, soft body stays above floor).
- **Gate E — Determinism & Soak**: state hashes stable across runs (same binary + inputs → same hash); soak runs (≥1000 frames per scene) complete without crash or leak.

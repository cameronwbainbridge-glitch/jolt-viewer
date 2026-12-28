# ABI smoke test

Plain C11 program exercising the public C ABI in `include/PhysicsViewer/PhysicsViewer.h`
against `libPhysicsViewer.a` (no C++ headers).

## Run

```sh
tests/run_abi_smoke.sh            # uses build/
tests/run_abi_smoke.sh --build build-release
```

Uses lavapipe (`VK_ICD_FILENAMES=...lvp_icd.json`), no network.

## CMake snippet (suggestion only — not applied)

```cmake
# add to CMakeLists.txt (tests not currently wired)
add_executable(abi_smoke tests/abi_smoke.c)
target_include_directories(abi_smoke PRIVATE ${CMAKE_SOURCE_DIR}/include)
target_link_libraries(abi_smoke PRIVATE PhysicsViewer imgui Vulkan::Vulkan glfw)
add_test(NAME abi_smoke COMMAND abi_smoke)
```

## Status / known gaps

- `pv_create` is a stub returning a plain struct; no renderer/physics init.
- `pv_step`, `pv_get_body_count`, `pv_get_body_snapshots`, `pv_get_stats` are stubs returning 0/empty.
- Header declares `pv_raycast`/`pv_camera_orbit` with different signatures than the current
  implementation in `src/PhysicsViewer.cpp` (link succeeds by symbol name but ABI mismatch).
- No `pv_dump_png` / headless config in the ABI yet (impl_plan.md section 2 gaps); PNG dump skipped.
- Body-count sanity check currently FAILs because stub returns 0.

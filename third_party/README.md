# third_party

Vendored, dependency-free PNG I/O for the viewer's headless RGBA readback.

## Files

- `stb_image_write.h` — stb single-header PNG writer (nothings/stb, master).
- `stb_image.h` — stb single-header image reader (for tests/round-trips).
- `stb_image_write_impl.cpp` — the one translation unit defining `STB_IMAGE_WRITE_IMPLEMENTATION`.
- `stb_impl_example.c` — minimal usage example.
- `README.md` — this file.

## Provenance

Fetched from `https://raw.githubusercontent.com/nothings/stb/master/` (stb master, as of fetch date 2026-12-28).

## License

Public domain / MIT (per header). See headers for full license text.

## CMake snippet (for build owner)

```cmake
add_library(stb_png STATIC third_party/stb_image_write_impl.cpp)
target_include_directories(stb_png PUBLIC ${CMAKE_SOURCE_DIR}/third_party)
target_link_libraries(PhysicsViewer PRIVATE stb_png)
```

Include dir for the viewer: `${CMAKE_SOURCE_DIR}/third_party`.

## SHA256

- stb_image_write.h: `5d89edc8bffd848f3e138b2a1dbec67aadbed591894bde16ade7c83dc233af9b`
- stb_image.h: `dfc2aadda6295f67f677587773f25e5bf8c8ad427ed0db7c518525c91e72e020`

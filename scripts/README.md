# jolt_viewer verification scripts

Run from anywhere; repo root resolved from script dir.

- `env_check.sh` — check toolchain/Vulkan.
- `png_check.py <file.png> [--min-stddev F] [--min-coverage F] [--expect-size WxH]`
- `run_scenes.sh [--bin path] [--frames N] [--out dir] [--scenes "a b c"]`
- `check_validation.py <log...>`
- `verify_all.sh [--skip-build] [--only <step>]`

Env vars: `PV_SCENES` not used (pass --scenes). `VK_ICD_FILENAMES`, `VK_INSTANCE_LAYERS` set by run_scenes.sh.

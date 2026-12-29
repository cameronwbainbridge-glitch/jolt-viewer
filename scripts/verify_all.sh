#!/usr/bin/env bash
set -uo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT="$(dirname "$SCRIPT_DIR")"

SKIP_BUILD=0
ONLY=""
while [[ $# -gt 0 ]]; do
    case "$1" in
        --skip-build) SKIP_BUILD=1; shift ;;
        --only) ONLY="$2"; shift 2 ;;
        *) echo "unknown arg $1"; exit 2 ;;
    esac
done

declare -A RESULTS
OVERALL=0

run_step() {
    local name="$1"; shift
    if [ -n "$ONLY" ] && [ "$ONLY" != "$name" ]; then RESULTS["$name"]="SKIPPED"; return 0; fi
    echo "########## STEP: $name ##########"
    if "$@"; then
        echo "RESULT[$name]=PASS"; RESULTS["$name"]="PASS"
    else
        echo "RESULT[$name]=FAIL"; RESULTS["$name"]="FAIL"; OVERALL=1
    fi
}

step_env() { "$SCRIPT_DIR/env_check.sh"; }

step_debug_build() {
    [ "$SKIP_BUILD" -eq 1 ] && { echo "skip"; return 0; }
    rm -rf "$ROOT/build"
    cmake -S "$ROOT" -B "$ROOT/build" -DCMAKE_BUILD_TYPE=Debug && cmake --build "$ROOT/build" -j"$(nproc)"
}

step_release_build() {
    [ "$SKIP_BUILD" -eq 1 ] && { echo "skip"; return 0; }
    rm -rf "$ROOT/build-release"
    cmake -S "$ROOT" -B "$ROOT/build-release" -DCMAKE_BUILD_TYPE=Release && cmake --build "$ROOT/build-release" -j"$(nproc)"
}

step_run_scenes() {
    "$SCRIPT_DIR/run_scenes.sh" --bin "$ROOT/build/jolt_viewer" --frames 120
}

step_determinism() {
    local d1 d2
    d1="$(mktemp -d /tmp/opencode/det1.XXXXXX)"
    d2="$(mktemp -d /tmp/opencode/det2.XXXXXX)"
    if [ ! -x "$ROOT/build/jolt_viewer" ]; then echo "no binary"; return 1; fi
    export VK_ICD_FILENAMES=/usr/share/vulkan/icd.d/lvp_icd.json
    "$ROOT/build/jolt_viewer" --headless --frames 5 --scene MixedPrimitives --dump-png "$d1/scene1.png" >/dev/null 2>&1
    "$ROOT/build/jolt_viewer" --headless --frames 5 --scene MixedPrimitives --dump-png "$d2/scene1.png" >/dev/null 2>&1
    local h1 h2
    h1="$(sha256sum "$d1/scene1.png" | awk '{print $1}')"
    h2="$(sha256sum "$d2/scene1.png" | awk '{print $1}')"
    echo "run1=$h1"; echo "run2=$h2"
    [ "$h1" = "$h2" ] && [ -n "$h1" ]
}

step_asan_build() {
    [ "$SKIP_BUILD" -eq 1 ] && { echo "skip"; return 0; }
    rm -rf "$ROOT/build-asan"
    cmake -S "$ROOT" -B "$ROOT/build-asan" \
        -DCMAKE_BUILD_TYPE=Debug \
        -DCMAKE_CXX_FLAGS="-fsanitize=address,undefined -fno-omit-frame-pointer" \
        -DCMAKE_EXE_LINKER_FLAGS="-fsanitize=address,undefined" && \
    cmake --build "$ROOT/build-asan" -j"$(nproc)"
}

step_asan_run() {
    local bin="$ROOT/build-asan/jolt_viewer"
    [ -x "$bin" ] || { echo "no asan binary"; return 1; }
    export VK_ICD_FILENAMES=/usr/share/vulkan/icd.d/lvp_icd.json
    export ASAN_OPTIONS="detect_leaks=1:halt_on_error=1"
    export UBSAN_OPTIONS="print_stacktrace=1:halt_on_error=1"
    for i in 1 2 3; do
        echo "iteration $i"
        "$bin" --headless --frames 10 --scene MixedPrimitives --dump-png "/tmp/opencode/asan_$i.png" >/tmp/opencode/asan_$i.log 2>&1 || { cat /tmp/opencode/asan_$i.log; return 1; }
    done
    return 0
}

run_step env step_env
run_step debug_build step_debug_build
run_step release_build step_release_build
run_step run_scenes step_run_scenes
run_step determinism step_determinism
run_step asan_build step_asan_build
run_step asan_run step_asan_run

echo "================ FINAL REPORT ================"
for k in env debug_build release_build run_scenes determinism asan_build asan_run; do
    echo "$k: ${RESULTS[$k]:-SKIPPED}"
done
exit "$OVERALL"

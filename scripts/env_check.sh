#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT="$(dirname "$SCRIPT_DIR")"

fail=0
report() {
    local label="$1" status="$2"
    printf "%-40s %s\n" "$label" "$status"
}

# cmake
if command -v cmake >/dev/null 2>&1; then
    cv="$(cmake --version | head -1 | sed -E 's/.* ([0-9]+\.[0-9]+\.[0-9]+).*/\1/')"
    if python3 -c "import sys; sys.exit(0 if tuple(int(x) for x in '$cv'.split('.')) >= (3,22,0) else 1)" 2>/dev/null; then
        report "cmake>=3.22 ($cv)" "PASS"
    else
        report "cmake>=3.22 ($cv)" "FAIL"; fail=1
    fi
else
    report "cmake" "FAIL (missing)"; fail=1
fi

# g++
if command -v g++ >/dev/null 2>&1; then report "g++" "PASS"; else report "g++" "FAIL"; fail=1; fi
# clang++
if command -v clang++ >/dev/null 2>&1; then report "clang++" "PASS"; else report "clang++" "FAIL"; fail=1; fi
# vulkaninfo
if command -v vulkaninfo >/dev/null 2>&1; then
    vver="$(vulkaninfo --summary 2>/dev/null | awk '/Vulkan Instance Version/{print $4}' | head -1)"
    report "vulkaninfo ($vver)" "PASS"
else
    report "vulkaninfo" "FAIL"; fail=1
fi

# ICDs
icd_dir="/usr/share/vulkan/icd.d"
if [ -d "$icd_dir" ]; then
    cnt=$(ls "$icd_dir"/*.json 2>/dev/null | wc -l)
    report "ICDs in $icd_dir ($cnt)" "PASS"
    if [ -f "$icd_dir/lvp_icd.json" ]; then report "lavapipe ICD" "PASS"; else report "lavapipe ICD" "FAIL (missing lvp_icd.json)"; fail=1; fi
else
    report "ICD dir" "FAIL"; fail=1
fi

# validation layer
layer_found=0
if [ -d /usr/share/vulkan/explicit_layer.d ]; then
    for f in /usr/share/vulkan/explicit_layer.d/*.json; do
        [ -e "$f" ] || continue
        if grep -q "VK_LAYER_KHRONOS_validation" "$f" 2>/dev/null; then layer_found=1; fi
    done
fi
if [ "$layer_found" -eq 1 ]; then report "VK_LAYER_KHRONOS_validation" "PASS"; else report "VK_LAYER_KHRONOS_validation" "FAIL (not installed)"; fi

# glslangValidator
if command -v glslangValidator >/dev/null 2>&1; then report "glslangValidator" "PASS"; else report "glslangValidator" "FAIL"; fail=1; fi
# glslc
if command -v glslc >/dev/null 2>&1; then report "glslc" "PASS"; else report "glslc" "FAIL"; fail=1; fi

# python3
if command -v python3 >/dev/null 2>&1; then report "python3" "PASS"; else report "python3" "FAIL"; fail=1; fi
# PIL/numpy
python3 -c "import PIL" 2>/dev/null && report "PIL" "PASS" || report "PIL" "FAIL (optional)"
python3 -c "import numpy" 2>/dev/null && report "numpy" "PASS" || report "numpy" "FAIL (optional)"

# nproc
report "nproc" "$(nproc)"

exit "$fail"

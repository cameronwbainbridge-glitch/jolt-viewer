#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT="$(dirname "$SCRIPT_DIR")"

pass=0
warn=0
fail=0

report() {
    local label="$1" status="$2"
    printf "%-48s %s\n" "$label" "$status"
    case "$status" in
        PASS*) pass=$((pass+1)) ;;
        WARN*) warn=$((warn+1)) ;;
        FAIL*) fail=$((fail+1)) ;;
    esac
}

# 1. cmake >= 3.22 (FAIL)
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

# 2. g++ and clang++ present (FAIL)
if command -v g++ >/dev/null 2>&1; then report "g++" "PASS"; else report "g++" "FAIL (missing)"; fail=1; fi
if command -v clang++ >/dev/null 2>&1; then report "clang++" "PASS"; else report "clang++" "FAIL (missing)"; fail=1; fi

# 3. vulkaninfo (FAIL)
if command -v vulkaninfo >/dev/null 2>&1; then
    vver="$(vulkaninfo --summary 2>/dev/null | awk '/Vulkan Instance Version/{print $4}' | head -1)"
    report "vulkaninfo ($vver)" "PASS"
else
    report "vulkaninfo" "FAIL (missing)"; fail=1
fi

# ICD dir with >=1 JSON (FAIL)
icd_dir="/usr/share/vulkan/icd.d"
if [ -d "$icd_dir" ]; then
    cnt=$(ls "$icd_dir"/*.json 2>/dev/null | wc -l)
    if [ "$cnt" -ge 1 ]; then
        report "ICDs in $icd_dir ($cnt)" "PASS"
    else
        report "ICDs in $icd_dir (0)" "FAIL"; fail=1
    fi
    # Lavapipe ICD (FAIL)
    if [ -f "$icd_dir/lvp_icd.json" ]; then report "lavapipe ICD" "PASS"; else report "lavapipe ICD" "FAIL (missing lvp_icd.json)"; fail=1; fi
else
    report "ICD dir" "FAIL (missing)"; fail=1
    report "lavapipe ICD" "FAIL (missing dir)"; fail=1
fi

# VK_LAYER_KHRONOS_validation (FAIL)
layer_found=0
for d in /usr/share/vulkan/explicit_layer.d /etc/vulkan/explicit_layer.d; do
    if [ -d "$d" ]; then
        for f in "$d"/*.json; do
            [ -e "$f" ] || continue
            if grep -q "VK_LAYER_KHRONOS_validation" "$f" 2>/dev/null; then layer_found=1; fi
        done
    fi
done
if [ "$layer_found" -eq 1 ]; then report "VK_LAYER_KHRONOS_validation" "PASS"; else report "VK_LAYER_KHRONOS_validation" "FAIL (not installed)"; fail=1; fi

# 4. glslc (FAIL), spirv-val (FAIL), glslangValidator (WARN)
if command -v glslc >/dev/null 2>&1; then report "glslc" "PASS"; else report "glslc" "FAIL (missing)"; fail=1; fi
if command -v spirv-val >/dev/null 2>&1; then report "spirv-val" "PASS"; else report "spirv-val" "FAIL (missing)"; fail=1; fi
if command -v glslangValidator >/dev/null 2>&1; then report "glslangValidator" "PASS"; else report "glslangValidator" "WARN (missing, fallback)"; fi

# 5. python3 with PIL and numpy (FAIL)
if command -v python3 >/dev/null 2>&1; then
    report "python3" "PASS"
    if python3 -c "import PIL" 2>/dev/null; then report "PIL" "PASS"; else report "PIL" "FAIL (missing)"; fail=1; fi
    if python3 -c "import numpy" 2>/dev/null; then report "numpy" "PASS"; else report "numpy" "FAIL (missing)"; fail=1; fi
else
    report "python3" "FAIL (missing)"; fail=1
    report "PIL" "FAIL (missing)"; fail=1
    report "numpy" "FAIL (missing)"; fail=1
fi

# 6. ninja OR make (WARN if only make)
if command -v ninja >/dev/null 2>&1; then
    report "ninja" "PASS"
elif command -v make >/dev/null 2>&1; then
    report "make (ninja missing)" "WARN"
else
    report "ninja/make" "FAIL (missing)"; fail=1
fi

# 7. Sanitizer support (FAIL)
if echo 'int main(){}' | g++ -fsanitize=address,undefined -x c++ - -o /dev/null 2>/dev/null; then
    report "sanitizer support" "PASS"
else
    report "sanitizer support" "FAIL"; fail=1
fi

# 8. clang-tidy (WARN), cppcheck (WARN)
if command -v clang-tidy >/dev/null 2>&1; then report "clang-tidy" "PASS"; else report "clang-tidy" "WARN (missing)"; fi
if command -v cppcheck >/dev/null 2>&1; then report "cppcheck" "PASS"; else report "cppcheck" "WARN (missing)"; fi

# 9. git (WARN)
if command -v git >/dev/null 2>&1; then report "git" "PASS"; else report "git" "WARN (missing)"; fi

# 10. nproc >= 2 (WARN if < 2)
np="$(nproc 2>/dev/null || echo 0)"
if [ "$np" -ge 2 ] 2>/dev/null; then report "nproc ($np)" "PASS"; else report "nproc ($np)" "WARN (<2)"; fi

echo ""
echo "PREFLIGHT: $pass PASS, $warn WARN, $fail FAIL"

if [ "$fail" -gt 0 ]; then exit 1; fi
exit 0
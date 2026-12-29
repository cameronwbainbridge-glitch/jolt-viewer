#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT="$(dirname "$SCRIPT_DIR")"

BIN="$ROOT/build/jolt_viewer"
FRAMES=120
OUT="$ROOT/scripts_out"
SCENES="MixedPrimitives BoxStack CompoundHull Constraints MeshHeightfield SoftBody"

while [[ $# -gt 0 ]]; do
    case "$1" in
        --bin) BIN="$2"; shift 2 ;;
        --frames) FRAMES="$2"; shift 2 ;;
        --out) OUT="$2"; shift 2 ;;
        --scenes) SCENES="$2"; shift 2 ;;
        *) echo "unknown arg $1"; exit 2 ;;
    esac
done

mkdir -p "$OUT"

# ICD
ICD=""
for c in /usr/share/vulkan/icd.d/lvp_icd.json; do
    if [ -f "$c" ]; then ICD="$c"; break; fi
done
if [ -z "$ICD" ]; then
    for c in /usr/share/vulkan/icd.d/*lvp*.json; do [ -f "$c" ] && { ICD="$c"; break; }; done
fi

LAYER=""
if [ -d /usr/share/vulkan/explicit_layer.d ]; then
    for f in /usr/share/vulkan/explicit_layer.d/*.json; do
        [ -e "$f" ] || continue
        if grep -q "VK_LAYER_KHRONOS_validation" "$f" 2>/dev/null; then LAYER="VK_LAYER_KHRONOS_validation"; break; fi
    done
fi

if [ ! -x "$BIN" ]; then
    echo "FAIL: binary not found/executable: $BIN"
    exit 1
fi

overall=0
for s in $SCENES; do
    echo "=== $s ==="
    export VK_ICD_FILENAMES="$ICD"
    if [ -n "$LAYER" ]; then export VK_INSTANCE_LAYERS="$LAYER"; else unset VK_INSTANCE_LAYERS; fi
    set +e
    "$BIN" --headless --frames "$FRAMES" --scene "$s" --dump-png "$OUT/$s.png" >"$OUT/$s.log" 2>&1
    rc=$?
    set -e
    echo "exit=$rc"
    if [ $rc -ne 0 ]; then overall=1; fi
    # validation errors
    errs=$(grep -E "VUID-|Validation Error|UNASSIGNED|ERROR" "$OUT/$s.log" 2>/dev/null | wc -l || true)
    echo "validation-ish lines: $errs"
    if [ "$errs" -gt 0 ]; then overall=1; grep -nE "VUID-|Validation Error|UNASSIGNED|ERROR" "$OUT/$s.log" | head -20 || true; fi
    if [ -f "$OUT/$s.png" ]; then
        python3 "$SCRIPT_DIR/png_check.py" "$OUT/$s.png" || overall=1
    else
        echo "FAIL: no png produced"; overall=1
    fi
done
exit "$overall"

#!/usr/bin/env bash
set -euo pipefail

BUILD="${1:-build}"
if [[ "$BUILD" == "--build" ]]; then BUILD="${2:-build}"; fi
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
BLD="$ROOT/$BUILD"
INC="$ROOT/include"

if [[ ! -f "$BLD/libPhysicsViewer.a" ]]; then
  echo "FAIL: missing $BLD/libPhysicsViewer.a"
  exit 2
fi

TMP=/tmp/opencode/abitest
mkdir -p "$TMP"

echo "Compiling abi_smoke.c..."
gcc -std=c11 -I "$INC" -c "$ROOT/tests/abi_smoke.c" -o "$TMP/abi_smoke.o" || { echo "FAIL compile"; exit 2; }

echo "Linking..."
if ! g++ "$TMP/abi_smoke.o" \
     "$BLD/libPhysicsViewer.a" \
     "$BLD/libimgui.a" \
     -ldl /usr/lib/x86_64-linux-gnu/libvulkan.so /usr/lib/x86_64-linux-gnu/libglfw.so.3.3 \
     -o "$TMP/abi_smoke" 2>"$TMP/link.err"; then
  echo "FAIL link:"
  cat "$TMP/link.err"
  echo "--- UNRESOLVED SYMBOLS ---"
  grep -o "undefined reference to [A-Za-z0-9_]*" "$TMP/link.err" | sort -u || true
  exit 3
fi

echo "Running..."
export VK_ICD_FILENAMES=/usr/share/vulkan/icd.d/lvp_icd.json
set +e
"$TMP/abi_smoke"
rc=$?
set -e
if [[ $rc -eq 0 ]]; then echo "RUN: PASS"; else echo "RUN: FAIL (exit $rc)"; fi
exit $rc
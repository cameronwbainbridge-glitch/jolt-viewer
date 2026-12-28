#!/usr/bin/env bash
set -euo pipefail

BIN="/home/cam/jolt_viewer/build/jolt_viewer"
FRAMES=60
SCENE="BoxStack"
SIZE=""

while [[ $# -gt 0 ]]; do
  case "$1" in
    --bin) BIN="$2"; shift 2 ;;
    --frames) FRAMES="$2"; shift 2 ;;
    --scene) SCENE="$2"; shift 2 ;;
    --size) SIZE="$2"; shift 2 ;;
    *) echo "unknown arg: $1" >&2; exit 2 ;;
  esac
done

if [[ ! -x "$BIN" ]]; then
  echo "FAIL: binary not found/executable: $BIN" >&2
  exit 1
fi

LOG="/tmp/glfw_probe_viewer.log"
ARGS=(--frames "$FRAMES" --scene "$SCENE")
[[ -n "$SIZE" ]] && ARGS+=(--size "$SIZE")

if command -v xvfb-run >/dev/null 2>&1; then
  timeout 60 xvfb-run -a -s "-screen 0 1280x720x24" "$BIN" "${ARGS[@]}" >"$LOG" 2>&1 || true
else
  Xvfb :99 -screen 0 1280x720x24 -nolisten tcp &
  XVFB_PID=$!
  trap 'kill "$XVFB_PID" 2>/dev/null || true' EXIT
  sleep 1
  DISPLAY=:99 timeout 60 "$BIN" "${ARGS[@]}" >"$LOG" 2>&1 || true
fi

EXIT=$?
if grep -qi "validation" "$LOG" 2>/dev/null; then
  echo "FAIL: validation errors in log"; grep -i "validation" "$LOG"; exit 1
fi
if [[ $EXIT -eq 0 || $EXIT -eq 124 ]]; then
  echo "PASS (exit=$EXIT) log=$LOG"
else
  echo "FAIL (exit=$EXIT) log=$LOG"; tail -20 "$LOG"; exit 1
fi
#!/usr/bin/env bash
# rover_launch.sh -- start mario on the rover's LattePanda from the bundle.
# Lives in ~/mario_test/mario/ next to ~/mario_test/mario-lp/ (deploy_rover.sh
# puts both there).
#
#   ./rover_launch.sh <waypoints.txt> [extra mario flags]
#
# Environment (all optional):
#   SERIAL     Tarzan port. Default: found by its USB name,
#              /dev/serial/by-id/usb-ZEPHYR_Team_RUDRA_Tarzan_*-if00 -- the
#              ttyACM number moves on every boot, and ttyACM0 on the
#              LattePanda is its own Arduino Leonardo, not the Tarzan.
#   RERUN_IP   Rerun viewer, host:port. Default the laptop on the rover
#              cable, 192.168.88.250:9876 (run `rerun --port 9876` there).
#   LINEAR / ANGULAR   speed targets (default 0.2 m/s, 0.4 rad/s).
#   MAX_MOTOR  hard cap on every drive command (default 0.5). mario clips
#              anything above it, whatever asked for it.
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WAYPOINTS="${1:?usage: $0 <waypoints.txt> [extra mario flags]}"; shift || true

MARIO_BIN="${MARIO_BIN:-$HERE/../mario-lp/bin/mario}"
[[ -x "$MARIO_BIN" ]] || { echo "!! no bundle at $MARIO_BIN" >&2; exit 1; }
[[ -f "$WAYPOINTS" ]] || { echo "!! no waypoint file $WAYPOINTS" >&2; exit 1; }
[[ -f "$HERE/orb_vocab.fbow" ]] || {
  echo "!! $HERE/orb_vocab.fbow missing (gitignored: copy it from the laptop)" >&2
  exit 1; }

if [[ -z "${SERIAL:-}" ]]; then
  SERIAL="$(ls /dev/serial/by-id/usb-ZEPHYR_Team_RUDRA_Tarzan_*-if00 2>/dev/null | head -1 || true)"
  [[ -n "$SERIAL" ]] || {
    echo "!! Tarzan not found under /dev/serial/by-id (is it powered and" \
         "plugged in?). Seen:" >&2
    ls /dev/serial/by-id/ >&2 2>/dev/null || echo "   (nothing)" >&2
    exit 1; }
fi
[[ -e "$SERIAL" ]] || { echo "!! serial port $SERIAL not present" >&2; exit 1; }

echo ">> Tarzan:   $SERIAL"
echo ">> Rerun:    ${RERUN_IP:-192.168.88.250:9876}"
echo ">> speeds:   linear ${LINEAR:-0.2} m/s, angular ${ANGULAR:-0.4} rad/s," \
     "hard cap ${MAX_MOTOR:-0.5}"

cd "$HERE"
exec env MARIO_BIN="$MARIO_BIN" SERIAL="$SERIAL" BAUD="${BAUD:-230400}" \
  RERUN_IP="${RERUN_IP:-192.168.88.250:9876}" \
  LINEAR="${LINEAR:-0.2}" ANGULAR="${ANGULAR:-0.4}" \
  "$HERE/run_rover.sh" "$WAYPOINTS" --max_motor "${MAX_MOTOR:-0.5}" "$@"

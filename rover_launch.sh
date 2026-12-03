#!/usr/bin/env bash
# rover_launch.sh -- start mario on the rover. On the LattePanda it lives in
# ~/mario_test/mario/ next to the bundle ~/mario_test/mario-lp/ (deploy_rover.sh
# puts both there); run from the repo on a laptop riding the rover, it uses
# build-rel/mario and a local Rerun viewer.
#
#   ./rover_launch.sh <waypoints.txt> [extra mario flags]
#
# Environment (all optional):
#   SERIAL     Tarzan port. Default: found by its USB name,
#              /dev/serial/by-id/usb-ZEPHYR_Team_RUDRA_Tarzan_*-if00 -- the
#              ttyACM number moves on every boot, and ttyACM0 on the
#              LattePanda is its own Arduino Leonardo, not the Tarzan.
#   RERUN_IP   Rerun viewer, host:port. Default the laptop on the rover
#              cable, 192.168.88.250:9876 (run `rerun --port 9876` there);
#              127.0.0.1:9876 when the laptop itself is driving the rover.
#   LINEAR / ANGULAR   speed targets (default 0.2 m/s, 0.4 rad/s).
#   MAX_MOTOR  hard cap on every drive command (default 0.5). mario clips
#              anything above it, whatever asked for it.
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WAYPOINTS="${1:?usage: $0 <waypoints.txt> [extra mario flags]}"; shift || true

# On the LattePanda mario runs from the bundle next to this checkout; with the
# laptop riding the rover instead, from the laptop's own build-rel/, and the
# Rerun viewer is local.
if [[ -z "${MARIO_BIN:-}" ]]; then
  if [[ -x "$HERE/../mario-lp/bin/mario" ]]; then
    MARIO_BIN="$HERE/../mario-lp/bin/mario"
  else
    MARIO_BIN="$HERE/build-rel/mario"
    : "${RERUN_IP:=127.0.0.1:9876}"
    [[ -f "$HOME/mario-deps/env.sh" ]] && { set +u; source "$HOME/mario-deps/env.sh"; set -u; }
  fi
fi
[[ -x "$MARIO_BIN" ]] || { echo "!! no mario at $MARIO_BIN" >&2; exit 1; }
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
cmd=(env MARIO_BIN="$MARIO_BIN" SERIAL="$SERIAL" BAUD="${BAUD:-230400}"
  RERUN_IP="${RERUN_IP:-192.168.88.250:9876}"
  LINEAR="${LINEAR:-0.2}" ANGULAR="${ANGULAR:-0.4}"
  "$HERE/run_rover.sh" "$WAYPOINTS" --max_motor "${MAX_MOTOR:-0.5}" "$@")

# Everything also goes to ~/mario-logs/mario.log (the last run kept as
# mario.prev.log), which rover_logs.sh shows in two windows.
LOGDIR="$HOME/mario-logs"; mkdir -p "$LOGDIR"
[[ -f "$LOGDIR/mario.log" ]] && mv -f "$LOGDIR/mario.log" "$LOGDIR/mario.prev.log"
echo ">> log:      $LOGDIR/mario.log"

# A laptop riding the rover must not suspend mid-run -- lid shut, or idle on
# battery -- with the last drive command still in effect. Hold a sleep, idle
# and lid-switch inhibitor for exactly as long as mario runs; nothing about
# the laptop's power settings changes.
if command -v systemd-inhibit >/dev/null && [[ "$MARIO_BIN" != */mario-lp/* ]]; then
  echo ">> laptop:   sleep, idle and lid-close suspend blocked while mario runs"
  cmd=(systemd-inhibit --what=sleep:idle:handle-lid-switch --who=mario
       --why="mario is driving the rover" --mode=block "${cmd[@]}")
fi
"${cmd[@]}" 2>&1 | tee "$LOGDIR/mario.log"
exit "${PIPESTATUS[0]}"

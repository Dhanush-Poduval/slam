#!/usr/bin/env bash
# rover_launch.sh -- start mario on the rover. On the LattePanda it lives in
# ~/mario_test/mario/ next to the bundle ~/mario_test/mario-lp/ (deploy_rover.sh
# puts both there); run from the repo on a laptop riding the rover, it uses
# build-rel/mario and a local Rerun viewer.
#
#   ./rover_launch.sh <waypoints.txt> [extra mario flags]
#
# Environment (all optional):
#   SERIAL     board port. Default: the Tarzan by its USB name, else the
#              ST-LINK virtual COM port (usb-STMicroelectronics_STLINK-V3_*-if02);
#              the Tarzan is
#              /dev/serial/by-id/usb-ZEPHYR_Team_RUDRA_Tarzan_*-if00 -- the
#              ttyACM number moves on every boot, and ttyACM0 on the
#              LattePanda is its own Arduino Leonardo, not the Tarzan.
#   RERUN_IP   Rerun viewer, host:port. Default the laptop on the rover
#              cable, 192.168.88.250:9876 (run `rerun --port 9876` there);
#              127.0.0.1:9876 when the laptop itself is driving the rover.
#   LINEAR / ANGULAR   speed targets (default 0.5 m/s, 1.0 rad/s): on the
#              rover 0.3 m/s and 0.5 rad/s did not move the wheels.
#   MIN_LINEAR / MIN_TURN  smallest command the motors act on (default 0.5,
#              1.0); mario raises any smaller non-zero command to these.
#   MAX_TURN   hard cap on |angular| (default 1.0 rad/s).
#   OBS_Y_HI   obstacle scan ignores points more than this far below the
#              camera (default 0.12 m). The camera sits ~0.25 m up: with the
#              old 0.35 the ground, 0.22 m below it, was an obstacle at every
#              range and the rover only turned (2026-12-04).
#   OBS_Z_MIN  ... and anything nearer than this (default 0.4 m).
#   BAUD       board baud rate (default 115200); must match the firmware on the ST-LINK port.
#   NO_LISTEN=1  skip the 3 s "is the board talking" check.
#   LOG_LEVEL  mario log detail: debug (default; every drive command and board
#              packet), info (summaries only) or trace.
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

# Say which code this is, and refuse a build missing a required commit
# (tools/build_stamp.sh, written by every build of mario and carried in the
# bundle). On 2026-12-04 the team test ran a build without the merge of
# Dhanush-Poduval/slam and nothing on the rover said so.
# SKIP_BUILD_CHECK=1 runs it anyway, loudly.
BIN_DIR="$(dirname "$(readlink -f "$MARIO_BIN")")"
BUILD_INFO=""
for f in "$BIN_DIR/BUILD_INFO" "$BIN_DIR/../BUILD_INFO"; do
  [[ -f "$f" ]] && { BUILD_INFO="$f"; break; }
done
if [[ -z "$BUILD_INFO" ]]; then
  build_problem="no BUILD_INFO next to $MARIO_BIN: this build does not say which commit it is"
elif real_bin="$(readlink -f "$MARIO_BIN")"
     [[ -x "$BIN_DIR/../libexec/mario" ]] && real_bin="$BIN_DIR/../libexec/mario"
     [[ "$real_bin" -nt "$BUILD_INFO" ]]; then
  build_problem="$MARIO_BIN is newer than its BUILD_INFO: the stamp does not describe it"
else
  echo ">> build:"; sed 's/^/     /' "$BUILD_INFO"
  missing="$(sed -n 's/^missing=//p' "$BUILD_INFO")"
  build_problem=""
  [[ "$missing" == "none" ]] || build_problem="this build is missing: $missing"
  grep -q '^uncommitted=no' "$BUILD_INFO" ||
    echo ">> note: built with uncommitted changes (listed above)"
fi
if [[ -n "$build_problem" ]]; then
  if [[ "${SKIP_BUILD_CHECK:-0}" == 1 ]]; then
    echo "!! SKIP_BUILD_CHECK=1: running anyway, but $build_problem" >&2
  else
    echo "!! $build_problem" >&2
    echo "   Merge it into the branch, rebuild (and ./bundle_rover.sh +" \
         "./deploy_rover.sh for the LattePanda). SKIP_BUILD_CHECK=1 overrides." >&2
    exit 1
  fi
fi
[[ -f "$WAYPOINTS" ]] || { echo "!! no waypoint file $WAYPOINTS" >&2; exit 1; }
[[ -f "$HERE/orb_vocab.fbow" ]] || {
  echo "!! $HERE/orb_vocab.fbow missing (gitignored: copy it from the laptop)" >&2
  exit 1; }

# The Tarzan's own USB first; failing that, the ST-LINK's virtual COM port
# (-if02), which reaches the board through the firmware's UART.
if [[ -z "${SERIAL:-}" ]]; then
  SERIAL="$(ls /dev/serial/by-id/usb-ZEPHYR_Team_RUDRA_Tarzan_*-if00 \
                /dev/serial/by-id/usb-STMicroelectronics_STLINK-V3_*-if02 \
                2>/dev/null | head -1 || true)"
  [[ -n "$SERIAL" ]] || {
    echo "!! neither the Tarzan nor the ST-LINK is under /dev/serial/by-id" \
         "(is it powered and plugged in?). Seen:" >&2
    ls /dev/serial/by-id/ >&2 2>/dev/null || echo "   (nothing)" >&2
    exit 1; }
fi
[[ -e "$SERIAL" ]] || { echo "!! serial port $SERIAL not present" >&2; exit 1; }

# The board has to be talking before mario may drive: on 2026-12-03 the port
# opened fine but stayed silent, so mario aborted. Listen for 3 s at the run's
# baud rate; NO_LISTEN=1 skips this.
if [[ -z "${NO_LISTEN:-}" ]]; then
  stty -F "$SERIAL" "${BAUD:-115200}" raw -echo 2>/dev/null || true
  heard=$(timeout 3 cat "$SERIAL" 2>/dev/null | wc -c || true)
  if (( ${heard:-0} == 0 )); then
    echo "!! $SERIAL sent nothing in 3 s at ${BAUD:-115200} baud: no GPS, so" \
         "mario would abort. Check the firmware, the baud rate (BAUD=...) and" \
         "the cable." >&2
    exit 1
  fi
  echo ">> board:    $heard bytes in 3 s at ${BAUD:-115200} baud"
fi

echo ">> Tarzan:   $SERIAL"
echo ">> Rerun:    ${RERUN_IP:-192.168.88.250:9876}"
echo ">> speeds:   linear ${LINEAR:-0.5} m/s (cap ${MAX_MOTOR:-0.5}, min ${MIN_LINEAR:-0.5})," \
     "angular ${ANGULAR:-1.0} rad/s (cap ${MAX_TURN:-1.0}, min ${MIN_TURN:-1.0})"

# Laptop riding the rover: open the local Rerun viewer if it isn't up yet.
if [[ "${RERUN_IP:-}" == 127.0.0.1:* ]] &&
   ! ss -ltn 2>/dev/null | grep -q ":${RERUN_IP##*:} "; then
  RERUN_BIN="$(command -v rerun || echo "$HOME/venv/bin/rerun")"
  if [[ -x "$RERUN_BIN" ]]; then
    mkdir -p "$HOME/mario-logs"
    nohup "$RERUN_BIN" --port "${RERUN_IP##*:}" --memory-limit 2GB \
      > "$HOME/mario-logs/rerun.log" 2>&1 &
    echo ">> Rerun:    viewer started (log ~/mario-logs/rerun.log)"
    sleep 3
  else
    echo ">> Rerun:    no viewer found; mario runs without one"
  fi
fi

cd "$HERE"
cmd=(env MARIO_BIN="$MARIO_BIN" SERIAL="$SERIAL" BAUD="${BAUD:-115200}"
  RERUN_IP="${RERUN_IP:-192.168.88.250:9876}"
  LINEAR="${LINEAR:-0.5}" ANGULAR="${ANGULAR:-1.0}"
  "$HERE/run_rover.sh" "$WAYPOINTS" --max_motor "${MAX_MOTOR:-0.5}"
  --max_turn "${MAX_TURN:-1.0}" --min_linear "${MIN_LINEAR:-0.5}"
  --min_turn "${MIN_TURN:-1.0}" --obs_z_min "${OBS_Z_MIN:-0.4}" --obs_y_hi "${OBS_Y_HI:-0.12}"
  --log_level "${LOG_LEVEL:-debug}" "$@")

# Every run gets its own ~/mario-logs/mario-<date>-<time>.log, never
# overwritten; mario.log is a link to the newest, which rover_logs.sh shows in
# two windows.
LOGDIR="$HOME/mario-logs"; mkdir -p "$LOGDIR"
RUNLOG="$LOGDIR/mario-$(date +%F-%H%M%S).log"
[[ -f "$LOGDIR/mario.log" && ! -L "$LOGDIR/mario.log" && -s "$LOGDIR/mario.log" ]] &&
  mv "$LOGDIR/mario.log" "$LOGDIR/mario-old-$(date -r "$LOGDIR/mario.log" +%F-%H%M%S).log"
: > "$RUNLOG"; ln -sfn "$(basename "$RUNLOG")" "$LOGDIR/mario.log"
echo ">> log:      $RUNLOG"

# A laptop riding the rover must not suspend mid-run -- lid shut, or idle on
# battery -- with the last drive command still in effect. Hold a sleep, idle
# and lid-switch inhibitor for exactly as long as mario runs; nothing about
# the laptop's power settings changes.
if command -v systemd-inhibit >/dev/null && [[ "$MARIO_BIN" != */mario-lp/* ]]; then
  echo ">> laptop:   sleep, idle and lid-close suspend blocked while mario runs"
  cmd=(systemd-inhibit --what=sleep:idle:handle-lid-switch --who=mario
       --why="mario is driving the rover" --mode=block "${cmd[@]}")
fi
"${cmd[@]}" 2>&1 | tee "$RUNLOG"
exit "${PIPESTATUS[0]}"

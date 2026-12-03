#!/usr/bin/env bash
# deploy_rover.sh -- put this build on the rover's LattePanda and check it,
# from the laptop, over the rover cable. Sends no drive command.
#
#   ./deploy_rover.sh            pack, copy, install, run rover_preflight.sh
#   ./deploy_rover.sh --check    only run the preflight on what is there
#
# Needs: build-rel/ built and ./bundle_rover.sh run (mario-lp/), the
# lattepanda NetworkManager profile on eno1, and the ssh key for
# name@192.168.88.10. The rover never builds or pulls anything: it gets the
# bundle (glibc and every library included, since it runs Ubuntu 22.04) and
# the handful of runtime files mario reads.
#
# On the rover: ~/mario_test/mario-lp/ is replaced (the old one is kept as
# mario-lp.prev), and ~/mario_test/mario/ gets the runtime files; its
# stellaconf.yaml is saved once as stellaconf.yaml.rover-bak.
set -euo pipefail

ROVER="${ROVER:-name@192.168.88.10}"
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SSH=(ssh -o BatchMode=yes -o ConnectTimeout=6 -o ServerAliveInterval=5 "$ROVER")
RUNTIME=(run_rover.sh rover_launch.sh rover_preflight.sh stellaconf.yaml
         config/gridmap_rover.yaml sim/config/gridmap_sim.yaml
         model/labels.names fake_nucleo.py)

say() { echo ">> $*"; }
die() { echo "!! $*" >&2; exit 1; }

# ssh with retries: the cable link flaps, and a dropped short command is
# cheaper to repeat than to diagnose.
rsh() {
  local i
  for i in 1 2 3 4 5; do
    "${SSH[@]}" "$@" && return 0
    sleep 2; nmcli con up lattepanda >/dev/null 2>&1 || true
  done
  return 1
}

# -- link --------------------------------------------------------------------
[[ "$(cat /sys/class/net/eno1/carrier 2>/dev/null)" == 1 ]] ||
  die "no link on eno1: rover cable unplugged, or the rover is off"
nmcli con up lattepanda >/dev/null 2>&1 || true
ping -c1 -W2 "${ROVER#*@}" >/dev/null || die "rover ${ROVER#*@} not answering ping"
rsh true || die "ssh to $ROVER failed"
say "rover reachable: $(rsh 'hostname; uptime -p' | tr '\n' ' ')"

run_preflight() {
  say "preflight on the rover (runs detached; the link drops long commands)"
  rsh 'cd ~/mario_test/mario && chmod +x rover_preflight.sh rover_launch.sh run_rover.sh &&
       (nohup ./rover_preflight.sh > ~/mario_test/preflight.log 2>&1; echo "EXIT $?" >> ~/mario_test/preflight.log) >/dev/null 2>&1 &'
  local t
  for t in $(seq 1 90); do
    sleep 4
    if rsh 'grep -q "^EXIT" ~/mario_test/preflight.log 2>/dev/null'; then break; fi
  done
  rsh 'cat ~/mario_test/preflight.log'
}

if [[ "${1:-}" == "--check" ]]; then run_preflight; exit; fi

# -- pack ----------------------------------------------------------------------
[[ -x "$REPO/mario-lp/bin/mario" ]] || die "no mario-lp/: run ./bundle_rover.sh first"
[[ ! "$REPO/build-rel/mario" -nt "$REPO/mario-lp/libexec/mario" ]] ||
  die "mario-lp/ is older than build-rel/mario: run ./bundle_rover.sh again"

stage="$(mktemp -d)"; trap 'rm -rf "$stage"' EXIT
mkdir -p "$stage/mario"
for f in "${RUNTIME[@]}"; do
  mkdir -p "$stage/mario/$(dirname "$f")"; cp "$REPO/$f" "$stage/mario/$f"
done
[[ -s "$REPO/orb_vocab.fbow" ]] && cp "$REPO/orb_vocab.fbow" "$stage/mario/"
say "packing (bundle $(du -sh "$REPO/mario-lp" | cut -f1))"
tar -C "$REPO" -czf "$stage/mario-lp.tgz" mario-lp
tar -C "$stage" -czf "$stage/mario-files.tgz" mario
need_mb=$(( $(du -sm "$stage/mario-lp.tgz" | cut -f1) + $(du -sm "$REPO/mario-lp" | cut -f1) + 200 ))

# -- room on the eMMC --------------------------------------------------------------
free_mb=$(rsh "df -Pm ~ | awk 'NR==2 {print \$4}'")
say "rover has ${free_mb} MB free, this needs ~${need_mb} MB"
(( free_mb > need_mb )) || die "not enough room on the rover; free some (old mario-lp.prev, logs)"

# -- copy (resumable) ----------------------------------------------------------------
rsh 'mkdir -p ~/mario_test/incoming'
for i in 1 2 3 4 5 6; do
  rsync -a --partial --timeout=30 -e "ssh -o BatchMode=yes -o ConnectTimeout=6" \
    "$stage/mario-lp.tgz" "$stage/mario-files.tgz" "$ROVER:mario_test/incoming/" && break
  say "copy interrupted, resuming ($i)"; sleep 3; nmcli con up lattepanda >/dev/null 2>&1 || true
done
rsh "cd ~/mario_test/incoming && [ \$(stat -c%s mario-lp.tgz) = $(stat -c%s "$stage/mario-lp.tgz") ]" ||
  die "copy did not complete"

# -- install (detached, then wait) -----------------------------------------------
say "installing on the rover"
rsh 'cd ~/mario_test && cat > incoming/install.sh <<"EOS"
set -e
cd ~/mario_test
rm -rf mario-lp.new && mkdir mario-lp.new
tar -C mario-lp.new -xzf incoming/mario-lp.tgz
[ -d mario-lp ] && { rm -rf mario-lp.prev; mv mario-lp mario-lp.prev; }
mv mario-lp.new/mario-lp mario-lp && rmdir mario-lp.new
mkdir -p mario
[ -f mario/stellaconf.yaml ] && [ ! -f mario/stellaconf.yaml.rover-bak ] &&
  cp mario/stellaconf.yaml mario/stellaconf.yaml.rover-bak
tar -C . -xzf incoming/mario-files.tgz
rm -f incoming/mario-lp.tgz incoming/mario-files.tgz
echo INSTALLED
EOS
(nohup bash incoming/install.sh > incoming/install.log 2>&1 &) >/dev/null 2>&1'
for t in $(seq 1 60); do
  sleep 3
  rsh 'grep -q "INSTALLED\|rror" ~/mario_test/incoming/install.log 2>/dev/null' && break
done
rsh 'cat ~/mario_test/incoming/install.log' | grep -q INSTALLED || {
  rsh 'cat ~/mario_test/incoming/install.log'; die "install failed"; }
say "installed: $(rsh 'ls -d ~/mario_test/mario-lp ~/mario_test/mario-lp.prev 2>/dev/null' | tr '\n' ' ')"

run_preflight

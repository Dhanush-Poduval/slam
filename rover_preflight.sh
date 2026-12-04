#!/usr/bin/env bash
# rover_preflight.sh -- everything that has to be true on the LattePanda
# before mario is allowed to drive. Runs ON the rover, from
# ~/mario_test/mario/, against the bundle in ~/mario_test/mario-lp/.
# Nothing here sends a drive command.
#
#   ./rover_preflight.sh            report on stdout, PASS/FAIL per check
#
# deploy_rover.sh starts it detached and reads the report back, because the
# rover's SSH link drops commands that run longer than a few seconds.
set -uo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
LP="$HERE/../mario-lp"
# Bundle on the LattePanda; on a laptop riding the rover, the repo's own
# build-rel/ and the ~/mario-deps tools.
if [[ -x "$LP/bin/mario" ]]; then
  LAPTOP=0
  bin() { echo "$LP/bin/$1"; }
else
  LAPTOP=1
  [[ -f "$HOME/mario-deps/env.sh" ]] && { set +u; source "$HOME/mario-deps/env.sh"; set -u; }
  bin() { if [[ -x "$HERE/build-rel/$1" ]]; then echo "$HERE/build-rel/$1";
          else command -v "$1" || echo "$HOME/mario-deps/prefix/bin/$1"; fi; }
fi
fails=0
pass() { echo "PASS  $*"; }
fail() { echo "FAIL  $*"; fails=$((fails + 1)); }
info() { echo "      $*"; }

echo "== rover preflight $(date '+%F %T') on $(hostname)"

# -- machine ---------------------------------------------------------------
up_s=$(cut -d. -f1 /proc/uptime)
info "uptime $((up_s / 60)) min, load $(cut -d' ' -f1-3 /proc/loadavg)"
(( up_s > 120 )) && pass "uptime over 2 min (no reboot loop)" ||
  fail "booted ${up_s}s ago -- it used to reset under load; watch it"
free_mb=$(df -Pm "$HOME" | awk 'NR==2 {print $4}')
(( free_mb > 500 )) && pass "disk: ${free_mb} MB free in \$HOME" ||
  fail "disk: only ${free_mb} MB free (logs and maps need room)"
avail_mb=$(awk '/MemAvailable/ {print int($2/1024)}' /proc/meminfo)
(( avail_mb > 1200 )) && pass "memory: ${avail_mb} MB available" ||
  fail "memory: only ${avail_mb} MB available -- stella_vslam needs ~1 GB"

# -- files -----------------------------------------------------------------
[[ -x "$(bin mario)" ]] && pass "mario: $(bin mario)" || fail "no mario binary"
[[ -s "$HERE/orb_vocab.fbow" ]] && pass "orb_vocab.fbow present" ||
  fail "orb_vocab.fbow missing (gitignored; scp it from the laptop)"
for f in run_rover.sh rover_launch.sh stellaconf.yaml config/gridmap_rover.yaml; do
  [[ -e "$HERE/$f" ]] && pass "file: $f" || fail "file missing: $f"
done

# -- a laptop riding the rover ---------------------------------------------------
if (( LAPTOP )); then
  info "running on a laptop (no bundle): build-rel/ and ~/mario-deps"
  ac=$(cat /sys/class/power_supply/A*/online 2>/dev/null | head -1)
  bat=$(cat /sys/class/power_supply/BAT*/capacity 2>/dev/null | head -1)
  if [[ "$ac" == 1 ]]; then pass "laptop on mains power"
  elif [[ -n "$bat" ]] && (( bat >= 60 )); then pass "laptop on battery at ${bat}%"
  else fail "laptop battery at ${bat:-?}% and unplugged -- charge it first"; fi
  lid=$(grep -h '^HandleLidSwitch=' /etc/systemd/logind.conf /etc/systemd/logind.conf.d/*.conf 2>/dev/null | tail -1 | cut -d= -f2)
  info "lid switch: ${lid:-suspend}, idle on battery: $(gsettings get org.gnome.settings-daemon.plugins.power sleep-inactive-battery-type 2>/dev/null || echo '?')"
  if command -v systemd-inhibit >/dev/null &&
     systemd-inhibit --what=sleep:idle:handle-lid-switch --who=preflight \
       --why=check --mode=block true 2>/dev/null; then
    pass "rover_launch.sh can block lid/idle suspend for the run (systemd-inhibit)"
  else
    fail "cannot take a sleep/lid inhibitor: keep the lid open and the laptop on mains"
  fi
  hogs=$(ps -eo pcpu,comm --sort=-pcpu | awk 'NR>1 && $1>50 && $2!="ps" {print $2"("$1"%)"}' | head -3 | tr '\n' ' ')
  [[ -z "$hogs" ]] && pass "nothing else hogging the CPU" || fail "busy CPU: $hogs"
fi

# -- the code, on this CPU ---------------------------------------------------
for t in fsm_test nav_test planner_test serial_frame_test; do
  if out=$(timeout 120 "$(bin "$t")" 2>&1); then pass "$t"
  else fail "$t"; echo "$out" | tail -3 | sed 's/^/      /'; fi
done
if out=$(timeout 180 "$(bin mapping_test)" "$HERE/sim/config/gridmap_sim.yaml" 2>&1)
then pass "mapping_test"; else fail "mapping_test"; echo "$out" | grep FAIL | sed 's/^/      /'; fi

# -- camera ------------------------------------------------------------------
cam=$(timeout 30 "$(bin rs-enumerate-devices)" 2>/dev/null)
if grep -q 'D435I' <<<"$cam"; then
  pass "RealSense D435i found ($(awk -F: '/Serial Number/ {gsub(/[ \t]/,"",$2); print $2; exit}' <<<"$cam"))"
  usb=$(awk -F: '/Usb Type Descriptor/ {gsub(/[ \t]/,"",$2); print $2; exit}' <<<"$cam")
  [[ "$usb" == 3* ]] && pass "camera on USB $usb" ||
    fail "camera on USB ${usb:-?} -- needs a USB 3 port for 640x480 depth+colour"
  grep -q 'Gyro' <<<"$cam" && pass "camera IMU (gyro/accel) present" ||
    fail "no IMU profiles -- map heading falls back to SLAM only"
else
  fail "no RealSense found (plugged in? udev rule 99-realsense-libusb.rules?)"
fi

# -- camera -> IMU -> map, 6 s, no viewer needed -----------------------------
if (( LAPTOP )); then snap="$HOME/mario-logs/preflight_snap"; else snap="$HERE/../preflight_snap"; fi
rm -rf "$snap"; mkdir -p "$snap"
if out=$(timeout 40 "$(bin rs_nav_view)" --gridmap_config \
      "$HERE/config/gridmap_rover.yaml" --seconds 6 --snapshot "$snap" \
      --rerun "rerun+http://127.0.0.1:1/proxy" 2>&1); then
  fps=$(grep -o '[0-9.]* fps' <<<"$out" | tail -3 | awk '{s+=$1} END {if (NR) printf "%.1f", s/NR}')
  info "rs_nav_view: ${fps:-?} fps over the last 3 s; snapshots in $snap"
  awk -v f="${fps:-0}" 'BEGIN {exit !(f >= 20)}' && pass "camera -> map at ${fps} fps" ||
    fail "camera -> map only ${fps:-0} fps (CPU? USB?)"
  grep -q 'IMU up\|imu: up' <<<"$out" && pass "IMU orientation running" ||
    fail "IMU did not come up in rs_nav_view"
else
  fail "rs_nav_view did not run"; echo "$out" | tail -4 | sed 's/^/      /'
fi

# -- Tarzan ------------------------------------------------------------------
tz=$(ls /dev/serial/by-id/usb-ZEPHYR_Team_RUDRA_Tarzan_*-if00 \
         /dev/serial/by-id/usb-STMicroelectronics_STLINK-V3_*-if02 2>/dev/null | head -1)
if [[ -n "$tz" ]]; then
  pass "board port: $tz -> $(readlink -f "$tz")"
  stty -F "$tz" "${BAUD:-115200}" raw -echo 2>/dev/null || true
  heard=$(timeout 3 cat "$tz" 2>/dev/null | wc -c)
  (( ${heard:-0} > 0 )) && pass "board is talking: $heard bytes in 3 s at ${BAUD:-115200}" ||
    fail "board port is silent at ${BAUD:-115200} baud -- mario will abort (firmware? baud?)"
  if [[ -x "$HERE/../print_gps" ]]; then
    gps=$(timeout 6 "$HERE/../print_gps" "$tz" 115200 2>&1 | tail -3)
    grep -q 'GPS lat\|lat=' <<<"$gps" && pass "Tarzan GPS frames decode" ||
      fail "no GPS frames from the Tarzan in 6 s"
    echo "$gps" | sed 's/^/      /'
  else
    info "no ~/mario_test/print_gps to read GPS with; mario's startup will show it"
  fi
else
  fail "Tarzan not under /dev/serial/by-id (powered? plugged in?)"
  ls /dev/serial/by-id/ 2>/dev/null | sed 's/^/      seen: /'
fi

echo "== $fails failure(s)"
exit $(( fails > 0 ))

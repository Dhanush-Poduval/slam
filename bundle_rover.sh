#!/usr/bin/env bash
# bundle_rover.sh -- pack build-rel/ into a directory that runs on a machine
# with none of mario's dependencies installed and an older Ubuntu than it was
# built on: the rover's LattePanda (22.04, glibc 2.35) against a 24.04 build.
#
#   ./bundle_rover.sh [out-dir]          (default ./mario-lp)
#   tar czf mario-lp.tgz mario-lp && scp mario-lp.tgz rover:~/mario_test/
#
# Every shared library any binary needs goes into lib/ -- glibc, libstdc++
# and the dynamic loader included -- and bin/<name> runs the real binary in
# libexec/ through that loader with lib/ as its only library path, so nothing
# on the target machine is used. Needs a Rerun viewer binary to ship too; it
# is taken from the rerun-sdk wheel in RERUN_VENV (default ~/venv).
#
# The checkout on the rover holds stellaconf.yaml, orb_vocab.fbow (not
# tracked: copy it by hand), config/ and run_rover.sh; point run_rover.sh at
# the bundle with MARIO_BIN=<out-dir>/bin/mario.
set -euo pipefail
REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
OUT="$(realpath -m "${1:-$REPO_DIR/mario-lp}")"
BUILD="${BUILD:-$REPO_DIR/build-rel}"
RERUN_VENV="${RERUN_VENV:-$HOME/venv}"
BINS="mario serial_test slam_test fsm_test serial_frame_test nav_test mapping_test planner_test rs_nav_view"

[[ -x "$BUILD/mario" ]] || { echo "!! $BUILD/mario not built" >&2; exit 1; }
RERUN_BIN="$(find "$RERUN_VENV/lib" -path '*rerun_cli/rerun' -type f 2>/dev/null | head -1)"
[[ -n "$RERUN_BIN" ]] || { echo "!! no rerun viewer under $RERUN_VENV (pip install rerun-sdk)" >&2; exit 1; }

rm -rf "$OUT"
mkdir -p "$OUT"/{bin,libexec,lib}
for b in $BINS; do cp "$BUILD/$b" "$OUT/libexec/"; done
# The camera enumerator, if librealsense's tools were built into the prefix.
if command -v rs-enumerate-devices >/dev/null; then
  cp "$(command -v rs-enumerate-devices)" "$OUT/libexec/"
fi

echo ">> collecting the shared-library closure"
for e in "$OUT"/libexec/*; do ldd "$e"; done \
  | awk '$3 ~ /^\// { print $3 }' | sort -u \
  | while read -r lib; do cp -L "$lib" "$OUT/lib/"; done
cp -L "$(ldd "$OUT/libexec/mario" | awk '/ld-linux/ { print $1 }' | head -1)" "$OUT/lib/"
# glibc dlopens these for name lookup; ldd never lists them.
cp -L /lib/x86_64-linux-gnu/libnss_files.so.2 /lib/x86_64-linux-gnu/libnss_dns.so.2 "$OUT/lib/"
strip --strip-unneeded "$OUT"/lib/*.so* 2>/dev/null || true
strip "$OUT"/libexec/* 2>/dev/null || true

for e in "$OUT"/libexec/*; do
  cat > "$OUT/bin/$(basename "$e")" <<'LAUNCH'
#!/usr/bin/env bash
# Runs the real binary in ../libexec through the bundled dynamic loader, so
# it links against the glibc, libstdc++ and everything else in ../lib rather
# than whatever this machine has. Nothing needs installing.
HERE="$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")/.." && pwd)"
exec "$HERE/lib/ld-linux-x86-64.so.2" --library-path "$HERE/lib" \
  "$HERE/libexec/$(basename "${BASH_SOURCE[0]}")" "$@"
LAUNCH
  chmod +x "$OUT/bin/$(basename "$e")"
done

# The viewer is a static Rust binary needing only glibc 2.28; it runs as is.
cp "$RERUN_BIN" "$OUT/rerun"

cat > "$OUT/README" <<README
mario-lp -- mario built for the rover, packed with every library it needs,
glibc and libstdc++ included, so it runs on an older Ubuntu as it is.
Nothing here needs installing.

  bin/<name>      launchers: $BINS rs-enumerate-devices
  libexec/, lib/  the real binaries and their libraries -- run bin/, not these
  rerun           the Rerun viewer (needs nothing from lib/)

Use it with a checkout next to it (stellaconf.yaml, orb_vocab.fbow, config/,
run_rover.sh):

  ./rerun --serve-grpc --port 9876                          # terminal 1
  cd ../mario                                               # terminal 2
  MARIO_BIN=\$PWD/../mario-lp/bin/mario SERIAL=<nucleo port> ./run_rover.sh waypoints.txt

Built from $(git -C "$REPO_DIR" rev-parse --short HEAD) on $(lsb_release -ds 2>/dev/null || uname -sr) $(uname -m), $(date +%F).
README

echo ">> self-check: every library must come from inside the bundle"
outside=$(cd "$OUT" && LD_DEBUG=libs lib/ld-linux-x86-64.so.2 --library-path lib libexec/mario --help 2>&1 \
  | awk '/calling init:/ { print $NF }' | grep -vc '^lib/' || true)
[[ "$outside" == 0 ]] || { echo "!! $outside libraries resolved outside the bundle" >&2; exit 1; }
"$OUT/bin/fsm_test" | tail -1
echo ">> $(du -sh "$OUT" | cut -f1) in $OUT"

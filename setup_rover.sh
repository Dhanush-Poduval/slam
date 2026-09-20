#!/usr/bin/env bash
# setup_rover.sh -- prepare a fresh Ubuntu 24.04 x86-64 machine (the
# LattePanda) to build and run mario. Run once, as the user who will run the
# rover, with mario-deps.tgz in $HOME: the dependency tree prebuilt on a dev
# box that followed docs/BUILD_UBUNTU.md, packed there with
#
#   tar czf mario-deps.tgz -C ~ mario-deps/prefix mario-deps/env.sh \
#     mario-deps/mpi_shim.cmake mario-deps/src/cmake-3.31.6-linux-x86_64 \
#     mario-deps/src/librealsense/config/99-realsense-libusb.rules
#
# and carried over with scp. Then on the rover:   ./setup_rover.sh
#
# sudo is asked for three things: apt, the RealSense udev rule, the dialout
# group. Everything else lands in $HOME. Log out and back in afterwards for
# the group change to take.
#
# Environment:
#   DEPS_TGZ   (default ~/mario-deps.tgz)
#   REPO_URL   (default https://github.com/swetank18/mario)
#   REPO_DIR   (default ~/mario)
set -euo pipefail

DEPS_TGZ="${DEPS_TGZ:-$HOME/mario-deps.tgz}"
REPO_URL="${REPO_URL:-https://github.com/swetank18/mario}"
REPO_DIR="${REPO_DIR:-$HOME/mario}"

if [[ "$(uname -m)" != x86_64 ]]; then
  echo "!! the prebuilt tree is x86-64 and this is $(uname -m);" \
       "follow docs/BUILD_UBUNTU.md instead" >&2
  exit 1
fi
[[ -f "$DEPS_TGZ" ]] || { echo "!! $DEPS_TGZ not found" >&2; exit 1; }

echo ">> apt packages"
sudo apt-get install -y build-essential git pkg-config libopencv-dev \
  libopencv-contrib-dev libeigen3-dev libpcl-dev libyaml-cpp-dev libspdlog-dev \
  libzmq3-dev libglew-dev libsqlite3-dev libusb-1.0-0-dev nlohmann-json3-dev \
  libboost-all-dev libgl1-mesa-dev python3-venv

echo ">> prebuilt dependency tree -> $HOME/mario-deps"
tar xzf "$DEPS_TGZ" -C "$HOME"
# env.sh names the home it was built in.
sed -i "s#/home/swetank#$HOME#g" "$HOME/mario-deps/env.sh"
# shellcheck disable=SC1091
source "$HOME/mario-deps/env.sh"

echo ">> RealSense udev rule, so the camera opens without root"
sudo cp "$HOME/mario-deps/src/librealsense/config/99-realsense-libusb.rules" \
  /etc/udev/rules.d/
sudo udevadm control --reload-rules && sudo udevadm trigger

echo ">> serial port access for $USER"
sudo usermod -aG dialout "$USER"

echo ">> Rerun viewer -> $HOME/venv"
python3 -m venv "$HOME/venv"
"$HOME/venv/bin/pip" install -q rerun-sdk==0.28.1

echo ">> mario -> $REPO_DIR"
if [[ -d "$REPO_DIR/.git" ]]; then
  git -C "$REPO_DIR" pull --ff-only
else
  git clone "$REPO_URL" "$REPO_DIR"
fi
cd "$REPO_DIR"
# Optimised: the mapping pipeline is ~40x slower unoptimised and cannot keep
# up with the camera. CMakeLists.txt hardcodes Debug, so it goes in via flags.
cmake -S . -B build-rel -DCMAKE_CXX_FLAGS="-O2 -DNDEBUG" \
  -DCMAKE_PREFIX_PATH="$PREFIX;$PREFIX/share/ompl" \
  -DCMAKE_PROJECT_INCLUDE_BEFORE="$HOME/mario-deps/mpi_shim.cmake"
# Parallelism bounded by memory, not cores: mario.cpp pulls in PCL, OMPL and
# rerun and wants about 2 GB per compiler, so four jobs on a 4 GB board is
# an OOM kill rather than a faster build.
MEM_GB=$(awk '/MemTotal/ { printf "%d", $2 / 1048576 }' /proc/meminfo)
JOBS=$(( MEM_GB / 2 ))
(( JOBS < 1 )) && JOBS=1
(( JOBS > $(nproc) )) && JOBS=$(nproc)
cmake --build build-rel -j"$JOBS"
(cd build-rel && ctest --output-on-failure)

cat <<DONE

>> done. Log out and back in (dialout), then every time:
     cd $REPO_DIR && source ~/mario-deps/env.sh
   bench:
     rs-enumerate-devices                          camera on USB 3.x?
     ls /dev/serial/by-id/                         which port is the Nucleo?
     ./build-rel/serial_test <that port> 0 0       streaming, no (NO FIX)?
   run, with  ~/venv/bin/rerun --serve-grpc --port 9876  in another terminal:
     SERIAL=<that port> ./run_rover.sh waypoints.txt
   (a LattePanda's own Arduino is /dev/ttyACM0, the run_rover.sh default, so
   name the Nucleo's port explicitly there.)
DONE

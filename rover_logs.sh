#!/usr/bin/env bash
# rover_logs.sh -- two live windows on the run rover_launch.sh is logging to
# ~/mario-logs/mario.log: the whole log, and just what the rover is doing
# (state, the drive command sent to the Tarzan, clipping, faults). Open it
# before or after starting mario; the windows follow new runs.
LOG="$HOME/mario-logs/mario.log"
mkdir -p "$(dirname "$LOG")"; touch "$LOG"
export DISPLAY="${DISPLAY:-:1}"
gnome-terminal --title="mario: full log" -- bash -c "tail -n 200 -F '$LOG'; exec bash"
gnome-terminal --title="mario: state + motor commands" -- bash -c \
  "tail -n 200 -F '$LOG' | grep --line-buffered -E 'STATE|MOTOR|BOARD|GPS |SLAM |OBSTACLE|WAYPOINT|State:|clipped|Waypoint:|mission|ERROR|error|FAULT|ESTOP'; exec bash"

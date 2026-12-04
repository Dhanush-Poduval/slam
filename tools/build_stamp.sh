#!/usr/bin/env bash
# build_stamp.sh -- write BUILD_INFO: which commit a mario binary was built
# from, and whether every commit the rover must carry is in it.
#
#   tools/build_stamp.sh <out-file> [repo-dir]
#
# CMake runs it after every successful build of mario (build-rel/BUILD_INFO),
# bundle_rover.sh copies that file into the bundle, and rover_launch.sh reads
# it and refuses to start a build that is missing a required commit.
#
# On 2026-12-04 the team test ran a build whose branch did not hold the merge
# of Dhanush-Poduval/slam, and nobody could tell from the rover. To require
# another commit before every run, add it to REQUIRED below.
set -uo pipefail

OUT="${1:?usage: $0 <out-file> [repo-dir]}"
REPO="${2:-$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)}"

# <commit> <what it is> -- one per line.
REQUIRED="
b612958 merge of Dhanush-Poduval/slam
"

g() { git -C "$REPO" "$@" 2>/dev/null; }

commit="$(g rev-parse HEAD || echo unknown)"
branch="$(g rev-parse --abbrev-ref HEAD || echo unknown)"
if [[ -n "$(g status --porcelain --untracked-files=no)" ]]; then
  dirty="yes ($(g status --porcelain --untracked-files=no | awk '{print $2}' | paste -sd' '))"
else
  dirty="no"
fi

missing=""
while read -r c what; do
  [[ -z "$c" ]] && continue
  g merge-base --is-ancestor "$c" HEAD || missing+="${missing:+; }$c ($what)"
done <<< "$REQUIRED"

{
  echo "commit=$commit"
  echo "branch=$branch"
  echo "uncommitted=$dirty"
  echo "built=$(date '+%F %T')"
  echo "missing=${missing:-none}"
} > "$OUT.tmp" && mv "$OUT.tmp" "$OUT"

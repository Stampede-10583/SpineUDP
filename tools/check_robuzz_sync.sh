#!/usr/bin/env bash
# Checks that the Robuzz copy of the Spine core matches this repo (work order v4, section 3).
#
#   tools/check_robuzz_sync.sh [path to the Robuzz checkout]     (default ../Modernized-2025-Robuzz-Code)
#
# Compares the files the robot project copies verbatim (the library, frc.robot.reference and
# frc.robot.clocktest), the
# two pulser files after their package rename, and reports SpineConstants.kSpineUdpCommit. Exit 0
# when every file matches, 1 otherwise. Read-only.
set -u
here="$(cd "$(dirname "$0")/.." && pwd)"
robuzz="${1:-$here/../Modernized-2025-Robuzz-Code}"
src="$here/src/main/java"
dst="$robuzz/src/main/java"
[ -d "$dst" ] || { echo "no Robuzz checkout at $robuzz"; exit 1; }
fail=0
check() { # $1 = path under src/main/java in both repos
  if [ ! -f "$dst/$1" ]; then echo "MISSING  $1"; fail=1
  elif cmp -s "$src/$1" "$dst/$1"; then echo "same     $1"
  else echo "DIFFERS  $1"; fail=1; fi
}
for f in frc/lib/SpineUDP/SpineUDP.java frc/lib/SpineUDP/PrimitiveSwerveOdometry.java; do check "$f"; done
for f in "$src"/frc/robot/reference/*.java "$src"/frc/robot/clocktest/*.java; do check "${f#$src/}"; done
for f in BenchTriggerPulser TriggerSpacing; do
  a="$src/frc/robot/bench/$f.java"; b="$dst/frc/robot/spine/$f.java"
  if [ ! -f "$b" ]; then echo "MISSING  frc/robot/spine/$f.java"; fail=1
  elif diff -q <(sed -e 's/^package frc\.robot\.bench;/package frc.robot.spine;/' \
      -e 's/^ \* Stream 3 driver for the bench RIO:/ * Stream 3 driver (copied from the SpineUDP bench, frc.robot.bench):/' \
      "$a") "$b" >/dev/null; then
    echo "same     frc/robot/spine/$f.java (package renamed, copy note)"
  else echo "DIFFERS  frc/robot/spine/$f.java"; fail=1; fi
done
c="$(grep -o 'kSpineUdpCommit = "[^"]*"' "$dst/frc/robot/spine/SpineConstants.java" | cut -d'"' -f2)"
echo "Robuzz says it was synced from SpineUDP $c; this checkout is $(git -C "$here" rev-parse --short HEAD)"
[ $fail -eq 0 ] && echo "RESULT: in sync" || echo "RESULT: OUT OF SYNC"
exit $fail

#!/bin/sh
# Checks that the app's Ruby gives in PicoRuby the commands it gives in CRuby:
# builds a PicoRuby for this PC with picoruby-slam_core (test/picoruby_host.rb,
# 32-bit Integers as on the rover) in R2P2-ESP32's picoruby checkout, records
# a sim/run.rb run, and replays it there (test/replay.rb).
#
#   firmware/picoruby/slam-standalone/test/replay.sh path/to/R2P2-ESP32 [sim/run.rb options]
set -e
[ -n "$1" ] || { echo "usage: $0 path/to/R2P2-ESP32 [sim/run.rb options]" >&2; exit 2; }
r2p2=$(cd "$1" && pwd)
shift
here=$(cd "$(dirname "$0")/.." && pwd)
picoruby="$r2p2/components/picoruby-esp32/picoruby"
work=$(mktemp -d)
trap 'rm -rf "$work"' EXIT

echo "Building PicoRuby (build/slam-standalone-host) ..."
(cd "$picoruby" && MRUBY_CONFIG="$here/test/picoruby_host.rb" rake -j"$(nproc)" >"$work/build.log" 2>&1) ||
  { tail -30 "$work/build.log"; exit 1; }

# the files as bin/install puts them on the rover
mkdir "$work/app"
cp "$here"/app/*.rb "$work/app/"
cp "$here/app/config.example.rb" "$work/app/config.rb"
for f in rover_config drive odometry encoder; do cp "$here/../../ruby/packages/rover/$f.rb" "$work/app/"; done

ruby "$here/sim/run.rb" --record "$work/record.txt" "$@" | tail -1
"$picoruby/build/slam-standalone-host/bin/picoruby" "$here/test/replay.rb" "$work/record.txt" "$work/app"

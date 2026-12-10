# frozen_string_literal: true

# Builds slam_core (the mrbgem's C, with its posix port) as a CRuby extension,
# so sim/run.rb and test/compare.rb run the rover's SLAM and planner on a PC.
# sim/slam_core.rb builds it on first use.
require "mkmf"

$CFLAGS << " -O2 -std=gnu99 -Wall -Wno-unused-function"
create_makefile("slam_core")

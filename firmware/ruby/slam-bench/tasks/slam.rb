# frozen_string_literal: true

require "memory"
require "task"
require_relative "../slam_setup"

# The SLAM side, a VM of its own on core 1 (main.rb's SLAM_CORE): it builds
# the map, then runs a SLAM step (match and insert, int_slam.rb) on every
# scan main.rb sends on :scans after "start", answering on :poses with the
# error and how long the step took. "end" stops it.
scans = Task::Queue.new(:scans, 2)
poses = Task::Queue.new(:poses, 8)
scans.pop # "start": main.rb's benchmarks on one core come first
map = SlamSetup.build_int_map
matcher = IntSlam::Matcher.new
poses.push("ready on core #{Task.core}, heap #{Memory.heap[:free] / 1024} KB free")
loop do
  msg = scans.pop
  break if msg == "end"

  t = Process.clock_gettime(Process::CLOCK_MONOTONIC)
  pose = SlamSetup.int_step(map, matcher, msg)
  ms = (Process.clock_gettime(Process::CLOCK_MONOTONIC) - t) * 1000
  e_mm, e_deg = SlamSetup.int_error(map, pose)
  poses.push(format("step %.1f ms on core %d, error %.1f mm %.2f deg", ms, Task.core, e_mm, e_deg))
end

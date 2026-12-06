# frozen_string_literal: true

require "memory"
require "task"
require_relative "bench"

# Checks, on the XIAO ESP32-S3 itself, whether host/ruby-slam's SLAM can run
# on the rover in Ruby (espinel): how fast Float is, how much memory a map
# takes, whether a scan crosses Task::Queue, how long one scan match takes,
# and whether a match on core 1 leaves a 10 ms control loop on the other
# core on time. Nothing is driven; no wiring needed.

# The slam task's core. main is not pinned and starts on core 0, which is
# also where ESP-IDF puts Wi-Fi.
SLAM_CORE = 1

def kb(bytes)
  "#{Bench.f(bytes / 1024.0, 1)} KB"
end

def free_bytes
  Memory.heap[:free]
end

# Internal RAM, which FreeRTOS (task stacks, queues) and Wi-Fi need: with
# PSRAM, malloc still puts blocks under 16 KB there first
def internal_line
  h = Memory.heap(:internal)
  "internal RAM #{kb(h[:free])} free (largest block #{kb(h[:largest_free_block])}, least free #{kb(h[:minimum_free])})"
end

# 2. Bytes a cell takes in each kind of map array, each made and dropped in
# turn (without PSRAM the internal heap holds little more than one)
def memory_bench(n = 5_000)
  puts "== memory, bytes per element (#{n} elements)"
  puts "  #{Memory.report.lines.first.strip}"
  spiram = Memory.heap(:spiram)[:total]
  puts "  PSRAM: #{spiram.zero? ? "none (CONFIG_SPIRAM off)" : kb(spiram)}"
  per = {}
  [["Array of Float", -> { Array.new(n, 0.0) }], ["Array of Integer", -> { Array.new(n, 0) }],
   ["Array of true/false", -> { Array.new(n, false) }], ["String of bytes", -> { "\0".b * n }]].each do |name, make|
    GC.start
    before = free_bytes
    made = make.call
    per[name] = (before - free_bytes).to_f / n
    made = nil
    puts "  #{name.ljust(22)} #{Bench.f(per[name], 2).rjust(6)}"
  end
  cells = 534 * 534 # host/ruby-slam's map: 16 m at 3 cm
  host = cells * (2 * per["Array of Float"] + per["Array of true/false"])
  bytes = cells * 2 * per["String of bytes"]
  puts "  16 m map at 3 cm (#{cells} cells): as on the host (2 Float + 1 bool arrays) #{kb(host)}, " \
       "two byte fields #{kb(bytes)}"
end

# 5. A 10 ms loop like the wheel control on this core, measuring how late
# each tick wakes. Every 12 ticks (the X2's 8 Hz) it hands a scan to
# work.call; poll.call is asked for results every tick.
def control_loop(seconds, work = nil, poll = nil)
  period = 0.010
  ticks = (seconds / period).round
  late_max = 0.0
  late_sum = 0.0
  start = Bench.now
  t = start
  ticks.times do |k|
    t += period
    dt = t - Bench.now
    sleep dt if dt > 0
    late = Bench.now - t
    late = 0.0 if late < 0
    late_max = late if late > late_max
    late_sum += late
    work&.call if (k % 12).zero?
    poll&.call
  end
  [late_max * 1000, late_sum * 1000 / ticks]
end

def parallel_bench(slam, scans, poses)
  puts "== two cores: a 10 ms loop here, scan matching on core #{SLAM_CORE}"
  scan = ScanCodec.encode(SlamSetup::GUESS, SlamSetup.scan)
  max, mean = control_loop(2.0)
  puts "  loop alone on core #{Task.core}:            late at most #{Bench.f(max)} ms, mean #{Bench.f(mean, 3)} ms"

  map, matcher = Bench.int_matching(1)
  max, mean = control_loop(2.0, -> { SlamSetup.int_step(map, matcher, scan) })
  puts "  SLAM steps in the loop itself (one core): late at most #{Bench.f(max)} ms, mean #{Bench.f(mean, 3)} ms"
  map = nil
  matcher = nil
  puts "  #{internal_line}"
  GC.start
  puts "  after GC.start: #{internal_line}"

  scans.push("start")
  ready = poses.pop(timeout: 60)
  puts "  slam task: #{ready || "no answer in 60 s"}"
  sent = 0
  got = 0
  waiting = false
  sent_at = 0.0
  latency_max = 0.0
  latency_sum = 0.0
  lines = []
  push = lambda do
    next if waiting # one scan at a time, as the rover would: the next waits for this one

    scans.push(scan)
    sent += 1
    sent_at = Bench.now
    waiting = true
  end
  poll = lambda do
    line = poses.pop(timeout: 0)
    next if line.nil?

    lat = (Bench.now - sent_at) * 1000
    latency_max = lat if lat > latency_max
    latency_sum += lat
    got += 1
    waiting = false
    lines << line if lines.size < 3
  end
  max, mean = control_loop(10.0, push, poll)
  puts "  loop with slam on core #{SLAM_CORE} (loop on core #{Task.core}): late at most #{Bench.f(max)} ms, mean #{Bench.f(mean, 3)} ms"
  puts "  scans sent #{sent}, results #{got} in 10 s; scan -> pose " \
       "#{got.zero? ? "-" : Bench.f(latency_sum / got, 1)} ms mean, #{Bench.f(latency_max, 1)} ms at most"
  lines.each { |l| puts "    slam: #{l}" }
  scans.push("end")
  slam.join(5)
  puts "  #{Memory.report.lines.first.strip}"
  puts "  #{internal_line}"
end

puts "ruby-slam-bench on core #{Task.core}"
puts internal_line
# The task, its stack and the queues come first, while internal RAM is free:
# with PSRAM, malloc keeps putting Ruby's small objects in internal RAM until
# it is used up, after which a 32 KB stack no longer fits (FreeRTOS takes
# stacks and queues from internal RAM only). The task waits for "start".
scans = Task::Queue.new(:scans, 2)
poses = Task::Queue.new(:poses, 8)
slam = Task.new(:slam, core: SLAM_CORE, stack_size: 32 * 1024)
puts "slam task started: #{internal_line}"
Bench.arith
memory_bench
Bench.codec
Bench.matching
Bench.int_matching
Bench.int_profile
parallel_bench(slam, scans, poses)
puts "done"

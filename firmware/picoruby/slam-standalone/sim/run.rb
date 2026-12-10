# frozen_string_literal: true

# Runs the rover's Brain (app/brain.rb, app/navigator.rb: the Ruby the rover
# runs) with SlamCore (the mrbgem's C, as a CRuby extension) against
# host/slam's simulated rover in its sample room, faster than real time: the
# odometry goes to Brain#sense as main.rb gives it (each sample at its own
# time: the simulated rover reports it every 20 ms, the rover's wheel loop
# every 10 ms), the X2's bytes to SlamCore.feed every CONTROL_PERIOD_MS as
# the rover's X2 task does, and Brain's commands drive the rover. Prints how close the rover really came to each
# end, as firmware/ruby/slam-standalone/sim/run.rb does.
#
#   ruby firmware/picoruby/slam-standalone/sim/run.rb [--goal X,Y] [--seconds 120] [--seed 1] [--obstacle]
#        [--plan-ms 300]   # each plan comes this long after it is asked for, as from the rover's planner task
#        [--record FILE]   # writes what Brain was given and what it answered, for test/replay.rb
require "optparse"
require_relative "slam_core"
$LOAD_PATH.unshift(SlamCoreBuild::BUILD) # require "slam_core" in app/
require_relative "../../../../host/slam/lib/rover_slam"
require_relative "../../../ruby/packages/rover/rover_config"
require_relative "../app/standalone_config"
require_relative "../app/brain"

opts = { goal: [2.3, 1.5], seconds: 120.0, seed: 1, obstacle: false, plan_ms: 0, record: nil }
OptionParser.new do |o|
  o.on("--goal X,Y", Array) { |v| opts[:goal] = v.map(&:to_f) }
  o.on("--seconds S", Float) { |v| opts[:seconds] = v }
  o.on("--seed N", Integer) { |v| opts[:seed] = v }
  o.on("--obstacle", "drop a box on the way back") { opts[:obstacle] = true }
  o.on("--plan-ms MS", Integer, "plans come this long after they are asked for") { |v| opts[:plan_ms] = v }
  o.on("--record FILE", "for test/replay.rb (not with --plan-ms)") { |v| opts[:record] = v }
end.parse!
abort "--record plans at once: leave out --plan-ms" if opts[:record] && opts[:plan_ms].positive?

# One line per event: "G x y" the goal, "B t_ms hex" the X2's bytes,
# "O t_ms x y theta running" the odometry, "C t_ms v w" a command
rec = opts[:record] && File.open(opts[:record], "w")
f17 = ->(x) { format("%.17g", x) }
rec&.puts "G #{f17[opts[:goal][0]]} #{f17[opts[:goal][1]]}"

world = RoverSlam::World.sample_room
rover = RoverSlam::SimRover.new(world, seed: opts[:seed])
brain = Brain.new(FPose.new(opts[:goal][0], opts[:goal][1], 0.0))
SlamCore._defer_plans(opts[:plan_ms].positive?)
plan_due = nil
odom = nil
bytes = "".b
dt = CONTROL_PERIOD_MS / 1000.0
min_clearance = Float::INFINITY
legs = 0
dropped = false
step_ms = []
plan_ms = []
wall = Process.clock_gettime(Process::CLOCK_MONOTONIC)

(opts[:seconds] / dt).round.times do
  rover.step(dt).each do |pkt|
    case (p = RoverSlam::Protocol.decode(pkt))
    when RoverSlam::Protocol::Odom then odom = p
    when RoverSlam::Protocol::Lidar then bytes << p.bytes
    end
  end
  t_ms = rover.t_ms
  # the X2 task: what came since the last read
  rec&.puts "B #{t_ms} #{bytes.unpack1("H*")}"
  if SlamCore.feed(bytes, t_ms).positive?
    s = SlamCore.stats
    step_ms << s[6] / 1000.0
    plan_ms << s[10] / 1000.0 if s[10].positive?
  end
  bytes = "".b
  # the planner task
  if opts[:plan_ms].positive?
    busy = SlamCore.plan_state == SlamCore::PLAN_BUSY
    plan_due = t_ms + opts[:plan_ms] if busy && plan_due.nil?
    if plan_due && t_ms >= plan_due
      SlamCore._run_plan
      plan_due = nil
    end
  end

  # main.rb's pass: the odometry, then the command when due
  if odom
    rec&.puts "O #{odom.t_ms} #{f17[odom.x]} #{f17[odom.y]} #{f17[odom.theta]} #{t_ms >= 1000 ? 1 : 0}"
    brain.sense(odom.t_ms, odom.x, odom.y, odom.theta, t_ms >= 1000)
    odom = nil
  end
  if brain.command_due?(t_ms)
    rec&.puts "C #{t_ms} #{f17[brain.v]} #{f17[brain.w]}"
    rover.command(brain.v, brain.w)
  end

  truth = rover.truth
  world.segments.each do |x1, y1, x2, y2|
    ex = x2 - x1
    ey = y2 - y1
    u = (((truth.x - x1) * ex + (truth.y - y1) * ey) / (ex * ex + ey * ey)).clamp(0.0, 1.0)
    d = Math.hypot(truth.x - (x1 + u * ex), truth.y - (y1 + u * ey)) - RoverSlam::Config::ROBOT_RADIUS_M
    min_clearance = d if d < min_clearance
  end
  if brain.nav.legs > legs
    legs = brain.nav.legs
    target = legs.odd? ? opts[:goal] : [0.0, 0.0]
    err = Math.hypot(truth.x - target[0], truth.y - target[1])
    puts format("leg %d at %.1f s: %.3f m from the %s (truth)", legs, t_ms / 1000.0, err, legs.odd? ? "goal" : "start")
  end
  # as bin/rover simulate --obstacle: a 30 cm box in the middle of the path back,
  # once the rover is on it
  if opts[:obstacle] && !dropped && legs == 1 && brain.nav.state == Navigator::DRIVING
    path_x = brain.nav.path_x
    path_y = brain.nav.path_y
    mid = path_x.size / 2
    mx = path_x[mid]
    my = path_y[mid]
    world.segments.push([mx - 0.15, my - 0.15, mx + 0.15, my - 0.15], [mx + 0.15, my - 0.15, mx + 0.15, my + 0.15],
                        [mx + 0.15, my + 0.15, mx - 0.15, my + 0.15], [mx - 0.15, my + 0.15, mx - 0.15, my - 0.15])
    dropped = true
    puts format("dropped a box at (%.2f, %.2f)", mx, my)
  end
  puts "#{format("%6.1f s", t_ms / 1000.0)}  #{brain.status}" if t_ms % 10_000 < CONTROL_PERIOD_MS
end

rec&.close
t = rover.truth
pose = brain.pose_now
puts format("end: truth (%.3f, %.3f)  SLAM %s  error %.3f m", t.x, t.y, pose, Math.hypot(pose.x - t.x, pose.y - t.y))
puts format("%d legs; closest to a wall %.3f m; SLAM step %.2f ms mean, %.2f ms at most; plan %.2f ms at most " \
            "(C on this PC); %.1f s of wall time",
            legs, min_clearance, step_ms.sum / [step_ms.size, 1].max, step_ms.max || 0.0, plan_ms.max || 0.0,
            Process.clock_gettime(Process::CLOCK_MONOTONIC) - wall)

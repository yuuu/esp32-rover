# frozen_string_literal: true

# Runs the slam VM's Brain in CRuby against host/slam's simulated rover
# (SimRover in its sample room), faster than real time: the rover's odometry
# and X2 bytes go into Brain#sense every SENSE_PERIOD_MS, as main.rb sends
# them, and Brain's commands drive the rover. Prints how close the rover
# really came to each end, as host/slam's bin/rover simulate --goal does.
#
#   ruby firmware/ruby/slam-standalone/sim/run.rb [--goal X,Y] [--seconds 120] [--seed 1] [--obstacle]
require "optparse"
require_relative "../../../../host/slam/lib/rover_slam"
require_relative "../brain"
require_relative "../sense"

opts = { goal: [2.3, 1.5], seconds: 120.0, seed: 1, obstacle: false }
OptionParser.new do |o|
  o.on("--goal X,Y", Array) { |v| opts[:goal] = v.map(&:to_f) }
  o.on("--seconds S", Float) { |v| opts[:seconds] = v }
  o.on("--seed N", Integer) { |v| opts[:seed] = v }
  o.on("--obstacle", "drop a box on the way back") { opts[:obstacle] = true }
end.parse!

world = RoverSlam::World.sample_room
rover = RoverSlam::SimRover.new(world, seed: opts[:seed])
brain = Brain.new(IntSlam::FPose.new(opts[:goal][0], opts[:goal][1], 0.0))
odom = [0.0, 0.0, 0.0]
bytes = "".b
dt = 0.01
min_clearance = Float::INFINITY
arrivals = []
legs = 0
dropped = false
step_ms = []
wall = Process.clock_gettime(Process::CLOCK_MONOTONIC)

(opts[:seconds] / dt).round.times do |k|
  rover.step(dt).each do |pkt|
    case (p = RoverSlam::Protocol.decode(pkt))
    when RoverSlam::Protocol::Odom then odom = [p.x, p.y, p.theta]
    when RoverSlam::Protocol::Lidar then bytes << p.bytes
    end
  end
  t_ms = rover.t_ms
  next unless (k % (SENSE_PERIOD_MS / 10)).zero?

  # through the same message main.rb sends, so its rounding counts too
  msg = Sense::Message.new(Sense.encode(t_ms, *odom, Sense::RUN, bytes))
  bytes = "".b
  scans = brain.slam.scans
  brain.sense(msg.t_ms, msg.x, msg.y, msg.theta, t_ms >= 1000, msg.bytes)
  step_ms << brain.last_step_ms if brain.slam.scans > scans
  rover.command(brain.v, brain.w) if brain.command_due?(t_ms)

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
    arrivals << [legs, t_ms / 1000.0, err]
    puts format("leg %d at %.1f s: %.3f m from the %s (truth)", legs, t_ms / 1000.0, err, legs.odd? ? "goal" : "start")
  end
  # as bin/rover simulate --obstacle: a 30 cm box in the middle of the path back,
  # once the rover is on it
  if opts[:obstacle] && !dropped && legs == 1 && brain.nav.state == Navigator::DRIVING
    planner = brain.nav.instance_variable_get(:@planner)
    mid = planner.path_x.size / 2
    mx = planner.path_x[mid]
    my = planner.path_y[mid]
    world.segments.push([mx - 0.15, my - 0.15, mx + 0.15, my - 0.15], [mx + 0.15, my - 0.15, mx + 0.15, my + 0.15],
                        [mx + 0.15, my + 0.15, mx - 0.15, my + 0.15], [mx - 0.15, my + 0.15, mx - 0.15, my - 0.15])
    dropped = true
    puts format("dropped a box at (%.2f, %.2f)", mx, my)
  end
  # every 10 s: t_ms only lands here every SENSE_PERIOD_MS, not always on a multiple of 10 s
  puts "#{format("%6.1f s", t_ms / 1000.0)}  #{brain.status}" if t_ms % 10_000 < SENSE_PERIOD_MS
end

t = rover.truth
pose = brain.pose_now
puts format("end: truth (%.3f, %.3f)  SLAM %s  error %.3f m", t.x, t.y, pose, Math.hypot(pose.x - t.x, pose.y - t.y))
puts format("%d legs; closest to a wall %.3f m; SLAM step %.1f ms mean, %.1f ms at most (CRuby); %.1f s of wall time",
            legs, min_clearance, step_ms.sum / [step_ms.size, 1].max, step_ms.max || 0.0,
            Process.clock_gettime(Process::CLOCK_MONOTONIC) - wall)

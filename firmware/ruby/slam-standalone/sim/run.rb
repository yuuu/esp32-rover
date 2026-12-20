# frozen_string_literal: true

# Runs the slam VM's Brain and main's Controller in CRuby against host/slam's
# simulated rover (SimRover in its sample room), faster than real time: the
# rover's odometry and X2 bytes go into Brain#sense every SENSE_PERIOD_MS, as
# main.rb sends them, Brain's reports go to the Controller, and the
# Controller's commands drive the rover. Prints how close the rover really
# came to each end, as host/slam's bin/rover simulate --goal does.
#
# By default a route to --goal is stored, and the rover shuttles from 1 s on.
# With --teach nothing is stored: an operator drives the rover to the goal
# with the page's arrows (/api/cmd, looking at where it really is), sets the
# goal there, sends it back to the start, and starts the shuttle, all through
# Controller#api as the page does.
#
#   ruby firmware/ruby/slam-standalone/sim/run.rb [--goal X,Y] [--seconds 120] [--seed 1] [--obstacle] [--teach]
require "optparse"
require_relative "../../../../host/slam/lib/rover_slam"
require_relative "../brain"
require_relative "../sense"
require_relative "../controller"

opts = { goal: [2.3, 1.5], seconds: 120.0, seed: 1, obstacle: false, teach: false }
OptionParser.new do |o|
  o.on("--goal X,Y", Array) { |v| opts[:goal] = v.map(&:to_f) }
  o.on("--seconds S", Float) { |v| opts[:seconds] = v }
  o.on("--seed N", Integer) { |v| opts[:seed] = v }
  o.on("--obstacle", "drop a box on the way back") { opts[:obstacle] = true }
  o.on("--teach", "drive to the goal with the arrows first, set it, go home, then shuttle") { opts[:teach] = true }
end.parse!

# --teach: the operator's way to the goal in the sample room, around the box
TEACH_WAYPOINTS = [[1.8, 0.0], [1.8, 1.5], [2.3, 1.5]].freeze

world = RoverSlam::World.sample_room
rover = RoverSlam::SimRover.new(world, seed: opts[:seed])
brain = Brain.new
controller = Controller.new(opts[:teach] ? nil : [opts[:goal][0], opts[:goal][1], 0.0])
controller.autostart(1.0) unless opts[:teach]
goal = opts[:goal] # where the shuttle's goal really is
odom = [0.0, 0.0, 0.0]
bytes = "".b
dt = 0.01
min_clearance = Float::INFINITY
legs = 0
dropped = false
step_ms = []
wall = Process.clock_gettime(Process::CLOCK_MONOTONIC)
phase = opts[:teach] ? :drive : :shuttle
waypoint = 0
settle_until = 0.0
ticks = 0

# What the operator presses, looking at the rover: turn toward the next waypoint, then forward
operate = lambda do |truth|
  wx, wy = TEACH_WAYPOINTS[waypoint]
  if Math.hypot(wx - truth.x, wy - truth.y) < 0.04
    waypoint += 1
    return "s" if waypoint == TEACH_WAYPOINTS.size

    wx, wy = TEACH_WAYPOINTS[waypoint]
  end
  err = RoverSlam::Pose.wrap(Math.atan2(wy - truth.y, wx - truth.x) - truth.theta)
  return err.positive? ? "l" : "r" if err.abs > 8 * Math::PI / 180

  "f"
end

(opts[:seconds] / dt).round.times do |k|
  rover.step(dt).each do |pkt|
    case (p = RoverSlam::Protocol.decode(pkt))
    when RoverSlam::Protocol::Odom then odom = [p.x, p.y, p.theta]
    when RoverSlam::Protocol::Lidar then bytes << p.bytes
    end
  end
  t_ms = rover.t_ms
  t = t_ms / 1000.0
  truth = rover.truth

  # the page: an arrow every 150 ms while driving by hand
  if phase == :drive && t >= 1.0 && (ticks % 15).zero?
    d = operate.call(truth)
    controller.api("cmd", "d=#{d}", t)
    if d == "s"
      phase = :settle
      settle_until = t + 1.0
    end
  end
  # a moment later, standing still: the goal is here, and back to the start
  if phase == :settle && t >= settle_until
    controller.api("goal", "", t)
    goal = [truth.x, truth.y]
    puts format("%.1f s: goal set at (%.3f, %.3f), truth (%.3f, %.3f)", t, controller.gx, controller.gy, truth.x, truth.y)
    controller.api("home", "", t)
    phase = :home
  end
  ticks += 1

  if (k % (SENSE_PERIOD_MS / 10)).zero?
    # through the same message main.rb sends, so its rounding counts too
    msg = Sense::Message.new(Sense.encode(t_ms, *odom, controller.mode, controller.has_goal?,
                                          controller.sx, controller.sy, controller.stheta,
                                          controller.gx, controller.gy, controller.gtheta, bytes))
    bytes = "".b
    scans = brain.slam.scans
    brain.sense(msg.t_ms, msg.x, msg.y, msg.theta, msg.mode, msg.has_goal?,
                IntSlam::FPose.new(msg.sx, msg.sy, msg.stheta),
                IntSlam::FPose.new(msg.gx, msg.gy, msg.gtheta), msg.bytes)
    step_ms << brain.last_step_ms if brain.slam.scans > scans
    controller.report(brain.report, t, 0.0, 0.0, t_ms) if brain.command_due?(t_ms)
  end
  controller.tick(t)
  if phase == :home && controller.mode == Sense::MANUAL
    puts format("%.1f s: back on the start: %.3f m and %.1f deg off (truth)", t, Math.hypot(truth.x, truth.y),
                RoverSlam::Pose.wrap(truth.theta) * 180 / Math::PI)
    controller.api("start", "", t)
    phase = :shuttle
  end
  if controller.commanded?(t)
    rover.command(*controller.wheels(t))
  else
    rover.command(0.0, 0.0)
  end

  world.segments.each do |x1, y1, x2, y2|
    ex = x2 - x1
    ey = y2 - y1
    u = (((truth.x - x1) * ex + (truth.y - y1) * ey) / (ex * ex + ey * ey)).clamp(0.0, 1.0)
    d = Math.hypot(truth.x - (x1 + u * ex), truth.y - (y1 + u * ey)) - RoverSlam::Config::ROBOT_RADIUS_M
    min_clearance = d if d < min_clearance
  end
  if brain.nav.legs > legs
    legs = brain.nav.legs
    # the shuttle's first leg goes to whichever end is farther: from the start, the goal
    to_goal = brain.nav.instance_variable_get(:@to_goal)
    target = to_goal ? goal : [0.0, 0.0]
    err = Math.hypot(truth.x - target[0], truth.y - target[1])
    puts format("leg %d at %.1f s: %.3f m from the %s (truth)", legs, t, err, to_goal ? "goal" : "start")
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
  puts "#{format("%6.1f s", t)}  #{brain.status}" if t_ms % 10_000 < dt * 1000
end

t = rover.truth
pose = brain.pose_now
puts format("end: truth (%.3f, %.3f)  SLAM %s  error %.3f m", t.x, t.y, pose, Math.hypot(pose.x - t.x, pose.y - t.y))
puts format("%d legs; closest to a wall %.3f m; SLAM step %.1f ms mean, %.1f ms at most (CRuby); %.1f s of wall time",
            legs, min_clearance, step_ms.sum / [step_ms.size, 1].max, step_ms.max || 0.0,
            Process.clock_gettime(Process::CLOCK_MONOTONIC) - wall)

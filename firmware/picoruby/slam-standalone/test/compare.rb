# frozen_string_literal: true

# Checks that slam_core (C) gives what firmware/ruby/slam-standalone's Ruby
# gives, to the bit: a simulated rover (host/slam's SimRover in its sample
# room) drives about, and its X2 bytes and odometry go both into SlamCore and
# into IntSlam / X2Parser of the Ruby, with the odometry interpolated to each
# rotation as Brain does. Every scan's pose must be the same, then the maps,
# then the paths both planners find from the end to a few points.
#
#   ruby firmware/picoruby/slam-standalone/test/compare.rb [--seconds 60] [--seed 1]
require "optparse"
require_relative "../sim/slam_core"
require_relative "../../../../host/slam/lib/rover_slam"
require_relative "../../../ruby/slam-standalone/slam/int_slam"
require_relative "../../../ruby/slam-standalone/slam/x2_parser"
require_relative "../../../ruby/slam-standalone/slam/planner"

opts = { seconds: 60.0, seed: 1 }
OptionParser.new do |o|
  o.on("--seconds S", Float) { |v| opts[:seconds] = v }
  o.on("--seed N", Integer) { |v| opts[:seed] = v }
end.parse!

RES_MM = 30
SIZE_M = 16.0
OFFSET_DEG = 180.0
MIN_MM = 120
MAX_MM = 6000

# Brain's odometry history and interpolation, unbounded
class History
  def initialize
    @t = []
    @x = []
    @y = []
    @th = []
  end

  def add(t, x, y, th)
    @t << t
    @x << x
    @y << y
    @th << th
  end

  def at(t_ms)
    n = @t.size
    return IntSlam::FPose.new(@x[0], @y[0], @th[0]) if t_ms <= @t[0]
    return IntSlam::FPose.new(@x[n - 1], @y[n - 1], @th[n - 1]) if t_ms >= @t[n - 1]

    k = 1
    k += 1 while @t[k] < t_ms
    ta = @t[k - 1]
    tb = @t[k]
    f = tb == ta ? 0.0 : (t_ms - ta).to_f / (tb - ta)
    IntSlam::FPose.new(@x[k - 1] + (@x[k] - @x[k - 1]) * f, @y[k - 1] + (@y[k] - @y[k - 1]) * f,
                       @th[k - 1] + (@th[k] - @th[k - 1]) * f)
  end
end

SlamCore.start(RES_MM, SIZE_M, OFFSET_DEG, MIN_MM, MAX_MM)
map = IntSlam::Map.new(res_mm: RES_MM, size_m: SIZE_M)
slam = IntSlam::Slam.new(map, IntSlam::Matcher.new)
parser = X2Parser.new(map, OFFSET_DEG, MIN_MM, MAX_MM)
history = History.new

world = RoverSlam::World.sample_room
rover = RoverSlam::SimRover.new(world, seed: opts[:seed])
rng = Random.new(opts[:seed])
odom = [0.0, 0.0, 0.0]
bytes = "".b
dt = 0.01
scans = 0
failures = 0
last_rot = [[], []] # the last rotation's points (the C keeps its own copy)
# wander: drive ahead, turn when something is close (the C's blocked? decides)
v = 0.15
w = 0.0
turn_until = 0.0

(opts[:seconds] / dt).round.times do |k|
  rover.step(dt).each do |pkt|
    case (p = RoverSlam::Protocol.decode(pkt))
    when RoverSlam::Protocol::Odom then odom = [p.x, p.y, p.theta]
    when RoverSlam::Protocol::Lidar then bytes << p.bytes
    end
  end
  t_ms = rover.t_ms
  next unless (k % 2).zero? # every 20 ms, as main.rb

  history.add(t_ms, *odom)
  SlamCore.odometry(t_ms, *odom)
  c_rots = SlamCore.feed(bytes, t_ms)
  r_rots = parser.feed(bytes)
  bytes = "".b
  abort "rotations differ at #{t_ms} ms: C #{c_rots}, Ruby #{r_rots.size}" if c_rots != r_rots.size

  r_rots.each do |rot|
    slam.process(rot.xs, rot.ys, history.at(t_ms - rot.period_ms / 2))
    scans += 1
    last_rot = [rot.xs, rot.ys]
    c = SlamCore._slam_pose
    r = slam.pose
    next if c == [r.x, r.y, r.theta]

    failures += 1
    puts format("scan %d at %d ms: C (%.17g, %.17g, %.17g)  Ruby (%.17g, %.17g, %.17g)", scans, t_ms, *c, r.x, r.y, r.theta)
    abort "poses differ" if failures > 5
  end

  t = t_ms / 1000.0
  if t >= turn_until && SlamCore.started? && SlamCore.blocked?(0.45, 0.12)
    w = rng.rand < 0.5 ? -1.2 : 1.2
    turn_until = t + 0.6 + rng.rand
  end
  rover.command(t < turn_until ? 0.0 : v, t < turn_until ? w : 0.0)
end

abort "#{failures} poses differ" if failures.positive?
puts "#{scans} scans: every pose the same (#{SlamCore.stats[1]} by odometry)"

lo, lik = SlamCore._map_bytes
abort "the log-odds differ" if lo != map.log_odds
abort "the likelihood fields differ" if lik != map.likelihood
puts "maps the same (#{map.size} x #{map.size}, cells #{map.i0}..#{map.i1} x #{map.j0}..#{map.j1} seen)"

planner = Planner.new
pose = slam.pose
goals = [[0.0, 0.0], [2.3, 1.5], [1.25, -0.5], [2.8, 0.5], [-0.4, 1.1], [1.25, 0.8]] # the last inside the box in the middle, which the X2 never sees
found = 0
goals.each do |gx, gy|
  # obstacles: the last scan placed at the pose, as Navigator#replan does
  oi = []
  oj = []
  ok_c = SlamCore.plan(pose.x, pose.y, pose.theta, gx, gy)
  abort "SlamCore.plan refused" unless ok_c
  # the C took its obstacles from its last scan; give Ruby the same scan
  rx, ry = last_rot
  c = IntSlam.qcos(pose.theta)
  s = IntSlam.qsin(pose.theta)
  px = map.m_to_u(pose.x)
  py = map.m_to_u(pose.y)
  rx.each_index do |i|
    oi << map.cell(px + ((c * rx[i] - s * ry[i]) >> IntSlam::Q))
    oj << map.cell(py + ((s * rx[i] + c * ry[i]) >> IntSlam::Q))
  end
  ok_r = planner.plan(map, pose.x, pose.y, gx, gy, oi, oj)
  state = SlamCore.plan_state
  ok_cb = state == SlamCore::PLAN_FOUND
  abort "plan to (#{gx}, #{gy}): C #{ok_cb}, Ruby #{ok_r}" if ok_cb != ok_r
  next unless ok_r

  found += 1
  cx, cy = SlamCore.path
  abort "paths to (#{gx}, #{gy}) differ" if cx != planner.path_x || cy != planner.path_y
  puts format("path to (%.1f, %.1f): %d points, the same", gx, gy, cx.size)
end
puts "#{found} of #{goals.size} plans found, all the same"

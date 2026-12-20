# frozen_string_literal: true

# Runs Calibrator and CalibratedDrive in CRuby on the simulated motors of
# ../../sim (SimWorld) on a floor of your choosing, with SLAM's pose taken
# from where the rover really is (every COMMAND_PERIOD_MS, --lag s late).
# Prints what it measured against the floor it was given, then how far the
# rover goes on turning after a turn on the spot ends in driving off, and how
# fast and how straight it drives at 0.15 m/s, with the package's Drive and with
# CalibratedDrive on what was measured.
#
#   ruby firmware/ruby/slam-standalone/sim/calibrate.rb [--static 0.4] [--kinetic 0.3] [--slip 0.9] [--scrub 0] [--lag 0.15]
#   (the defaults are a mat; --static 0 --kinetic 0 --slip 1 is an ideal floor)
require "optparse"
require_relative "../../sim/setup"
require "rover"
require_relative "../standalone_config"
require_relative "../calibration"
require_relative "../calibrated_drive"
require_relative "../calibrator"

opts = { static: 0.4, kinetic: 0.3, slip: 0.9, scrub: 0.0, lag: 0.15 }
OptionParser.new do |o|
  o.on("--static D", Float, "static friction, in duty") { |v| opts[:static] = v }
  o.on("--kinetic D", Float, "kinetic friction, in duty") { |v| opts[:kinetic] = v }
  o.on("--slip R", Float, "how far the rover moves per what the wheels turn") { |v| opts[:slip] = v }
  o.on("--scrub D", Float, "more kinetic friction while turning on the spot, in duty") { |v| opts[:scrub] = v }
  o.on("--lag S", Float, "how late SLAM's pose is") { |v| opts[:lag] = v }
end.parse!
SimWorld.floor(opts[:static], opts[:kinetic], opts[:slip], opts[:scrub])
DT = CONTROL_PERIOD_MS / 1000.0

def reset_world
  SimWorld.truth.replace([0.0, 0.0, 0.0])
end

# SLAM's pose as the slam VM reports it: where the rover was lag s ago, every COMMAND_PERIOD_MS
class FakeSlam
  def initialize(lag)
    @lag = lag
    @hist = []
    @pose = [0.0, 0.0, 0.0]
    @next = 0.0
  end

  attr_reader :pose

  def tick(t)
    @hist << [t, *SimWorld.truth]
    @hist.shift while @hist.size > 2 && @hist[1][0] <= t - @lag
    return if t < @next

    @next = t + COMMAND_PERIOD_MS / 1000.0
    @pose = @hist.first[1, 3]
  end
end

puts format("floor: static friction %.2f, kinetic %.2f (+%.2f on the spot) (duty), slip x%.2f; SLAM %.2f s late",
            opts[:static], opts[:kinetic], opts[:scrub], opts[:slip], opts[:lag])
drive = CalibratedDrive.new
drive.stop
cal = Calibrator.new
slam = FakeSlam.new(opts[:lag])
t = 0.0
cal.start(t, drive)
while cal.active? && t < 120.0
  t += DT
  drive.tick(DT)
  slam.tick(t)
  cal.tick(t, DT, drive, *slam.pose, true)
  sleep DT
end
result = cal.take_result
puts format("took %.1f s", t)
if result
  puts format("expected: friction %.2f (and a little less: the model's motor is %.2f m/s at full duty, " \
              "the calibration's %.2f), distance and turn x%.2f",
              opts[:kinetic], SimWorld::MAX_SPEED, WHEEL_SPEED_AT_FULL_DUTY, opts[:slip])
end

# A turn on the spot at the navigator's rate, then off at its speed: how far it goes on turning
def turn_then_drive(drive)
  reset_world
  drive.stop
  v = 0.0
  w = 0.0
  t = 0.0
  th = nil
  while t < 4.0
    target = t < 2.0 ? [0.0, -0.8] : [0.15, 0.0]
    th ||= SimWorld.truth[2] if t >= 2.0
    v += (target[0] - v).clamp(-LINEAR_ACCEL * DT, LINEAR_ACCEL * DT)
    w += (target[1] - w).clamp(-ANGULAR_ACCEL * DT, ANGULAR_ACCEL * DT)
    drive.set(v, w)
    drive.tick(DT)
    sleep DT
    t += DT
  end
  [th * 180 / Math::PI, (SimWorld.truth[2] - th) * 180 / Math::PI]
end

puts "turning on the spot at -0.8 rad/s for 2 s (-91.7 deg), then 0.15 m/s straight:"
# a fresh drive for each run: one left unticked would take the counts since as one tick's
def calibrated(result)
  d = CalibratedDrive.new
  d.apply(result) if result
  d
end

[["Drive", -> { Drive.new }], ["CalibratedDrive", -> { calibrated(result) }]].each do |name, make|
  spun, more = turn_then_drive(make.call)
  puts format("  %-16s turned %6.1f deg, then %5.1f deg more after driving off", name, spun, more)
end

# 3 s straight at the navigator's speed: how far it really went and how far its heading wandered
def straight_run(drive)
  reset_world
  drive.stop
  v = 0.0
  t = 0.0
  lo = 0.0
  hi = 0.0
  while t < 3.0
    v += (0.15 - v).clamp(-LINEAR_ACCEL * DT, LINEAR_ACCEL * DT)
    drive.set(v, 0.0)
    drive.tick(DT)
    sleep DT
    t += DT
    th = SimWorld.truth[2] * 180 / Math::PI
    lo = th if th < lo
    hi = th if th > hi
  end
  [SimWorld.truth[0], lo, hi]
end

puts "3 s straight at 0.15 m/s (0.428 m with the ramp):"
[["Drive", -> { Drive.new }], ["CalibratedDrive", -> { calibrated(result) }]].each do |name, make|
  x, lo, hi = straight_run(make.call)
  puts format("  %-16s went %.3f m, heading between %.1f and %.1f deg", name, x, lo, hi)
end

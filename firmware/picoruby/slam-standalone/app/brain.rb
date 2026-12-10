require "slam_core"
require_relative "navigator"

# What firmware/ruby/slam-standalone's slam VM does, in one VM here: SLAM
# runs in SlamCore on core 1 (the X2's rotations, placed by the odometry
# given to sense), and the navigator here asks it where the rover is and for
# paths. It is plain Ruby with no hardware in it, so sim/run.rb runs it in
# CRuby against a simulated rover.
#
#   brain = Brain.new(goal)                           # goal: where to shuttle to, seen from the start
#   brain.sense(t_ms, x, y, theta, running)           # every control period
#   brain.command_due?(t_ms) and brain.v / brain.w    # every control period; true every COMMAND_PERIOD_MS
class Brain
  attr_reader :nav, :v, :w, :max_nav_ms

  # goal: an FPose
  def initialize(goal)
    SlamCore.start(MAP_RES_MM, MAP_SIZE_M, LIDAR_ANGLE_OFFSET_DEG, LIDAR_MIN_MM, LIDAR_MAX_MM)
    # the rover starts where it was taught from, facing the same way: the
    # start is the origin of the odometry and of the map
    @nav = Navigator.new(FPose.new(0.0, 0.0, 0.0), goal)
    @x = 0.0
    @y = 0.0
    @theta = 0.0
    @running = false
    @next_command = 0
    @v = 0.0
    @w = 0.0
    @max_nav_ms = 0
    @scan_fresh = true
  end

  # The odometry at t_ms. running: whether the shuttle is on (BOOT)
  def sense(t_ms, x, y, theta, running)
    SlamCore.odometry(t_ms, x, y, theta)
    @x = x
    @y = y
    @theta = theta
    return if running == @running

    @running = running
    if running
      @nav.go!(pose_now)
    else
      @nav.stop!
    end
  end

  # Whether a command is due at t_ms; if so v and w are set
  def command_due?(t_ms)
    return false if t_ms < @next_command

    @next_command = t_ms + COMMAND_PERIOD_MS
    @v = 0.0
    @w = 0.0
    return true unless @running && SlamCore.started? && scan_fresh?(t_ms)

    started = SlamCore.now_ms
    @nav.update(pose_now, t_ms / 1000.0)
    ms = SlamCore.now_ms - started
    @max_nav_ms = ms if ms > @max_nav_ms
    @v = @nav.v
    @w = @nav.w
    true
  end

  # Where the rover is now: the last scan's pose moved on by the odometry since
  def pose_now
    p = SlamCore.current(@x, @y, @theta)
    FPose.new(p[0], p[1], p[2])
  end

  # The state, with the longest SLAM step, plan and navigator update since the last call
  def status
    s = SlamCore.stats
    text = format("pose %s  match %.2f%s  scans %d (%d by odometry)  step %d ms (at most %d)  " \
                  "plan %d ms at most (%d plans)  nav %d ms at most  X2 %d packets, %d bad, backlog %d B  nav %s",
                  pose_now.to_s, s[2], s[3] ? "" : " (odometry)", s[0], s[1], s[6] / 1000, s[7] / 1000,
                  s[10] / 1000, s[8], @max_nav_ms, s[4], s[5], s[12], @nav.status)
    @max_nav_ms = 0
    text
  end

  private

  # Whether the last scan is recent: if the X2 stops, or SLAM falls far
  # behind, the pose and the obstacles are stale, so the rover stops
  def scan_fresh?(t_ms)
    last = SlamCore.last_scan_ms
    fresh = last >= 0 && t_ms - last < SCAN_TIMEOUT_MS
    if fresh != @scan_fresh
      puts fresh ? "Scans again: going on" : "No scan for #{SCAN_TIMEOUT_MS} ms: stopping"
      @scan_fresh = fresh
    end
    fresh
  end
end

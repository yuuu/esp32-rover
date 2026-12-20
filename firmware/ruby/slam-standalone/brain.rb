# frozen_string_literal: true

require_relative "standalone_config"
require_relative "slam/int_slam"
require_relative "slam/x2_parser"
require_relative "slam/navigator"
require_relative "sense"

# Everything the slam VM does, as host/slam's Session, Slam and
# Navigator do it on the PC: parse the X2's bytes into rotations, run SLAM on
# each with the odometry interpolated to the middle of the rotation, and
# drive as main.rb's mode says: shuttle between the start and the goal, go
# back to the start, or leave the wheels to the browser. It is plain Ruby
# with no Task in it, so sim/run.rb runs it in CRuby against a simulated rover.
#
# The map and the odometry start where the rover booted, and so does the
# start until the page moves it (main.rb sends where it is, in the map).
#
#   brain = Brain.new
#   brain.sense(t_ms, x, y, theta, mode, has_goal, start, goal, bytes)  # every SENSE_PERIOD_MS
#   brain.command_due?(t_ms) and brain.v / brain.w   # every COMMAND_PERIOD_MS
#   brain.map_json                                   # the map, coarse, for the page
class Brain
  HISTORY = 64 # odometry samples kept for interpolation (about 1.3 s)
  HEX = "0123456789abcdef"

  attr_reader :slam #: IntSlam::Slam
  attr_reader :nav #: Navigator
  attr_reader :parser #: X2Parser
  attr_reader :map #: IntSlam::Map
  attr_reader :v, :w #: Float
  attr_reader :last_step_ms #: Float
  attr_reader :max_step_ms, :max_nav_ms #: Float

  #: () -> void
  def initialize
    @map = IntSlam::Map.new(res_mm: MAP_RES_MM, size_m: MAP_SIZE_M)
    @slam = IntSlam::Slam.new(@map, IntSlam::Matcher.new)
    @parser = X2Parser.new(@map, LIDAR_ANGLE_OFFSET_DEG, LIDAR_MIN_MM, LIDAR_MAX_MM)
    # the rover starts where it was taught from, facing the same way: the
    # start is the origin of the odometry and of the map
    @nav = Navigator.new(IntSlam::FPose.new(0.0, 0.0, 0.0), IntSlam::FPose.new(0.0, 0.0, 0.0))
    @ht = [0]
    @hx = [0.0]
    @hy = [0.0]
    @hth = [0.0]
    @ht.clear
    @hx.clear
    @hy.clear
    @hth.clear
    @odom = IntSlam::FPose.new(0.0, 0.0, 0.0)
    @xs = [0]
    @ys = [0]
    @xs.clear
    @ys.clear
    @mode = Sense::MANUAL
    @has_goal = false
    @next_command = 0
    @v = 0.0
    @w = 0.0
    @last_step_ms = 0.0
    @max_step_ms = 0.0
    @max_nav_ms = 0.0
    @rep_step_ms = 0.0 # the longest since the last report
    @rep_nav_ms = 0.0
    @sense_t_ms = 0
  end

  # The odometry at t_ms and the X2's bytes since the last call. mode: what
  # to do (Sense::MANUAL, SHUTTLE, HOME); start and goal: the two ends, in
  # the map (the goal only when has_goal).
  #: (Integer, Float, Float, Float, Integer, bool, IntSlam::FPose, IntSlam::FPose, String) -> void
  def sense(t_ms, x, y, theta, mode, has_goal, start, goal, bytes)
    @sense_t_ms = t_ms
    @odom = IntSlam::FPose.new(x, y, theta)
    remember(t_ms, x, y, theta)
    s = @nav.start
    @nav.start = start if start.x != s.x || start.y != s.y || start.theta != s.theta
    g = @nav.goal
    @nav.goal = goal if has_goal && (goal.x != g.x || goal.y != g.y || goal.theta != g.theta)
    @has_goal = has_goal
    mode = Sense::MANUAL if mode == Sense::SHUTTLE && !has_goal
    if mode != @mode
      @mode = mode
      if mode == Sense::SHUTTLE
        @nav.go!(pose_now)
      elsif mode == Sense::HOME
        @nav.go_home!
      else
        @nav.stop!
      end
    end
    @parser.feed(bytes).each do |rot|
      mid = t_ms - rot.period_ms / 2
      started = Process.clock_gettime(Process::CLOCK_MONOTONIC)
      @slam.process(rot.xs, rot.ys, odom_at(mid))
      @last_step_ms = (Process.clock_gettime(Process::CLOCK_MONOTONIC) - started) * 1000
      @max_step_ms = @last_step_ms if @last_step_ms > @max_step_ms
      @rep_step_ms = @last_step_ms if @last_step_ms > @rep_step_ms
      @xs = rot.xs
      @ys = rot.ys
    end
  end

  # Whether a command is due at t_ms; if so v and w are set
  #: (Integer) -> bool
  def command_due?(t_ms)
    return false if t_ms < @next_command

    @next_command = t_ms + COMMAND_PERIOD_MS
    if @mode != Sense::MANUAL && @slam.started?
      started = Process.clock_gettime(Process::CLOCK_MONOTONIC)
      @nav.update(pose_now, @xs, @ys, @map, t_ms / 1000.0)
      ms = (Process.clock_gettime(Process::CLOCK_MONOTONIC) - started) * 1000
      @max_nav_ms = ms if ms > @max_nav_ms
      @rep_nav_ms = ms if ms > @rep_nav_ms
      @v = @nav.v
      @w = @nav.w
    else
      @v = 0.0
      @w = 0.0
    end
    true
  end

  # What the slam VM tells main.rb: the command and where the rover is
  def report
    p = pose_now
    r = Sense.report(@v, @w, p.x, p.y, p.theta, @nav.state, @nav.legs, @nav.homes, @slam.started?,
                     @nav.lx, @nav.ly, @nav.alpha, @nav.plans, @sense_t_ms, @rep_step_ms, @rep_nav_ms,
                     @nav.front_x, @nav.front_y, @nav.plan_ms, @nav.plan_cells, @nav.plan_full,
                     @nav.plan_kept)
    @rep_step_ms = 0.0
    @rep_nav_ms = 0.0
    r
  end

  # The part of the map seen so far, for the page: cells of f map cells a
  # side, f at least MAP_VIEW_FACTOR and large enough for MAP_VIEW_CELLS at
  # most. Each is 0 (unknown), 1 (free) or 2 (a wall: any of its map cells),
  # two to a hex digit (first * 4 + second), row by row from (x0, y0), the
  # corner at the least x and y. x along a row, y down the rows; metres.
  #: () -> String
  def map_json
    m = @map
    return '{"w":0}' if m.empty?

    w0 = m.i1 - m.i0 + 1
    h0 = m.j1 - m.j0 + 1
    f = MAP_VIEW_FACTOR
    f += 1 while ((w0 + f - 1) / f) * ((h0 + f - 1) / f) > MAP_VIEW_CELLS
    w = (w0 + f - 1) / f
    h = (h0 + f - 1) / f
    n = w * h
    cells = Array.new(n, 0)
    lo = m.log_odds
    size = m.size
    j = m.j0
    while j <= m.j1
      row = ((j - m.j0) / f) * w
      i = m.i0
      while i <= m.i1
        v = lo.getbyte(j * size + i) - 128
        if v != 0
          c = v > IntSlam::Map::OCCUPIED ? 2 : (v < 0 ? 1 : 0)
          k = row + (i - m.i0) / f
          cells[k] = c if c > cells[k]
        end
        i += 1
      end
      j += 1
    end
    d = +""
    k = 0
    while k < n
      b = k + 1 < n ? cells[k + 1] : 0
      d << HEX[cells[k] * 4 + b]
      k += 2
    end
    res = m.res_mm / 1000.0
    format('{"x0":%.3f,"y0":%.3f,"res":%.3f,"w":%d,"h":%d,"d":"%s"}',
           (m.i0 - m.half) * res, (m.j0 - m.half) * res, res * f, w, h, d)
  end

  # Where the rover is now: the last scan's pose moved on by the odometry since
  #: () -> IntSlam::FPose
  def pose_now
    @slam.started? ? @slam.current(@odom) : @odom
  end

  # The state, with the longest SLAM step and navigator update since the last call
  def status
    s = format("pose %s  match %.2f%s  scans %d (%d by odometry)  step %.0f ms (at most %.0f)  " \
               "nav %.0f ms at most  X2 %d packets, %d bad  nav %s",
               pose_now.to_s, @slam.score, @slam.matched ? "" : " (odometry)", @slam.scans, @slam.rejected,
               @last_step_ms, @max_step_ms, @max_nav_ms, @parser.packets, @parser.errors, @nav.status)
    @max_step_ms = 0.0
    @max_nav_ms = 0.0
    s
  end

  private

  #: (Integer, Float, Float, Float) -> void
  def remember(t_ms, x, y, theta)
    @ht << t_ms
    @hx << x
    @hy << y
    @hth << theta
    return if @ht.size <= HISTORY

    @ht.shift
    @hx.shift
    @hy.shift
    @hth.shift
  end

  # The odometry at t_ms, interpolated (the nearest end outside the history)
  #: (Integer) -> IntSlam::FPose
  def odom_at(t_ms)
    n = @ht.size
    return @odom if n == 0
    return IntSlam::FPose.new(@hx[0], @hy[0], @hth[0]) if t_ms <= @ht[0]
    return IntSlam::FPose.new(@hx[n - 1], @hy[n - 1], @hth[n - 1]) if t_ms >= @ht[n - 1]

    k = 1
    k += 1 while @ht[k] < t_ms
    ta = @ht[k - 1]
    tb = @ht[k]
    f = tb == ta ? 0.0 : (t_ms - ta).to_f / (tb - ta)
    IntSlam::FPose.new(@hx[k - 1] + (@hx[k] - @hx[k - 1]) * f, @hy[k - 1] + (@hy[k] - @hy[k - 1]) * f,
                       @hth[k - 1] + (@hth[k] - @hth[k - 1]) * f)
  end
end

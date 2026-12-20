# frozen_string_literal: true

require_relative "int_slam"
require_relative "planner"

# host/slam's Navigator: drives back and forth between two points.
# Plans a path on the SLAM map (Planner), follows it (pure pursuit, turning
# on the spot when the path points well away), stops when something is close
# ahead, and plans again around it. It runs a few times a second, so its
# Floats are per update, not per point; the scan's points are checked in
# Integers.
class Navigator
  SPEED = 0.15             # [m/s]
  TURN_RATE = 0.8          # [rad/s] at most: the scans are not corrected for the motion
  MIN_TURN_RATE = 0.6      # [rad/s] at least when turning on the spot, so the wheels still move
  MIN_SPEED = 0.05         # [m/s] at least while driving
  SLOW_DOWN_M = 0.30       # slow down within this of the target
  LOOKAHEAD_M = 0.25
  FINAL_M = 0.15           # the last stretch: face the point, creep straight at it,
  FINAL_FACE = 10.0 * Math::PI / 180 # (facing it within this)
  FINAL_LEAVE_M = 0.20     # (until farther than this again)
  ARRIVE_M = 0.003         # and stop when it is no longer ahead, or this close
  TURN_ON_SPOT = 45.0 * Math::PI / 180 # turn on the spot when the path is this far off the heading
  TURN_DONE = 15.0 * Math::PI / 180    # until it is within this
  STOP_DISTANCE_M = 0.25   # stop for anything this close ahead (from the centre)
  CORRIDOR_M = 0.065 + 0.03 # half the width "ahead" covers: the rover's radius and a little
  REPLAN_S = 2.0           # plan again this often while driving,
  SWITCH_GAIN = 0.8        # and take the new path only if it costs less than this times the one
                           # being followed (or that one no longer fits): replans then stop
                           # reshaping the way at every turn of the cost map
  RETRY_S = 1.0            # and this often while blocked or without a path
  DWELL_S = 2.0            # wait this long at each end
  ALIGN_DONE = 3.0 * Math::PI / 180 # go_home!: turn on the start until within this of its heading

  IDLE = 0
  PLANNING = 1
  DRIVING = 2
  BLOCKED = 3
  NO_PATH = 4
  DWELL = 5
  ALIGNING = 6
  STATE_NAMES = %w[idle planning driving blocked no_path arrived aligning].freeze

  attr_reader :state, :legs #: Integer
  attr_reader :homes #: Integer
  attr_reader :start, :goal #: IntSlam::FPose
  attr_writer :start, :goal #: IntSlam::FPose
  attr_reader :v, :w #: Float
  # for /api/log: the point it last steered for, how far off the heading, and the paths planned
  attr_reader :lx, :ly, :alpha #: Float
  attr_reader :plans #: Integer
  # for /api/log: the last plan's time [ms], the cells it searched and
  # whether it went on to the whole map; the nearest scan point in the
  # corridor ahead, at any distance (front_x < 0: none) [m, robot frame]
  attr_reader :plan_ms #: Float
  attr_reader :plan_cells #: Integer
  attr_reader :plan_full #: bool
  attr_reader :plan_kept #: bool
  attr_reader :front_x, :front_y #: Float

  #: (IntSlam::FPose, IntSlam::FPose) -> void
  def initialize(start, goal)
    @start = start
    @goal = goal
    @planner = Planner.new
    @state = IDLE
    @to_goal = true
    @legs = 0
    @homes = 0
    @one_way = false
    @index = 0
    @turning = false
    @final = false
    @next_plan = 0.0
    @dwell_until = 0.0
    @has_path = false
    @v = 0.0
    @w = 0.0
    @oi = [0]
    @oj = [0]
    @lx = 0.0
    @ly = 0.0
    @alpha = 0.0
    @plans = 0
    @plan_ms = 0.0
    @plan_cells = 0
    @plan_full = false
    @plan_kept = false
    @front_x = -1.0
    @front_y = 0.0
    @front_u = -1
  end

  def active? = @state != IDLE

  # Start shuttling, first to whichever of the two points is farther
  #: (IntSlam::FPose) -> void
  def go!(pose)
    @to_goal = pose.distance(@goal) >= pose.distance(@start)
    @one_way = false
    @final = false
    @state = PLANNING
    @has_path = false
    @next_plan = 0.0
  end

  # Drive back to the start once, turn to face as it did there and stop
  # (homes counts the times it got there)
  def go_home!
    @to_goal = false
    @one_way = true
    @final = false
    @state = PLANNING
    @has_path = false
    @next_plan = 0.0
  end

  def stop!
    @state = IDLE
    @has_path = false
    @turning = false
    @final = false
    @v = 0.0
    @w = 0.0
  end

  # pose: where the rover is now; xs / ys: the latest scan in the robot frame
  # (U); now: seconds. Sets v and w, the command.
  #: (IntSlam::FPose, Array[Integer], Array[Integer], IntSlam::Map, Float) -> void
  def update(pose, xs, ys, map, now)
    @v = 0.0
    @w = 0.0
    return if @state == IDLE

    front(xs, ys, map)
    return align(pose) if @state == ALIGNING

    if @state == DWELL
      return if now < @dwell_until

      @to_goal = !@to_goal
      @state = PLANNING
      @has_path = false
      @final = false
    end

    target = @to_goal ? @goal : @start
    to_target = pose.distance(target)
    if arrived?(pose, target, to_target)
      @final = false
      if @one_way
        @state = ALIGNING
        @has_path = false
        return align(pose)
      end
      @legs += 1
      @state = DWELL
      @dwell_until = now + DWELL_S
      @has_path = false
      return
    end

    @final = false if to_target > FINAL_LEAVE_M
    if to_target < FINAL_M || @final
      v, w = close_in(pose, target, to_target)
      if v > 0.0 && blocked?(xs, ys, map, to_target)
        @state = BLOCKED
        return
      end
      @state = DRIVING
      @v = v
      @w = w
      return
    end

    # a new leg plans at once; without a path, again only after RETRY_S
    replan(pose, target, xs, ys, map, now) if @state == PLANNING || now >= @next_plan
    return unless @has_path

    v, w = follow(pose, to_target)
    if v > 0.0 && blocked?(xs, ys, map, to_target)
      # the path bends away from what is ahead: face it on the spot, which
      # takes no room, rather than wait for a way ahead that never clears
      if @alpha.abs > TURN_DONE
        @turning = true
        @state = DRIVING
        @w = turn_rate(@alpha)
        return
      end
      @state = BLOCKED
      @next_plan = now if @next_plan > now + RETRY_S # plan around it soon
      return
    end
    @state = DRIVING
    @v = v
    @w = w
  end

  def status
    return "idle" if @state == IDLE
    return "arrived (#{@legs} legs)" if @state == DWELL
    return "aligning on the start" if @state == ALIGNING

    "#{STATE_NAMES[@state]} to #{@to_goal ? "goal" : "start"}" +
      (@has_path ? format(" (%.2f m path)", path_length) : "")
  end

  private

  # On the point: right on it, or, once creeping at it, no longer ahead
  # (reached, or passed by what one command moves)
  #: (IntSlam::FPose, IntSlam::FPose, Float) -> bool
  def arrived?(pose, target, to_target)
    return true if to_target < ARRIVE_M
    return false unless @final

    (target.x - pose.x) * Math.cos(pose.theta) + (target.y - pose.y) * Math.sin(pose.theta) <= 0.0
  end

  # The last stretch, with no planning (the planner's cells are 3 cm): turn
  # on the spot to face the point, then creep straight at it. Answers [v, w]
  #: (IntSlam::FPose, IntSlam::FPose, Float) -> Array[Float]
  def close_in(pose, target, to_target)
    alpha = IntSlam::FPose.wrap(Math.atan2(target.y - pose.y, target.x - pose.x) - pose.theta)
    @final = true if alpha.abs < FINAL_FACE
    unless @final
      w = 2.0 * alpha
      w = TURN_RATE if w > TURN_RATE
      w = -TURN_RATE if w < -TURN_RATE
      w = (w < 0 ? -MIN_TURN_RATE : MIN_TURN_RATE) if w.abs < MIN_TURN_RATE
      return [0.0, w]
    end
    # steer a little while it is far enough for the bearing to mean something
    w = to_target > 0.03 ? 2.0 * alpha : 0.0
    w = 0.5 if w > 0.5
    w = -0.5 if w < -0.5
    [MIN_SPEED, w]
  end

  # Turn on the spot to the start's heading, then stop
  #: (IntSlam::FPose) -> void
  def align(pose)
    err = IntSlam::FPose.wrap(@start.theta - pose.theta)
    if err.abs < ALIGN_DONE
      @state = IDLE
      @homes += 1
      return
    end
    w = 2.0 * err
    w = TURN_RATE if w > TURN_RATE
    w = -TURN_RATE if w < -TURN_RATE
    w = (w < 0 ? -MIN_TURN_RATE : MIN_TURN_RATE) if w.abs < MIN_TURN_RATE
    @w = w
  end

  #: (IntSlam::FPose, IntSlam::FPose, Array[Integer], Array[Integer], IntSlam::Map, Float) -> void
  def replan(pose, target, xs, ys, map, now)
    # the scan's points as cells, to keep away from
    c = IntSlam.qcos(pose.theta)
    s = IntSlam.qsin(pose.theta)
    px = map.m_to_u(pose.x)
    py = map.m_to_u(pose.y)
    @oi = []
    @oj = []
    k = 0
    while k < xs.size
      x = xs[k]
      y = ys[k]
      @oi << map.cell(px + ((c * x - s * y) >> IntSlam::Q))
      @oj << map.cell(py + ((s * x + c * y) >> IntSlam::Q))
      k += 1
    end
    # the path being followed, from the rover on, in case the new one is no better
    old_x = [0.0]
    old_y = [0.0]
    old_x.clear
    old_y.clear
    n = @planner.path_x.size
    if @has_path && @state == DRIVING && n > 0 &&
       @planner.path_x[n - 1] == target.x && @planner.path_y[n - 1] == target.y
      old_x << pose.x
      old_y << pose.y
      k = @index
      while k < @planner.path_x.size
        old_x << @planner.path_x[k]
        old_y << @planner.path_y[k]
        k += 1
      end
    end
    started = Process.clock_gettime(Process::CLOCK_MONOTONIC)
    @has_path = @planner.plan(map, pose.x, pose.y, target.x, target.y, @oi, @oj)
    @plan_kept = false
    if @has_path && old_x.size > 1
      was = @planner.path_cost(map, old_x, old_y)
      now_cost = @planner.path_cost(map, @planner.path_x, @planner.path_y)
      if was < Planner::INF && now_cost >= was * SWITCH_GAIN
        @planner.keep(old_x, old_y)
        @plan_kept = true
      end
    end
    @plan_ms = (Process.clock_gettime(Process::CLOCK_MONOTONIC) - started) * 1000
    @plan_cells = @planner.cells
    @plan_full = @planner.full
    @plans += 1
    @index = 0
    if @has_path
      @next_plan = now + (@state == BLOCKED ? RETRY_S : REPLAN_S)
    else
      @state = NO_PATH
      @next_plan = now + RETRY_S
    end
  end

  #: (IntSlam::FPose, Integer) -> Float
  def dist(pose, k)
    Math.hypot(@planner.path_x[k] - pose.x, @planner.path_y[k] - pose.y)
  end

  # Pure pursuit: answers [v, w]
  #: (IntSlam::FPose, Float) -> Array[Float]
  def follow(pose, to_target)
    n = @planner.path_x.size
    # the nearest path point a little ahead of the last one
    last = @index + 20 < n - 1 ? @index + 20 : n - 1
    best = @index
    k = @index
    while k <= last
      best = k if dist(pose, k) < dist(pose, best)
      k += 1
    end
    @index = best
    look = n - 1
    k = @index
    while k < n
      if dist(pose, k) >= LOOKAHEAD_M
        look = k
        break
      end
      k += 1
    end
    lx = @planner.path_x[look]
    ly = @planner.path_y[look]
    alpha = IntSlam::FPose.wrap(Math.atan2(ly - pose.y, lx - pose.x) - pose.theta)
    @lx = lx
    @ly = ly
    @alpha = alpha

    @turning = alpha.abs > (@turning ? TURN_DONE : TURN_ON_SPOT)
    return [0.0, turn_rate(alpha)] if @turning

    slow = to_target / SLOW_DOWN_M
    slow = 1.0 if slow > 1.0
    v = SPEED * slow
    v = MIN_SPEED if v < MIN_SPEED
    ld = dist(pose, look)
    ld = 0.05 if ld < 0.05
    w = 2.0 * v * Math.sin(alpha) / ld
    if w.abs > TURN_RATE # too tight at this speed: slow down rather than cut the corner
      v *= TURN_RATE / w.abs
      w = w < 0 ? -TURN_RATE : TURN_RATE
    end
    [v, w]
  end

  # Turning on the spot toward alpha [rad] off the heading: [rad/s]
  #: (Float) -> Float
  def turn_rate(alpha)
    w = 2.0 * alpha
    w = TURN_RATE if w > TURN_RATE
    w = -TURN_RATE if w < -TURN_RATE
    w = (w < 0 ? -MIN_TURN_RATE : MIN_TURN_RATE) if w.abs < MIN_TURN_RATE
    w
  end

  # Whether a point of the scan is where the rover is about to go: in the
  # corridor ahead within STOP_DISTANCE_M, or, with the target closer than
  # that, within the corridor up to the target and the half disc of the
  # corridor's width beyond it, which is all the rover sweeps on its way
  # there. A point beside the target, as on a goal taught next to a wall, is
  # then no longer in the way.
  #: (Array[Integer], Array[Integer], IntSlam::Map, Float) -> bool
  def blocked?(xs, ys, map, to_target)
    return @front_u >= 0 && @front_u < map.m_to_u(STOP_DISTANCE_M) if to_target >= STOP_DISTANCE_M

    lim = map.m_to_u(to_target)
    half = map.m_to_u(CORRIDOR_M)
    k = 0
    while k < xs.size
      x = xs[k]
      y = ys[k]
      if x > 0 && y < half && y > -half
        return true if x < lim
        return true if (x - lim) * (x - lim) + y * y < half * half
      end
      k += 1
    end
    false
  end

  # The nearest point of the scan in the corridor ahead, at any distance
  #: (Array[Integer], Array[Integer], IntSlam::Map) -> void
  def front(xs, ys, map)
    half = map.m_to_u(CORRIDOR_M)
    best = -1
    by = 0
    k = 0
    while k < xs.size
      x = xs[k]
      y = ys[k]
      if x > 0 && y < half && y > -half && (best < 0 || x < best)
        best = x
        by = y
      end
      k += 1
    end
    @front_u = best
    @front_x = best < 0 ? -1.0 : map.u_to_m(best)
    @front_y = best < 0 ? 0.0 : map.u_to_m(by)
  end

  def path_length
    total = 0.0
    k = 1
    while k < @planner.path_x.size
      total += Math.hypot(@planner.path_x[k] - @planner.path_x[k - 1], @planner.path_y[k] - @planner.path_y[k - 1])
      k += 1
    end
    total
  end
end

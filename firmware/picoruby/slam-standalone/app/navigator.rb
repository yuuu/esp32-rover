require "slam_core"
require_relative "fpose"

# host/slam's Navigator, as firmware/ruby/slam-standalone/slam/navigator.rb
# has it: drives back and forth between two points. Plans a path on the SLAM
# map, follows it (pure pursuit, turning on the spot when the path points well
# away), stops when something is close ahead, and plans again around it.
#
# What differs is the planner: SlamCore plans on a task of its own (up to a
# few hundred ms, far longer than the 10 ms wheel loop this runs in), so a
# plan is asked for and taken when it is done. Meanwhile the rover keeps to
# the path it has, or stands still when it has none. A plan asked for before
# the leg changed or the shuttle stopped is thrown away when it comes.
class Navigator
  SPEED = 0.15             # [m/s]
  TURN_RATE = 0.8          # [rad/s] at most: the scans are not corrected for the motion
  MIN_TURN_RATE = 0.6      # [rad/s] at least when turning on the spot, so the wheels still move
  MIN_SPEED = 0.05         # [m/s] at least while driving
  SLOW_DOWN_M = 0.30       # slow down within this of the target
  LOOKAHEAD_M = 0.25
  GOAL_TOLERANCE_M = 0.05
  TURN_ON_SPOT = 45.0 * Math::PI / 180 # turn on the spot when the path is this far off the heading
  TURN_DONE = 15.0 * Math::PI / 180    # until it is within this
  STOP_DISTANCE_M = 0.25   # stop for anything this close ahead (from the centre)
  CORRIDOR_M = 0.065 + 0.03 # half the width "ahead" covers: the rover's radius and a little
  REPLAN_S = 2.0           # plan again this often while driving
  RETRY_S = 1.0            # and this often while blocked or without a path
  DWELL_S = 2.0            # wait this long at each end

  IDLE = 0
  PLANNING = 1
  DRIVING = 2
  BLOCKED = 3
  NO_PATH = 4
  DWELL = 5
  STATE_NAMES = %w[idle planning driving blocked no_path arrived].freeze

  attr_reader :state, :legs, :start, :goal, :v, :w, :path_x, :path_y

  def initialize(start, goal)
    @start = start
    @goal = goal
    @state = IDLE
    @to_goal = true
    @legs = 0
    @index = 0
    @turning = false
    @next_plan = 0.0
    @dwell_until = 0.0
    @has_path = false
    @path_x = []
    @path_y = []
    @epoch = 0        # changes when the leg changes or the shuttle stops
    @asked = -1       # the epoch the plan being made was asked in (-1: none)
    @v = 0.0
    @w = 0.0
  end

  def active?
    @state != IDLE
  end

  # Start shuttling, first to whichever of the two points is farther
  def go!(pose)
    @to_goal = pose.distance(@goal) >= pose.distance(@start)
    @state = PLANNING
    @has_path = false
    @next_plan = 0.0
    @epoch += 1
  end

  def stop!
    @state = IDLE
    @has_path = false
    @turning = false
    @epoch += 1
    @v = 0.0
    @w = 0.0
  end

  # pose: where the rover is now; now: seconds. Sets v and w, the command.
  def update(pose, now)
    @v = 0.0
    @w = 0.0
    take_plan(pose, now)
    return if @state == IDLE

    if @state == DWELL
      return if now < @dwell_until

      @to_goal = !@to_goal
      @state = PLANNING
      @has_path = false
      @epoch += 1
    end

    target = @to_goal ? @goal : @start
    to_target = pose.distance(target)
    if to_target < GOAL_TOLERANCE_M
      @legs += 1
      @state = DWELL
      @dwell_until = now + DWELL_S
      @has_path = false
      @epoch += 1
      return
    end

    # a new leg asks at once; without a path, again only after RETRY_S; while
    # driving every REPLAN_S, but not in the middle of a turn on the spot
    # (see take_plan)
    if @asked < 0 && (@state == PLANNING || (now >= @next_plan && !(@turning && @state == DRIVING)))
      @asked = @epoch if SlamCore.plan(pose.x, pose.y, pose.theta, target.x, target.y)
      take_plan(pose, now) # on a PC the plan is there at once
    end
    return unless @has_path

    v, w = follow(pose, to_target)
    ahead = to_target + 0.08 < STOP_DISTANCE_M ? to_target + 0.08 : STOP_DISTANCE_M
    if v > 0.0 && SlamCore.blocked?(ahead, CORRIDOR_M)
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

    s = "#{STATE_NAMES[@state]} to #{@to_goal ? "goal" : "start"}"
    s += format(" (%.2f m path)", path_length) if @has_path
    s += " (planning)" if @asked >= 0
    s
  end

  private

  # Takes the plan asked for, when it is done.
  #
  # A plan made while the rover drives along a clear path is not taken when
  # it would turn the rover on the spot: where two ways round something cost
  # about the same, each plan can pick the other one, and the rover turns
  # back and forth between them for good (host/slam's Navigator does, as in
  # sim/run.rb --seed 3). It keeps to the way it has until that is blocked.
  def take_plan(pose, now)
    return if @asked < 0

    state = SlamCore.plan_state
    return if state == SlamCore::PLAN_BUSY

    current = @asked == @epoch
    @asked = -1
    return unless current # asked for another leg, or before a stop

    if state == SlamCore::PLAN_FOUND
      xy = SlamCore.path
      if @state == DRIVING && @has_path && !@turning && heading_error(pose, xy[0], xy[1]).abs > TURN_ON_SPOT
        @next_plan = now + REPLAN_S
        return
      end

      @path_x = xy[0]
      @path_y = xy[1]
      @has_path = @path_x.size > 0
    else
      @has_path = false
    end
    @index = 0
    if @has_path
      @next_plan = now + (@state == BLOCKED ? RETRY_S : REPLAN_S)
    else
      @state = NO_PATH
      @next_plan = now + RETRY_S
    end
  end

  # How far a path's lookahead point is off the heading [rad]
  def heading_error(pose, xs, ys)
    n = xs.size
    look = n - 1
    k = 0
    while k < n
      if Math.hypot(xs[k] - pose.x, ys[k] - pose.y) >= LOOKAHEAD_M
        look = k
        break
      end
      k += 1
    end
    FPose.wrap(Math.atan2(ys[look] - pose.y, xs[look] - pose.x) - pose.theta)
  end

  def dist(pose, k)
    Math.hypot(@path_x[k] - pose.x, @path_y[k] - pose.y)
  end

  # Pure pursuit: answers [v, w]
  def follow(pose, to_target)
    n = @path_x.size
    # the nearest path point a little ahead of the last one
    last = @index + 20 < n - 1 ? @index + 20 : n - 1
    best = @index
    best_d = dist(pose, best)
    k = @index + 1
    while k <= last
      d = dist(pose, k)
      if d < best_d
        best = k
        best_d = d
      end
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
    lx = @path_x[look]
    ly = @path_y[look]
    alpha = FPose.wrap(Math.atan2(ly - pose.y, lx - pose.x) - pose.theta)

    @turning = alpha.abs > (@turning ? TURN_DONE : TURN_ON_SPOT)
    if @turning
      w = 2.0 * alpha
      w = TURN_RATE if w > TURN_RATE
      w = -TURN_RATE if w < -TURN_RATE
      w = (w < 0 ? -MIN_TURN_RATE : MIN_TURN_RATE) if w.abs < MIN_TURN_RATE
      return [0.0, w]
    end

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

  def path_length
    total = 0.0
    k = 1
    n = @path_x.size
    while k < n
      total += Math.hypot(@path_x[k] - @path_x[k - 1], @path_y[k] - @path_y[k - 1])
      k += 1
    end
    total
  end
end

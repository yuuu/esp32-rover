# frozen_string_literal: true

require_relative "config"
require_relative "planner"
require_relative "pose"

module RoverSlam
  # Drives the rover back and forth between two remembered points: plans a
  # path on the SLAM map (Planner), follows it (pure pursuit, turning on the
  # spot when the path points well away), stops when something is close
  # ahead, and plans again around it.
  #
  #   nav.start = pose; nav.goal = pose; nav.go!
  #   v, w = nav.update(pose, scan_points, map, now)   # every command period
  #
  # home!(pose) instead drives to pose once and turns to its heading, then
  # waits (home?): to put the rover back where a route starts.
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
    CORRIDOR_M = Config::ROBOT_RADIUS_M + 0.03 # half the width "ahead" covers
    REPLAN_S = 2.0           # plan again this often while driving
    RETRY_S = 1.0            # and this often while blocked or without a path
    DWELL_S = 2.0            # wait this long at each end
    ALIGN_TOLERANCE = 3.0 * Math::PI / 180 # home!: the heading this close to the pose's

    attr_accessor :start, :goal
    attr_reader :state, :path, :target, :legs

    def initialize(planner: Planner.new)
      @planner = planner
      @start = nil
      @goal = nil
      stop!
      @legs = 0
    end

    def ready? = !@start.nil? && !@goal.nil?

    def active? = @state != :idle

    # Start shuttling, first to whichever of the two points is farther
    def go!
      raise "set start and goal first" unless ready?

      @state = :planning
      @target = nil
      @path = nil
      @homing = false
    end

    # Drive to pose (in the map) and turn to its heading, then stop there
    def home!(pose)
      @state = :planning
      @target = pose
      @path = nil
      @turning = false
      @homing = true
    end

    # Whether home! has brought the rover there, facing the way
    def home? = @state == :home

    def stop!
      @state = :idle
      @target = nil
      @path = nil
      @turning = false
      @homing = false
    end

    # pose: where the rover is now; points: the latest scan in the robot frame
    # (Slam#robot_points); now: seconds. Answers the command [v, w].
    def update(pose, points, map, now)
      return [0.0, 0.0] if @state == :idle || @state == :home || pose.nil?
      return align(pose) if @state == :aligning

      @target ||= pose.distance(@goal) >= pose.distance(@start) ? @goal : @start
      if @state == :dwell
        return [0.0, 0.0] if now < @dwell_until

        @target = @target.equal?(@goal) ? @start : @goal
        @state = :planning
        @path = nil
      end

      to_target = pose.distance(@target)
      if to_target < GOAL_TOLERANCE_M && @homing
        @state = :aligning
        @path = nil
        return align(pose)
      end
      if to_target < GOAL_TOLERANCE_M
        @legs += 1
        @state = :dwell
        @dwell_until = now + DWELL_S
        @path = nil
        return [0.0, 0.0]
      end

      # a new leg plans at once; without a path, again only after RETRY_S
      replan(pose, points, map, now) if @state == :planning || now >= @next_plan
      return [0.0, 0.0] if @path.nil?

      v, w = follow(pose, to_target)
      if v.positive? && blocked?(points, [STOP_DISTANCE_M, to_target + 0.08].min)
        @state = :blocked
        @next_plan = now if @next_plan > now + RETRY_S # plan around it soon
        return [0.0, 0.0]
      end
      @state = :driving
      [v, w]
    end

    def status
      case @state
      when :idle then ready? ? "nav: ready (n starts)" : "nav: no goal (g marks it)"
      when :dwell then "nav: arrived (#{@legs} legs)"
      when :aligning then "nav: turning to the start's heading"
      when :home then "nav: back at the start"
      else
        name = @target.equal?(@goal) && !@homing ? "goal" : "start"
        "nav: #{@state} to #{name}#{@path ? format(" (%.2f m path)", path_length) : ""}"
      end
    end

    private

    def replan(pose, points, map, now)
      c = Math.cos(pose.theta)
      s = Math.sin(pose.theta)
      obstacles = points.map { |x, y| [pose.x + c * x - s * y, pose.y + s * x + c * y] }
      @path = @planner.plan(map, [pose.x, pose.y], [@target.x, @target.y], obstacles: obstacles)
      @index = 0
      if @path.nil?
        @state = :no_path
        @next_plan = now + RETRY_S
      else
        @next_plan = now + (@state == :blocked ? RETRY_S : REPLAN_S)
      end
    end

    def follow(pose, to_target)
      # the nearest path point a little ahead of the last one
      dist = ->(p) { Math.hypot(p[0] - pose.x, p[1] - pose.y) }
      last = [@index + 20, @path.size - 1].min
      @index = (@index..last).min_by { |k| dist.call(@path[k]) }
      look = @path[@index..].find { |p| dist.call(p) >= LOOKAHEAD_M } || @path.last
      alpha = Pose.wrap(Math.atan2(look[1] - pose.y, look[0] - pose.x) - pose.theta)

      @turning = alpha.abs > (@turning ? TURN_DONE : TURN_ON_SPOT)
      if @turning
        w = (2.0 * alpha).clamp(-TURN_RATE, TURN_RATE)
        w = MIN_TURN_RATE * (w <=> 0) if w.abs < MIN_TURN_RATE
        return [0.0, w]
      end

      v = [SPEED * [1.0, to_target / SLOW_DOWN_M].min, MIN_SPEED].max
      ld = [dist.call(look), 0.05].max
      w = 2.0 * v * Math.sin(alpha) / ld
      if w.abs > TURN_RATE # too tight at this speed: slow down rather than cut the corner
        v *= TURN_RATE / w.abs
        w = TURN_RATE * (w <=> 0)
      end
      [v, w]
    end

    # Turns on the spot to the target's heading; home once within ALIGN_TOLERANCE
    def align(pose)
      err = Pose.wrap(@target.theta - pose.theta)
      if err.abs < ALIGN_TOLERANCE
        @state = :home
        return [0.0, 0.0]
      end
      w = (2.0 * err).clamp(-TURN_RATE, TURN_RATE)
      w = MIN_TURN_RATE * (w <=> 0) if w.abs < MIN_TURN_RATE
      [0.0, w]
    end

    def blocked?(points, ahead)
      points.any? { |x, y| x.positive? && x < ahead && y.abs < CORRIDOR_M }
    end

    def path_length
      @path.each_cons(2).sum { |a, b| Math.hypot(b[0] - a[0], b[1] - a[1]) }
    end
  end
end

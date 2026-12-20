# frozen_string_literal: true

# What the two VMs say to each other over Task::Queue, which carries Strings.
#
# :sense, main -> slam, every SENSE_PERIOD_MS: the wheel odometry at t_ms,
# what the rover is meant to do (mode), the start and the goal (in the map),
# and the X2's bytes since the last message, as they came.
#
#   x, y (0.1 mm), theta (1e-4 rad), t_ms: int32;  mode, flags: uint8;
#   start x, y, theta, goal x, y, theta (0.1 mm, 1e-4 rad): int32;  X2 bytes...
#
# (t_ms is signed: espinel's Integers are 32-bit, and ms since boot stay
# under 2**31 for 24 days.)
#
# :command, slam -> main, every COMMAND_PERIOD_MS: the velocity command and
# where the slam VM sees the rover.
#
#   v [m/s], w [rad/s], x, y [m], theta [rad]: float32;  the navigator's state: uint8;
#   legs: uint16;  homes, flags: uint8;  the point it steers for x, y [m] and how far off the
#   heading it is [rad]: float32;  the paths it has planned: uint16;  the t_ms of the :sense
#   message it answers: int32;  the longest SLAM step and navigator update since the last
#   report [ms]: float32;  the nearest scan point in the corridor ahead x, y [m] (x < 0: none) and
#   the last plan's time [ms]: float32;  the cells it searched: uint32 (for /api/log)
module Sense
  HEADER = "l<l<l<l<CCl<l<l<l<l<l<"
  HEADER_SIZE = 42

  # modes
  MANUAL = 0  # the browser's arrows drive (or nothing does): the navigator is idle
  SHUTTLE = 1 # shuttle between the start and the goal
  HOME = 2    # drive back to the start once and face as there

  HAS_GOAL = 0x01 # flags: the goal is set

  def self.encode(t_ms, x, y, theta, mode, has_goal, sx, sy, stheta, gx, gy, gtheta, bytes)
    [(x * 10_000).round, (y * 10_000).round, (theta * 10_000).round, t_ms, mode, has_goal ? HAS_GOAL : 0,
     (sx * 10_000).round, (sy * 10_000).round, (stheta * 10_000).round,
     (gx * 10_000).round, (gy * 10_000).round, (gtheta * 10_000).round].pack(HEADER) + bytes
  end

  # A received message's parts
  class Message
    attr_reader :t_ms, :mode, :flags #: Integer
    attr_reader :x, :y, :theta #: Float
    attr_reader :sx, :sy, :stheta #: Float
    attr_reader :gx, :gy, :gtheta #: Float
    attr_reader :bytes #: String

    #: (String) -> void
    def initialize(str)
      v = str.unpack(HEADER)
      @x = v[0].to_i / 10_000.0
      @y = v[1].to_i / 10_000.0
      @theta = v[2].to_i / 10_000.0
      @t_ms = v[3].to_i
      @mode = v[4].to_i
      @flags = v[5].to_i
      @sx = v[6].to_i / 10_000.0
      @sy = v[7].to_i / 10_000.0
      @stheta = v[8].to_i / 10_000.0
      @gx = v[9].to_i / 10_000.0
      @gy = v[10].to_i / 10_000.0
      @gtheta = v[11].to_i / 10_000.0
      @bytes = str.byteslice(HEADER_SIZE, str.bytesize - HEADER_SIZE)
    end

    def has_goal? = (@flags & HAS_GOAL) != 0
  end

  REPORT = "e5CvCCe3vl<e5V"
  STARTED = 0x01 # report flags: SLAM has its first scan (the pose is the map's)
  PLAN_FULL = 0x02 # the last plan went on to the whole seen map
  PLAN_KEPT = 0x04 # and the path followed before was kept (the new one was no better)

  def self.report(v, w, x, y, theta, nav_state, legs, homes, started, lx, ly, alpha, plans, t_ms, step_ms, nav_ms,
                  front_x, front_y, plan_ms, plan_cells, plan_full, plan_kept)
    flags = (started ? STARTED : 0) | (plan_full ? PLAN_FULL : 0) | (plan_kept ? PLAN_KEPT : 0)
    [v, w, x, y, theta, nav_state, legs & 0xffff, homes & 0xff, flags,
     lx, ly, alpha, plans & 0xffff, t_ms, step_ms, nav_ms, front_x, front_y, plan_ms, plan_cells].pack(REPORT)
  end

  # [v, w, x, y, theta, nav_state, legs, homes, flags, lx, ly, alpha, plans, t_ms, step_ms, nav_ms,
  #  front_x, front_y, plan_ms, plan_cells]
  def self.decode_report(str)
    str.unpack(REPORT)
  end
end

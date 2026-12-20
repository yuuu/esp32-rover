# frozen_string_literal: true

# Measures how the wheels behave on the floor the rover stands on, for
# CalibratedDrive (calibration.rb), in about 30 s with the rover turning on
# the spot and driving CAL_STRAIGHT_M ahead and back. main.rb ticks it
# every control period while it runs, in place of the page and the
# navigator, and stores what it answers.
#
#  1. still for CAL_SETTLE_S, until SLAM has its map
#  2. breakaway: turning on the spot each way, both wheels' duty ramps up
#     from 0 at CAL_BREAK_RATE until the wheel has turned CAL_BREAK_COUNTS:
#     the duty that starts it (static friction), for each wheel and direction
#  3. friction: turning on the spot each way, a PI drives both wheels toward each
#     of CAL_KIN_SPEEDS for CAL_KIN_HOLD_S; a line through the duty and the speed
#     each wheel took over the last CAL_KIN_AVG_S (duty = friction + speed /
#     speed per duty: what it did, whether or not it reached the speed) gives the
#     friction that keeps the wheel turning and its speed per duty, for each
#     wheel and direction
#  4. turn: CAL_TURN_RAD on the spot each way by the encoders, on what it has
#     measured so far; SLAM says how far the rover really turned
#  5. distance: CAL_STRAIGHT_M ahead and back by the encoders; SLAM says how
#     far it really went
#
# Steps 2 and 3 drive the motors directly (CalibratedDrive is stopped, and
# only counts); 4 and 5 drive through it. A measure out of the CAL_* bounds,
# or SLAM without a map, ends it with the old calibration kept.
#
#   cal = Calibrator.new
#   cal.start(t, drive)
#   cal.tick(t, dt, drive, x, y, theta, slam_ok) while cal.active?   # x, y, theta: SLAM's pose
#   cal.take_result   # the new calibration once, when it ended well (nil otherwise)
#   cal.status        # what it is doing, or how it ended, for the page
class Calibrator
  OFF = 0
  SETTLE = 1
  BREAK_LEFT = 2
  BREAK_RIGHT = 3
  FRICTION_LEFT = 4
  FRICTION_RIGHT = 5
  TURN_LEFT = 6
  TURN_RIGHT = 7
  AHEAD = 8
  BACK = 9
  STEP_NAMES = ["", "waiting for the map", "breakaway, turning left", "breakaway, turning right",
                "friction, turning left", "friction, turning right", "turn, to the left", "turn, to the right",
                "distance, ahead", "distance, back"].freeze
  WHEEL_NAMES = %w[left right].freeze

  attr_reader :status #: String

  #: () -> void
  def initialize
    @step = OFF
    @status = ""
    @cal = Calibration.defaults
    @before = Calibration.defaults
    @result = Calibration.defaults
    @has_result = false
    @since = 0.0
    @moving = false  # steps 2-5: still moving (else waiting before the next step)
    @until = 0.0     # end of the wait
    @duty = 0.0
    @c0 = [0, 0]
    @moved = [false, false]
    @k = 0           # step 3: which speed
    @integ = [0.0, 0.0]
    @sum_duty = [0.0, 0.0]
    @sum_speed = [0.0, 0.0]
    @n = 0
    # step 3: each speed's measure, [speed, duty], for the left and the right wheel
    @lx = Array.new(0, 0.0)
    @ly = Array.new(0, 0.0)
    @rx = Array.new(0, 0.0)
    @ry = Array.new(0, 0.0)
    @o0 = [0.0, 0.0, 0.0]  # odometry and SLAM at the start of steps 4 and 5
    @s0 = [0.0, 0.0, 0.0]
    @rot_odom = 0.0
    @rot_slam = 0.0
    @lin_odom = 0.0
    @lin_slam = 0.0
  end

  def active? = @step != OFF

  #: (Float, CalibratedDrive) -> void
  def start(t, drive)
    @before = drive.calibration
    @cal = Calibration.defaults
    @has_result = false
    @rot_odom = 0.0
    @rot_slam = 0.0
    @lin_odom = 0.0
    @lin_slam = 0.0
    drive.apply(@cal) # measure from the encoders as they count
    drive.stop
    enter(SETTLE, t, drive)
    puts "Calibrating: keep 30 cm clear ahead of and behind the rover"
  end

  #: (CalibratedDrive) -> void
  def cancel(drive)
    return unless active?

    drive.stop
    drive.apply(@before)
    @step = OFF
    @status = "Calibration stopped: the old one is kept"
    puts @status
  end

  # The calibration it measured, once, when it ended well
  #: () -> Array[Float]?
  def take_result
    return nil unless @has_result

    @has_result = false
    @result
  end

  #: (Float, Float, CalibratedDrive, Float, Float, Float, bool) -> void
  def tick(t, dt, drive, x, y, theta, slam_ok)
    return unless active?

    if !@moving
      return if t < @until

      measure(drive, x, y, theta)
      next_step(t, drive, x, y, theta)
      return
    end
    case @step
    when SETTLE
      next_step(t, drive, x, y, theta) if slam_ok && t - @since >= CAL_SETTLE_S
    when BREAK_LEFT, BREAK_RIGHT
      breakaway(t, dt, drive, @step == BREAK_LEFT ? 1 : -1)
    when FRICTION_LEFT, FRICTION_RIGHT
      friction(t, dt, drive, @step == FRICTION_LEFT ? 1 : -1)
    when TURN_LEFT, TURN_RIGHT
      turn(t, drive, x, y, theta, @step == TURN_LEFT ? 1 : -1)
    when AHEAD, BACK
      straight(t, drive, x, y, theta, @step == AHEAD ? 1 : -1)
    end
  end

  private

  #: (Integer, Float, CalibratedDrive) -> void
  def enter(step, t, drive)
    @step = step
    @since = t
    @moving = true
    @status = format("Calibrating (%d/9): %s", step, STEP_NAMES[step])
    puts @status
    @duty = 0.0
    @k = 0
    @n = 0
    @lx.clear
    @ly.clear
    @rx.clear
    @ry.clear
    2.times do |i|
      @c0[i] = drive.wheel_count(i)
      @moved[i] = false
      @sum_duty[i] = 0.0
      @sum_speed[i] = 0.0
      if step == FRICTION_LEFT || step == FRICTION_RIGHT
        # start from the breakaway duty, so the PI need not wind up
        s = wheel_dir(i, step == FRICTION_LEFT ? 1 : -1)
        @integ[i] = s * @cal[Calibration::BREAKAWAY + Calibration.index(i, s > 0)]
      end
    end
    o = drive.odometry
    @o0[0] = o.x
    @o0[1] = o.y
    @o0[2] = o.theta
  end

  # This step done: brake, and go on to the next after CAL_PAUSE_S
  #: (Float, CalibratedDrive) -> void
  def done(t, drive)
    drive.stop
    @moving = false
    @until = t + CAL_PAUSE_S
  end

  #: (Float, CalibratedDrive, Float, Float, Float) -> void
  def next_step(t, drive, x, y, theta)
    if @step == FRICTION_RIGHT
      # what steps 4 and 5 drive on
      4.times do |k|
        if @cal[Calibration::BREAKAWAY + k] < @cal[Calibration::FRICTION + k]
          @cal[Calibration::BREAKAWAY + k] = @cal[Calibration::FRICTION + k]
        end
      end
      drive.apply(@cal)
    end
    if @step == BACK
      finish(drive)
      return
    end
    enter(@step + 1, t, drive)
    @s0[0] = x
    @s0[1] = y
    @s0[2] = theta
  end

  # The wheel's direction when the rover turns on the spot to the left (dir 1) or right (-1)
  #: (Integer, Integer) -> Integer
  def wheel_dir(i, dir) = i == 0 ? -dir : dir

  #: (Float, Float, CalibratedDrive, Integer) -> void
  def breakaway(t, dt, drive, dir)
    @duty += CAL_BREAK_RATE * dt
    2.times do |i|
      next if @moved[i]

      s = wheel_dir(i, dir)
      if (drive.wheel_count(i) - @c0[i]).abs >= CAL_BREAK_COUNTS
        @moved[i] = true
        @cal[Calibration::BREAKAWAY + Calibration.index(i, s > 0)] = @duty
        drive.motors[i].set(0.0) # brake it while the other ramps on
      else
        drive.motors[i].set(s * @duty)
      end
    end
    if @moved[0] && @moved[1]
      done(t, drive)
    elsif @duty > CAL_BREAK_MAX
      i = @moved[0] ? 1 : 0
      abort_with(drive, format("the %s wheel did not turn at duty %.2f", WHEEL_NAMES[i], CAL_BREAK_MAX))
    end
  end

  #: (Float, Float, CalibratedDrive, Integer) -> void
  def friction(t, dt, drive, dir)
    speed = CAL_KIN_SPEEDS[@k]
    held = t - @since
    2.times do |i|
      s = wheel_dir(i, dir)
      err = s * speed - drive.wheel_speed(i)
      @integ[i] += CAL_KIN_KI * err * dt
      @integ[i] = 1.0 if @integ[i] > 1.0
      @integ[i] = -1.0 if @integ[i] < -1.0
      duty = @integ[i] + CAL_KIN_KP * err
      drive.motors[i].set(duty)
      if held >= CAL_KIN_HOLD_S - CAL_KIN_AVG_S
        @sum_duty[i] += s * duty
        @sum_speed[i] += s * drive.wheel_speed(i)
      end
    end
    @n += 1 if held >= CAL_KIN_HOLD_S - CAL_KIN_AVG_S
    return if held < CAL_KIN_HOLD_S

    2.times do |i|
      v = @sum_speed[i] / @n
      # the line goes through what the wheel did, so it need not have reached speed: only turned
      if v < CAL_KIN_MIN_SPEED
        abort_with(drive, format("the %s wheel hardly turned when held at %.3f m/s (%.3f)", WHEEL_NAMES[i], speed, v))
        return
      end
      if i == 0
        @lx << v
        @ly << @sum_duty[i] / @n
      else
        @rx << v
        @ry << @sum_duty[i] / @n
      end
      @sum_duty[i] = 0.0
      @sum_speed[i] = 0.0
    end
    @n = 0
    @k += 1
    @since = t
    return if @k < CAL_KIN_SPEEDS.size

    2.times do |i|
      s = wheel_dir(i, dir)
      xs = i == 0 ? @lx : @rx
      lo = xs[0]
      hi = xs[0]
      xs.each do |x|
        lo = x if x < lo
        hi = x if x > hi
      end
      if hi - lo < CAL_KIN_MIN_SPREAD
        abort_with(drive, format("the %s wheel turned at %.3f to %.3f m/s, too close to draw a line", WHEEL_NAMES[i], lo, hi))
        return
      end
      fit = i == 0 ? line(@lx, @ly) : line(@rx, @ry)
      f = fit[0]
      per = fit[1] > 0.0 ? 1.0 / fit[1] : 0.0
      if f < 0.0
        f = 0.0 # a floor that holds the wheel less than the model's 0 friction
      end
      unless f <= CAL_FRICTION_MAX && per >= CAL_SPEED_MIN && per <= CAL_SPEED_MAX
        abort_with(drive, format("the %s wheel's friction %.2f, %.2f m/s per duty, out of bounds", WHEEL_NAMES[i], f, per))
        return
      end
      k = Calibration.index(i, s > 0)
      @cal[Calibration::FRICTION + k] = f
      @cal[Calibration::SPEED + k] = per
    end
    done(t, drive)
  end

  # Least squares y = a + b x: [a, b]
  #: (Array[Float], Array[Float]) -> Array[Float]
  def line(xs, ys)
    n = xs.size
    mx = 0.0
    my = 0.0
    n.times do |j|
      mx += xs[j]
      my += ys[j]
    end
    mx /= n
    my /= n
    sxy = 0.0
    sxx = 0.0
    n.times do |j|
      sxy += (xs[j] - mx) * (ys[j] - my)
      sxx += (xs[j] - mx) * (xs[j] - mx)
    end
    b = sxx > 0.0 ? sxy / sxx : 0.0
    [my - b * mx, b]
  end

  #: (Float, CalibratedDrive, Float, Float, Float, Integer) -> void
  def turn(t, drive, x, y, theta, dir)
    if (drive.odometry.theta - @o0[2]).abs >= CAL_TURN_RAD
      done(t, drive)
      @until = t + CAL_SETTLE_S # let SLAM catch up before measuring
      return
    end
    drive.set(0.0, dir * CAL_TURN_RATE)
  end

  #: (Float, CalibratedDrive, Float, Float, Float, Integer) -> void
  def straight(t, drive, x, y, theta, dir)
    o = drive.odometry
    gone = (o.x - @o0[0]) * Math.cos(@o0[2]) + (o.y - @o0[1]) * Math.sin(@o0[2])
    if gone.abs >= CAL_STRAIGHT_M
      done(t, drive)
      @until = t + CAL_SETTLE_S
      return
    end
    drive.set(dir * CAL_STRAIGHT_SPEED, 0.0)
  end

  # Steps 4 and 5, once SLAM has caught up: how far the encoders and SLAM say it went
  #: (CalibratedDrive, Float, Float, Float) -> void
  def measure(drive, x, y, theta)
    o = drive.odometry
    if @step == TURN_LEFT || @step == TURN_RIGHT
      od = o.theta - @o0[2]
      sd = od + wrap(theta - @s0[2] - od) # SLAM's heading need not be continuous
      @rot_odom += od.abs
      @rot_slam += sd.abs
      puts format("  turned %.1f deg by the encoders, %.1f deg by SLAM", od * 180 / Math::PI, sd * 180 / Math::PI)
    elsif @step == AHEAD || @step == BACK
      od = (o.x - @o0[0]) * Math.cos(@o0[2]) + (o.y - @o0[1]) * Math.sin(@o0[2])
      sd = (x - @s0[0]) * Math.cos(@s0[2]) + (y - @s0[1]) * Math.sin(@s0[2])
      @lin_odom += od.abs
      @lin_slam += sd.abs
      puts format("  went %.3f m by the encoders, %.3f m by SLAM", od, sd)
    end
  end

  #: (Float) -> Float
  def wrap(a)
    a -= 2 * Math::PI while a > Math::PI
    a += 2 * Math::PI while a < -Math::PI
    a
  end

  #: (CalibratedDrive) -> void
  def finish(drive)
    lin = @lin_odom > 0.0 ? @lin_slam / @lin_odom : 0.0
    rot = @rot_odom > 0.0 ? @rot_slam / @rot_odom : 0.0
    if lin < CAL_SCALE_MIN || lin > CAL_SCALE_MAX || rot < CAL_SCALE_MIN || rot > CAL_SCALE_MAX
      abort_with(drive, format("SLAM saw the rover go x%.3f and turn x%.3f of what the encoders say: out of bounds", lin, rot))
      return
    end
    @cal[Calibration::LINEAR] = lin
    @cal[Calibration::ROTATION] = rot
    drive.apply(@cal)
    @result = @cal
    @has_result = true
    @step = OFF
    @status = "Calibrated: #{Calibration.describe(@cal)}"
    puts @status
  end

  #: (CalibratedDrive, String) -> void
  def abort_with(drive, why)
    drive.stop
    drive.apply(@before)
    @step = OFF
    @status = "Calibration failed: #{why}. The old one is kept"
    puts @status
  end
end

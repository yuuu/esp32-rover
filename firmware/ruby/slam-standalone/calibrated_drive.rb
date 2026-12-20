# frozen_string_literal: true

# The rover package's Drive, run on the floor's calibration (calibration.rb):
#
# - Each wheel's feedforward is its friction on this floor (toward the target)
#   on top of Drive's (the target over WHEEL_SPEED_AT_FULL_DUTY), so the PI only
#   trims. Turning on the spot takes far more than driving straight (the tyres
#   scrub sideways and the caster swings), so the friction is the turning one
#   and the straight one mixed as the wheel's target is made of the turn and of
#   the forward speed. A wheel still or nearly still (under
#   BREAKAWAY_SPEED_RATIO of its target) gets the breakaway duty in place of
#   the turning friction, to start without the PI having to wind up: a mat
#   holds a still wheel harder than a turning one.
# - A wheel's integral is cleared when its target turns around: on a mat it
#   was holding the wheel against friction the other way, and it kept the
#   rover turning for most of a second after a turn on the spot.
# - The odometry is scaled by how far the rover really moves and turns per what
#   the encoders count on this floor (its tyres sink into a mat), and so are the
#   targets: set(v, w) asks the wheels for what moves the rover at v and w.
#
# With the defaults (no calibration) it does what Drive does, but for the
# cleared integral. Calibrator drives the motors itself and reads the wheels
# through wheel_speed and wheel_count. Needs `require "rover"` and calibration.rb first.
class CalibratedDrive < Drive
  #: () -> void
  def initialize
    super
    @cal = Calibration.defaults
    @last_sign = [0, 0]
    @lin = 0.0  # each wheel's target is lin -+ turn
    @turn = 0.0
  end

  #: (Array[Float]) -> void
  def apply(cal)
    @cal = cal
  end

  def calibration = @cal

  # Target linear velocity v [m/s] and angular velocity w [rad/s] (counterclockwise positive)
  #: (Float, Float) -> void
  def set(v, w)
    lin = v / @cal[Calibration::LINEAR]
    rot = w / @cal[Calibration::ROTATION]
    @lin = lin
    @turn = rot * TRACK_WIDTH_M / 2.0
    @target[0] = lin - @turn
    @target[1] = lin + @turn
    @stopped = false
  end

  def stop
    super
    @last_sign[0] = 0
    @last_sign[1] = 0
  end

  # Measured linear [m/s] and angular [rad/s] velocity, on this floor
  def measured_v = (@speed[0] + @speed[1]) / 2.0 * @cal[Calibration::LINEAR]
  def measured_w = (@speed[1] - @speed[0]) / TRACK_WIDTH_M * @cal[Calibration::ROTATION]

  # Wheel i's speed by its encoder [m/s] (after the low-pass), and its count
  def wheel_speed(i) = @speed[i]
  def wheel_count(i) = @last_count[i]

  #: (Float) -> void
  def tick(dt)
    2.times do |i|
      count = @encoders[i].count
      @dist[i] = (count - @last_count[i]) * M_PER_COUNT
      @last_count[i] = count
      @speed[i] += WHEEL_SPEED_LPF * (@dist[i] / dt - @speed[i])
    end
    # the odometry on this floor: the wheels' travel and turn, scaled
    ds = (@dist[0] + @dist[1]) / 2.0 * @cal[Calibration::LINEAR]
    half = (@dist[1] - @dist[0]) / 2.0 * @cal[Calibration::ROTATION]
    @odometry.update(ds - half, ds + half)
    return if @stopped # stay braked

    2.times do |i|
      target = @target[i]
      sign = 0
      sign = 1 if target > 0.0
      sign = -1 if target < 0.0
      if sign != 0
        @integral[i] = 0.0 if @last_sign[i] != 0 && sign != @last_sign[i]
        @last_sign[i] = sign
      end
      err = target - @speed[i]
      integral = @integral[i] + err * dt
      integral = INTEGRAL_LIMIT if integral > INTEGRAL_LIMIT
      integral = -INTEGRAL_LIMIT if integral < -INTEGRAL_LIMIT
      @integral[i] = integral
      @motors[i].set(feedforward(i, target) + WHEEL_KP * err + WHEEL_KI * integral)
    end
  end

  private

  # The duty that turns wheel i at target on this floor
  #: (Integer, Float) -> Float
  def feedforward(i, target)
    return 0.0 if target == 0.0

    k = Calibration.index(i, target > 0.0)
    turning = @cal[Calibration::TURN + k]
    if @speed[i].abs < target.abs * BREAKAWAY_SPEED_RATIO || (target > 0.0) != (@speed[i] > 0.0)
      turning = @cal[Calibration::BREAKAWAY + k]
    end
    # how much of the target is the turn: 1 turning on the spot, 0 driving straight
    share = @turn.abs / (@turn.abs + @lin.abs)
    friction = turning * share + @cal[Calibration::STRAIGHT + k] * (1.0 - share)
    ff = target / WHEEL_SPEED_AT_FULL_DUTY
    target > 0.0 ? ff + friction : ff - friction
  end
end

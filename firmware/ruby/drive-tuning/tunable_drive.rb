# The wheel control with every number the host can change while it runs (packet 'K'), so
# trying a controller needs no new build. On DEFAULTS it is the rover package's Drive, with
# slam-bridge's acceleration limits; the friction feedforward and the odometry scales are
# slam-standalone-calibrate's CalibratedDrive's.
#
# Modes: STOP brakes; VELOCITY drives at (v, w) within the limits; DUTY sets each motor's duty
# as it is given, for measuring the motors themselves.
class TunableDrive
  M_PER_COUNT = Math::PI * WHEEL_DIAMETER_M / ENC_COUNTS_PER_REV

  STOP = 0
  VELOCITY = 1
  DUTY = 2

  # The parameters, by index (the host's host/drive-tuning/lib/drive_tuning/params.rb names them)
  KP = 0              # speed error [m/s] -> duty
  KI = 1
  I_LIMIT = 2         # the integral [m] within +-this
  LPF = 3             # low-pass on the measured speed (1: none)
  FULL_SPEED = 4      # [m/s] at duty 1: the feedforward is target / this
  LINEAR_ACCEL = 5    # [m/s^2]
  ANGULAR_ACCEL = 6   # [rad/s^2]
  MAX_SPEED = 7       # [m/s]
  MAX_TURN = 8        # [rad/s]
  BREAKAWAY_RATIO = 9 # a wheel under this times its target counts as still
  FLIP = 10           # 1: clear a wheel's integral when its target turns around
  LINEAR_SCALE = 11   # odometry and targets: what the rover really goes per what the encoders say
  ROTATION_SCALE = 12
  F_TURN = 13         # 4: lf lb rf rb, friction turning on the spot (duty)
  F_STRAIGHT = 17     # 4: the same driving straight
  F_BREAKAWAY = 21    # 4: the duty that starts a still wheel (when more than the friction)
  COUNT = 25

  DEFAULTS = [WHEEL_KP, WHEEL_KI, 0.1, WHEEL_SPEED_LPF, WHEEL_SPEED_AT_FULL_DUTY,
              0.5, 6.0, 0.3, 2.5, 0.3, 0.0, 1.0, 1.0,
              0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0].freeze

  attr_reader :odometry, :mode, :params, :target, :speed, :duty, :count

  def initialize
    motor_a = [PIN_MOTOR_A_IN1, PIN_MOTOR_A_IN2]
    motor_b = [PIN_MOTOR_B_IN1, PIN_MOTOR_B_IN2]
    enc_a = [PIN_ENC_A_A, PIN_ENC_A_B]
    enc_b = [PIN_ENC_B_A, PIN_ENC_B_B]
    ml = LEFT_IS_A ? motor_a : motor_b
    mr = LEFT_IS_A ? motor_b : motor_a
    el = LEFT_IS_A ? enc_a : enc_b
    er = LEFT_IS_A ? enc_b : enc_a
    # index 0 is left, 1 is right
    @motors = [Motor.new(ml[0], ml[1], MOTOR_L_INVERT), Motor.new(mr[0], mr[1], MOTOR_R_INVERT)]
    @encoders = [Encoder.new(el[0], el[1], ENC_L_INVERT), Encoder.new(er[0], er[1], ENC_R_INVERT)]
    @odometry = Odometry.new(TRACK_WIDTH_M)
    @params = Array.new(COUNT, 0.0)
    COUNT.times { |k| @params[k] = DEFAULTS[k] }
    @count = [@encoders[0].count, @encoders[1].count]
    @speed = [0.0, 0.0]
    @target = [0.0, 0.0]
    @duty = [0.0, 0.0]
    @integral = [0.0, 0.0]
    @last_sign = [0, 0]
    @v = 0.0 # after the acceleration limits
    @w = 0.0
    @cmd_v = 0.0
    @cmd_w = 0.0
    @mode = STOP
  end

  def set_param(k, value)
    @params[k] = value if k >= 0 && k < COUNT
  end

  # Drive at (v, w) [m/s, rad/s], reached within the acceleration limits
  def command(v, w)
    if @mode != VELOCITY
      @v = 0.0
      @w = 0.0
      @mode = VELOCITY
    end
    @cmd_v = clamp(v, @params[MAX_SPEED])
    @cmd_w = clamp(w, @params[MAX_TURN])
  end

  # Set each motor's duty as given (-1 to 1)
  def command_duty(left, right)
    @mode = DUTY
    @target[0] = 0.0
    @target[1] = 0.0
    @duty[0] = clamp(left, 1.0)
    @duty[1] = clamp(right, 1.0)
  end

  # Brake both wheels and clear the controller
  def stop
    @mode = STOP
    @v = 0.0
    @w = 0.0
    2.times do |i|
      @target[i] = 0.0
      @duty[i] = 0.0
      @integral[i] = 0.0
      @last_sign[i] = 0
    end
  end

  # Every control period: the encoders, the odometry, then both wheels
  def tick(dt)
    dist = [0.0, 0.0]
    2.times do |i|
      c = @encoders[i].count
      dist[i] = (c - @count[i]) * M_PER_COUNT
      @count[i] = c
      @speed[i] += @params[LPF] * (dist[i] / dt - @speed[i])
    end
    ds = (dist[0] + dist[1]) / 2.0 * @params[LINEAR_SCALE]
    half = (dist[1] - dist[0]) / 2.0 * @params[ROTATION_SCALE]
    @odometry.update(ds - half, ds + half)

    velocity(dt) if @mode == VELOCITY
    2.times { |i| @motors[i].set(@duty[i]) }
  end

  private

  def clamp(x, limit)
    return limit if x > limit
    return -limit if x < -limit
    x
  end

  def velocity(dt)
    @v += clamp(@cmd_v - @v, @params[LINEAR_ACCEL] * dt)
    @w += clamp(@cmd_w - @w, @params[ANGULAR_ACCEL] * dt)
    if @v == 0.0 && @w == 0.0 && @cmd_v == 0.0 && @cmd_w == 0.0
      # brake rather than hold zero speed with the PI loop, as slam-bridge does
      2.times do |i|
        @target[i] = 0.0
        @duty[i] = 0.0
        @integral[i] = 0.0
        @last_sign[i] = 0
      end
      return
    end
    lin = @v / @params[LINEAR_SCALE]
    turn = @w / @params[ROTATION_SCALE] * TRACK_WIDTH_M / 2.0
    @target[0] = lin - turn
    @target[1] = lin + turn
    share = turn.abs + lin.abs > 0.0 ? turn.abs / (turn.abs + lin.abs) : 0.0
    2.times do |i|
      target = @target[i]
      sign = target > 0.0 ? 1 : (target < 0.0 ? -1 : 0)
      @integral[i] = 0.0 if @params[FLIP] > 0.5 && sign != 0 && sign != @last_sign[i]
      @last_sign[i] = sign if sign != 0
      err = target - @speed[i]
      integral = clamp(@integral[i] + err * dt, @params[I_LIMIT])
      @integral[i] = integral
      @duty[i] = feedforward(i, target, share) + @params[KP] * err + @params[KI] * integral
    end
  end

  def feedforward(i, target, share)
    return 0.0 if target == 0.0

    k = i * 2 + (target > 0.0 ? 0 : 1)
    friction = @params[F_TURN + k] * share + @params[F_STRAIGHT + k] * (1.0 - share)
    still = @speed[i].abs < target.abs * @params[BREAKAWAY_RATIO] || (target > 0.0) != (@speed[i] > 0.0)
    friction = @params[F_BREAKAWAY + k] if still && @params[F_BREAKAWAY + k] > friction
    ff = target / @params[FULL_SPEED]
    target > 0.0 ? ff + friction : ff - friction
  end
end

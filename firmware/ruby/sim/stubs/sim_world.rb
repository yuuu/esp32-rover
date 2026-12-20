# frozen_string_literal: true

# The simulated rover behind the stubbed espinel packages: a clock that
# sleep advances, two motors that follow the duty the PWM pins set, and the
# encoder counts their wheels turn.
#
# A floor other than an ideal one: SimWorld.floor(static, kinetic, slip, scrub).
# A still wheel starts only past the static friction (in duty), a turning
# one loses the kinetic friction from its duty (and scrub more while the two
# wheels turn opposite ways: on the spot the tyres scrub sideways), and the
# rover really moves slip times what the wheels turn (a mat: the tyres sink).
# The default (0, 0, 1.0, 0) is the ideal floor.
module SimWorld
  DT = 0.001
  MOTOR_TAU = 0.05 # s, the motors' time constant
  MAX_SPEED = 0.87 # m/s at full duty (rover_config.rb assumes 0.85)

  @time = 0.0
  @duty = Hash.new(100.0) # by pin: percent
  @speed = Hash.new(0.0)  # by motor pins: m/s
  @count = Hash.new(0.0)  # by encoder pin_a: counts
  @truth = [0.0, 0.0, 0.0]
  @button_at = nil
  @static = 0.0
  @kinetic = 0.0
  @slip = 1.0
  @scrub = 0.0
  @stuck = Hash.new(true) # by motor pins: held still by static friction

  class << self
    attr_accessor :time, :button_at
    attr_reader :duty, :truth

    def count(pin_a) = @count[pin_a].round

    def floor(static, kinetic, slip = 1.0, scrub = 0.0)
      @static = static
      @kinetic = kinetic
      @slip = slip
      @scrub = scrub
    end

    # IN/IN mode: forward is IN1 high, IN2 PWM; the fraction of IN2 low is the duty
    def motor_duty(in1, in2) = (@duty[in1] - @duty[in2]) / 100.0

    def advance(seconds)
      (seconds / DT).round.times { step }
    end

    def step
      @time += DT
      per_count = Math::PI * WHEEL_DIAMETER_M / ENC_COUNTS_PER_REV
      # left and right as rover_config.rb maps them, including the inverted motors and encoders
      wheels = [[PIN_MOTOR_B_IN1, PIN_MOTOR_B_IN2, PIN_ENC_B_A, MOTOR_L_INVERT, ENC_L_INVERT],
                [PIN_MOTOR_A_IN1, PIN_MOTOR_A_IN2, PIN_ENC_A_A, MOTOR_R_INVERT, ENC_R_INVERT]]
      wheels = wheels.reverse if LEFT_IS_A
      opposite = @speed[wheels[0][0]] * @speed[wheels[1][0]] < 0.0
      dist = wheels.map do |in1, in2, enc, motor_inv, enc_inv|
        duty = motor_duty(in1, in2) * (motor_inv ? -1 : 1)
        if @static.zero? && @kinetic.zero? && @scrub.zero?
          @speed[in1] += (duty * MAX_SPEED - @speed[in1]) * DT / MOTOR_TAU
        else
          friction_step(in1, duty, opposite ? @kinetic + @scrub : @kinetic)
        end
        d = @speed[in1] * DT
        @count[enc] += d / per_count * (enc_inv ? -1 : 1)
        d * @slip
      end
      ds = (dist[0] + dist[1]) / 2
      dth = (dist[1] - dist[0]) / TRACK_WIDTH_M
      @truth[0] += ds * Math.cos(@truth[2] + dth / 2)
      @truth[1] += ds * Math.sin(@truth[2] + dth / 2)
      @truth[2] += dth
    end

    # A motor's speed on a floor with friction: held still until the duty
    # passes the static friction, then driven by the duty less the kinetic
    # friction, which stops it rather than turning it around
    def friction_step(pins, duty, kinetic)
      if @stuck[pins]
        @speed[pins] = 0.0
        return if duty.abs <= @static

        @stuck[pins] = false
      end
      dir = @speed[pins].abs > 1e-4 ? (@speed[pins] <=> 0) : (duty <=> 0)
      @speed[pins] += ((duty - dir * kinetic) * MAX_SPEED - @speed[pins]) * DT / MOTOR_TAU
      return if dir.zero? || (@speed[pins] <=> 0) == dir

      @speed[pins] = 0.0
      @stuck[pins] = true
    end
  end
end

module Kernel
  def sleep(seconds = nil)
    SimWorld.advance(seconds.to_f)
    seconds.to_i
  end
end

module Process
  def self.clock_gettime(*) = SimWorld.time
end

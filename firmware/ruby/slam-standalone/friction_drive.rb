# frozen_string_literal: true

# The rover package's Drive, with its wheel speed control made to cope with
# friction (a mat or a carpet holds the wheels much more than a wooden floor):
#
# - Once a wheel has been commanded but not turning for STALL_GRACE_S (longer
#   than the motor takes to start), its integral grows by STALL_DUTY_RATE
#   (duty per second) on top of the PI's own. The navigator
#   drives slowly (a wheel turns at 0.03 to 0.04 m/s when the rover turns on
#   the spot, a feedforward of duty 0.05 or so), and the PI alone, growing by
#   its gain times that small error, took seconds to build up the duty a
#   held wheel needs to break away: turns ended short or overshot.
#   A fixed duty added toward the target instead (friction feedforward)
#   made the wheels run fast on a wooden floor; this does nothing there.
# - The integral stops growing while the duty is pinned at full in the
#   direction it pushes (anti-windup), so it does not overshoot once the
#   wheel turns again. With that, it may grow to full duty by itself.
# - When a wheel's target turns around (the rover stops turning on the spot
#   and drives off, so the wheel that turned backward now turns forward), the
#   integral changes sign: the friction it was overcoming now pushes the other
#   way. Kept as it was, it held the wheel backward for most of a second on a
#   mat, and the rover went on turning 25 to 40 degrees past where it stopped.
# - It reports on the console when a wheel is held still (commanded but not
#   turning for STALL_REPORT_S), when it turns again and at what duty, and
#   when the duty stays at full: a wheel held at full duty wants more than
#   the motor gives at its voltage, which software cannot help.
#
# Needs `require "rover"` and standalone_config.rb first.
class FrictionDrive < Drive
  WHEEL_NAMES = %w[left right].freeze
  # The integral may give full duty by itself (Drive's INTEGRAL_LIMIT stops at
  # 0.6): the anti-windup keeps it from growing further
  FULL_INTEGRAL = 1.0 / WHEEL_KI

  def initialize
    super
    @duty = [0.0, 0.0]
    @peak = [0.0, 0.0]      # the largest duty while held still
    @still_s = [0.0, 0.0]   # how long the wheel has been commanded but not turning
    @stalled = [false, false]
    @full_s = [0.0, 0.0]    # how long the duty has been at full
    @full_told = [false, false]
    @last_sign = [0, 0]     # the sign of the last nonzero target
  end

  def stop
    super
    2.times do |i|
      @duty[i] = 0.0
      @last_sign[i] = 0
    end
  end

  def tick(dt)
    2.times do |i|
      count = @encoders[i].count
      @dist[i] = (count - @last_count[i]) * M_PER_COUNT
      @last_count[i] = count
      @speed[i] += WHEEL_SPEED_LPF * (@dist[i] / dt - @speed[i])
    end
    @odometry.update(@dist[0], @dist[1])
    2.times { |i| watch(i, dt) }
    return if @stopped # stay braked

    2.times do |i|
      target = @target[i]
      # the wheel's target turned around: the friction it overcomes now pushes the other way
      sign = target > 0.0 ? 1 : (target < 0.0 ? -1 : 0)
      @integral[i] = -@integral[i] if sign != 0 && @last_sign[i] != 0 && sign != @last_sign[i]
      @last_sign[i] = sign if sign != 0
      err = target - @speed[i]
      ff = target / WHEEL_SPEED_AT_FULL_DUTY
      integral = @integral[i] + err * dt
      if target != 0.0 && @still_s[i] >= STALL_GRACE_S # commanded but held still: build the duty up fast
        boost = STALL_DUTY_RATE / WHEEL_KI * dt
        integral += target > 0.0 ? boost : -boost
      end
      integral = FULL_INTEGRAL if integral > FULL_INTEGRAL
      integral = -FULL_INTEGRAL if integral < -FULL_INTEGRAL
      duty = ff + WHEEL_KP * err + WHEEL_KI * integral
      # past full duty: grow the integral only up to where the duty is full (anti-windup)
      if duty > 1.0 && integral > @integral[i]
        integral = (1.0 - ff - WHEEL_KP * err) / WHEEL_KI
        integral = @integral[i] if integral < @integral[i]
        duty = ff + WHEEL_KP * err + WHEEL_KI * integral
      elsif duty < -1.0 && integral < @integral[i]
        integral = (-1.0 - ff - WHEEL_KP * err) / WHEEL_KI
        integral = @integral[i] if integral > @integral[i]
        duty = ff + WHEEL_KP * err + WHEEL_KI * integral
      end
      @integral[i] = integral
      duty = 1.0 if duty > 1.0
      duty = -1.0 if duty < -1.0
      @duty[i] = duty
      @motors[i].set(duty)
    end
  end

  private

  # Reports a wheel held still, turning again, or held at full duty
  def watch(i, dt)
    name = WHEEL_NAMES[i]
    if @target[i] != 0.0 && @dist[i] == 0.0
      @still_s[i] += dt
      @peak[i] = @duty[i].abs if @duty[i].abs > @peak[i]
      if !@stalled[i] && @still_s[i] >= STALL_REPORT_S
        @stalled[i] = true
        puts format("%s wheel held still: target %.3f m/s, duty %.2f", name, @target[i], @duty[i])
      end
    else
      if @stalled[i]
        if @dist[i] != 0.0
          puts format("%s wheel turning again after %.1f s, at duty %.2f", name, @still_s[i], @duty[i].abs)
        else
          puts format("%s wheel stopped while held still (duty reached %.2f)", name, @peak[i])
        end
      end
      @stalled[i] = false
      @still_s[i] = 0.0
      @peak[i] = 0.0
    end

    if @duty[i].abs > 0.999
      @full_s[i] += dt
      if !@full_told[i] && @full_s[i] >= STALL_REPORT_S
        @full_told[i] = true
        puts format("%s wheel at full duty for %.1f s (target %.3f m/s, turning at %.3f m/s): " \
                    "more than the motor gives", name, @full_s[i], @target[i], @speed[i])
      end
    else
      @full_s[i] = 0.0
      @full_told[i] = false
    end
  end
end

require "slam_core"

# One motor on the TC78H653FTG in IN/IN mode, as firmware/ruby/packages/rover's
# Motor, on SlamCore's 20 kHz PWM (picoruby-pwm's timer is 14 bits, which
# cannot run at 20 kHz).
#
# One input is held H and PWM goes to the other, switching between drive and brake.
#   Forward: IN1=H, IN2=PWM (brake while H) -> duty d is the fraction of IN2 that is L
#   Reverse: IN1=PWM, IN2=H
#   Stop:    IN1=IN2=H (brake)
class Motor
  def initialize(pin_in1, pin_in2, invert)
    # high from the start: brake
    @in1 = SlamCore.pwm_init(pin_in1, MOTOR_PWM_HZ)
    @in2 = SlamCore.pwm_init(pin_in2, MOTOR_PWM_HZ)
    @invert = invert
  end

  # duty: -1.0 (reverse) to +1.0 (forward). 0 brakes
  def set(duty)
    duty = -duty if @invert
    duty = 1.0 if duty > 1.0
    duty = -1.0 if duty < -1.0
    off = ((1.0 - duty.abs) * 1000.0).round
    if duty >= 0.0
      SlamCore.pwm_set(@in1, 1000)
      SlamCore.pwm_set(@in2, off)
    else
      SlamCore.pwm_set(@in1, off)
      SlamCore.pwm_set(@in2, 1000)
    end
  end
end

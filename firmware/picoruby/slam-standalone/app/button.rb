require "gpio"

# The XIAO BOOT button (LOW when pressed), on PicoRuby's GPIO
class Button
  def initialize
    @pin = GPIO.new(PIN_START_BUTTON, GPIO::IN | GPIO::PULL_UP)
  end

  def pressed?
    @pin.read == 0
  end
end

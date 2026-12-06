# frozen_string_literal: true

# Runs ../main.rb in CRuby against a simulated rover, in real time: the espinel packages are
# stand-ins that drive and count simulated wheels (../../sim/stubs/, as for ruby/square), the X2
# on the UART (stubs/) sees host/slam's sample room from the simulated pose, and the UDP socket is
# CRuby's. Point the host's bin/rover drive at it to try the whole loop without the board:
#
#   ruby firmware/ruby/slam-bridge/sim/run.rb &
#   cd host/slam && bin/rover drive 127.0.0.1

# the real sleep, before sim_world replaces it with one that only advances the simulated clock
module Kernel
  alias real_sleep_for_sim sleep
end
require_relative "../../sim/setup"
$LOAD_PATH.unshift File.join(__dir__, "stubs")

# sleep waits for real, and the simulated rover keeps up
module Kernel
  def sleep(seconds = nil)
    real_sleep_for_sim(seconds)
    SimWorld.advance(seconds.to_f)
    seconds.to_i
  end
end

# the Wi-Fi settings, whether or not there is a config.rb
WIFI_SSID = "sim"
WIFI_PASSWORD = ""
$LOADED_FEATURES << File.expand_path("../config.rb", __dir__)

$stdout.sync = true
at_exit do
  x, y, th = SimWorld.truth
  puts format("truth: x=%.3f y=%.3f theta=%.1f deg (simulated %.1f s)", x, y, th * 180 / Math::PI, SimWorld.time)
end
load File.expand_path("../main.rb", __dir__)

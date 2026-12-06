# frozen_string_literal: true

# Runs ../main.rb in CRuby against a simulated rover (stubs/), in real time: the espinel packages
# are stand-ins that drive and count simulated wheels (ruby-square's), the X2 on the UART sees
# host/ruby-slam's sample room from the simulated pose, and the UDP socket is CRuby's. Point
# bin/slam_bridge at it to try the whole loop without the board:
#
#   ruby firmware/ruby-slam-bridge/sim/run.rb &
#   cd host/ruby-slam && bin/slam_bridge 127.0.0.1
$LOAD_PATH.unshift File.join(__dir__, "stubs")
# the real sleep, before sim_world replaces it with one that only advances the simulated clock
module Kernel
  alias real_sleep_for_sim sleep
end
require "sim_world"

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

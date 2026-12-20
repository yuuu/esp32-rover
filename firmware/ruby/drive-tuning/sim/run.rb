# frozen_string_literal: true

# Runs ../main.rb in CRuby against a simulated rover, in real time, as slam-bridge's sim/run.rb
# does (and with its network and X2 stubs): host/drive-tuning's bin/tune drives it as the rover.
#
#   ruby firmware/ruby/drive-tuning/sim/run.rb [--floor STATIC,KINETIC,SLIP,SCRUB] &
#   cd host/drive-tuning && bin/tune --host 127.0.0.1 ping
#
# --floor gives SimWorld.floor's friction (duty) and slip, where SimWorld has it.

module Kernel
  alias real_sleep_for_sim sleep
end
require_relative "../../sim/setup"
$LOAD_PATH.unshift File.expand_path("../../slam-bridge/sim/stubs", __dir__)

module Kernel
  def sleep(seconds = nil)
    real_sleep_for_sim(seconds)
    SimWorld.advance(seconds.to_f)
    seconds.to_i
  end
end

if (i = ARGV.index("--floor"))
  floor = ARGV[i + 1].split(",").map(&:to_f)
  abort "this SimWorld has no floor model" unless SimWorld.respond_to?(:floor)
  SimWorld.floor(*floor)
end

WIFI_SSID = "sim"
WIFI_PASSWORD = ""
$LOADED_FEATURES << File.expand_path("../config.rb", __dir__)

$stdout.sync = true
at_exit do
  x, y, th = SimWorld.truth
  puts format("truth: x=%.3f y=%.3f theta=%.1f deg (simulated %.1f s)", x, y, th * 180 / Math::PI, SimWorld.time)
end
load File.expand_path("../main.rb", __dir__)

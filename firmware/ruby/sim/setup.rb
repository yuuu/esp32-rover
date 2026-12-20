# frozen_string_literal: true

# What a Ruby project's sim/run.rb requires first, to run the project in CRuby the way espinel
# builds it with Spinel:
#
# - stubs/ stands in for espinel's gpio, pwm, pulse_counter and preferences packages, driving and counting the
#   wheels of a simulated rover (SimWorld), whose clock sleep advances;
# - each package under ../packages is put on $LOAD_PATH twice: its own directory, for
#   `require "rover"` (Spinel's colocated form, packages/rover/rover.rb), and the directory it is
#   in, for `require "rover/link"` (packages/rover/link.rb), which CRuby resolves as Spinel does.
packages = File.expand_path("../packages", __dir__)
$LOAD_PATH.unshift(File.join(__dir__, "stubs"), packages, *Dir[File.join(packages, "*")].select { File.directory?(_1) })
require "sim_world"

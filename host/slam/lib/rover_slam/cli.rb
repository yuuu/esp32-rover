# frozen_string_literal: true

require "optparse"
require_relative "../rover_slam"
require_relative "cli/drive"
require_relative "cli/control"
require_relative "cli/simulate"
require_relative "cli/fake"

module RoverSlam
  # bin/rover's subcommands. Each one's options and what it does are in its
  # own file under cli/.
  module CLI
    OUT = File.expand_path("../../out", __dir__) # where map.png goes by default

    USAGE = <<~TEXT
      usage: bin/rover COMMAND [options]

        drive ROVER_ADDRESS   drive the rover (or the fake one) and map with SLAM
                              [--port N] [--auto] [--goal X,Y] [--seconds S] [--out DIR]
        status ROVER_ADDRESS  the slam-standalone firmware's mode and route [--port N]
        teach ROVER_ADDRESS   make it forget its route and restart into teaching [--port N]
        simulate              the whole pipeline offline, checked against the ground truth
                              [--seconds S] [--goal X,Y] [--legs N] [--obstacle] [--seed N] [--out DIR]
        fake                  a simulated rover on UDP, in real time [--port N] [--seed N]
        help                  this list

      bin/rover COMMAND --help lists a command's options.
    TEXT

    def self.run(argv)
      command = argv.shift
      case command
      when "drive" then Drive.run(argv)
      when *Control::COMMANDS then Control.run(command, argv)
      when "simulate" then Simulate.run(argv)
      when "fake" then Fake.run(argv)
      when nil, "help", "-h", "--help" then puts USAGE
      else abort "bin/rover: unknown command #{command}\n\n#{USAGE}"
      end
    rescue OptionParser::ParseError => e
      abort "bin/rover #{command}: #{e.message} (bin/rover #{command} --help lists the options)"
    end
  end
end

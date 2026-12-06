# frozen_string_literal: true

require "optparse"

module RoverSlam
  module CLI
    # bin/rover status and bin/rover teach: manage firmware/ruby/slam-standalone
    # over Wi-Fi, without the SLAM of bin/rover drive: its state, forgetting its
    # route, restarting it.
    #
    #   bin/rover status ROVER_ADDRESS [--port 5600]
    #   bin/rover teach ROVER_ADDRESS [--port 5600]
    #
    #   status  the mode, whether a route is stored, whether it is shuttling
    #   teach   forget the route and restart: back to teaching, for
    #           bin/rover drive (whose g restarts the rover into standalone
    #           once the rover has stored the new route)
    #
    # The rover answers in either mode; standalone, only if it found the Wi-Fi
    # network when it started.
    module Control
      COMMANDS = %w[status teach].freeze

      def self.run(command, argv)
        port = Protocol::DEFAULT_PORT
        usage = "usage: bin/rover #{command} ROVER_ADDRESS [--port N]"
        OptionParser.new do |o|
          o.banner = usage
          o.on("--port N", Integer) { |v| port = v }
        end.parse!(argv)
        address = argv.shift or abort(usage)

        ctl = RoverControl.new(address, port: port)
        case command
        when "status"
          o = ctl.state
          puts describe(o)
          exit(o ? 0 : 1)
        when "teach"
          abort "the rover did not answer (is it on the network?)" unless ctl.forget!
          puts "the route is forgotten"
        end
        puts "restarting..."
        o = ctl.reboot!
        abort "the rover did not come back (it may still be joining the network)" if o.nil?
        puts "back: #{describe(o)}"
      end

      def self.describe(o)
        return "no answer" if o.nil?

        f = o.flags
        mode = f & Protocol::FLAG_STANDALONE != 0 ? "standalone" : "teaching"
        route = f & Protocol::FLAG_ROUTE != 0 ? "a route is stored" : "no route stored"
        run = if f & Protocol::FLAG_STANDALONE == 0 then ""
              elsif f & Protocol::FLAG_RUNNING != 0 then ", shuttling"
              else ", waiting for BOOT"
              end
        format("%s, %s%s (odometry %.2f, %.2f m)", mode, route, run, o.x, o.y)
      end
    end
  end
end

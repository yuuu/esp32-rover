# frozen_string_literal: true

require "optparse"
require "socket"

module RoverSlam
  module CLI
    # bin/rover fake: stands in for the rover running firmware/c/slam-bridge.
    # Listens on UDP, drives a simulated rover in a simulated room at the
    # velocities it is sent, and streams odometry and X2 bytes back in real
    # time. Point bin/rover drive at it to try the whole loop without the
    # hardware.
    #
    # It also keeps a route as firmware/ruby/slam-standalone does in teaching
    # (P stores it, F forgets it, both shown in the ODOM flags), and on B
    # "restarts": goes quiet for a few seconds and prints how far the rover
    # really is from where it started.
    #
    #   bin/rover fake [--port 5600] [--seed 1]
    module Fake
      def self.run(argv)
        $stdout.sync = true
        opts = { port: Protocol::DEFAULT_PORT, seed: 1 }
        OptionParser.new do |o|
          o.banner = "usage: bin/rover fake [options]"
          o.on("--port N", Integer) { |v| opts[:port] = v }
          o.on("--seed N", Integer) { |v| opts[:seed] = v }
        end.parse!(argv)

        sock = UDPSocket.new
        sock.bind("0.0.0.0", opts[:port])
        rover = SimRover.new(World.sample_room, seed: opts[:seed])
        host = nil
        start_truth = rover.truth.dup
        route_flag = 0
        quiet_until = 0.0
        dt = 0.01
        next_t = Process.clock_gettime(Process::CLOCK_MONOTONIC)
        last_log = next_t
        puts "fake rover listening on UDP #{opts[:port]}"

        loop do
          loop do
            data, addr = sock.recvfrom_nonblock(64, exception: false)
            break if data == :wait_readable

            now = Process.clock_gettime(Process::CLOCK_MONOTONIC)
            next if now < quiet_until # restarting

            case data.getbyte(1)
            when Protocol::ROUTE
              puts "route stored: #{Protocol.decode(data).to_h.slice(:x, :y, :theta)}" if route_flag.zero?
              route_flag = Protocol::FLAG_ROUTE
            when Protocol::FORGET
              route_flag = 0
            when Protocol::REBOOT
              t = rover.truth
              puts format("restart asked: %.3f m from the start, heading off by %.1f deg; quiet for 3 s",
                          t.distance(start_truth), Pose.wrap(t.theta - start_truth.theta) * 180 / Math::PI)
              quiet_until = now + 3.0
              rover.command(0.0, 0.0)
              host = nil
              next
            end
            pkt = Protocol.decode(data)
            next if pkt.nil?

            from = [addr[3], addr[1]]
            puts "streaming to #{from.join(":")}" if host != from
            host = from
            rover.command(pkt.v, pkt.w) if pkt.is_a?(Protocol::Command)
          end
          if host
            rover.step(dt).each do |packet|
              packet = packet.b.dup
              packet.setbyte(28, packet.getbyte(28) | route_flag) if packet.getbyte(1) == Protocol::ODOM
              sock.send(packet, 0, *host)
            end
          end
          rover.step(dt) unless host
          now = Process.clock_gettime(Process::CLOCK_MONOTONIC)
          if now - last_log > 5
            last_log = now
            puts format("t=%.0fs truth %s odom %s%s", rover.time, rover.truth, rover.odom,
                        rover.stopped? ? " (stopped)" : "")
          end
          next_t += dt
          sleep(next_t - now) if next_t > now
        end
      end
    end
  end
end

#!/usr/bin/env ruby
# frozen_string_literal: true

# Manages firmware/ruby-slam-standalone over Wi-Fi, without the SLAM of
# bin/slam_bridge: its state, forgetting its route, restarting it.
#
#   bin/rover_ctl ROVER_ADDRESS [status|teach] [--port 5600]
#
#   status  the mode, whether a route is stored, whether it is shuttling
#   teach   forget the route and restart: back to teaching, for
#           bin/slam_bridge (whose R restarts the rover into standalone
#           once p has stored a new route)
#
# The rover answers in either mode; standalone, only if it found the Wi-Fi
# network when it started.
require "optparse"
require_relative "../lib/rover_slam"
include RoverSlam

port = Protocol::DEFAULT_PORT
OptionParser.new do |o|
  o.banner = "usage: bin/rover_ctl ROVER_ADDRESS [status|teach] [--port N]"
  o.on("--port N", Integer) { |v| port = v }
end.parse!
address = ARGV.shift or abort("usage: bin/rover_ctl ROVER_ADDRESS [status|teach]")
command = ARGV.shift || "status"
abort "unknown command #{command}" unless %w[status teach].include?(command)

def describe(o)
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

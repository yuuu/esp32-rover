# frozen_string_literal: true

# The page against the simulated rover, in real time: serves web.rb's page
# and API on localhost, with Brain and Controller wired as main.rb wires
# them and host/slam's SimRover in its sample room in place of the rover.
# Open http://localhost:8080/ and drive it.
#
# The route the page stores is printed, not kept: the simulated rover boots
# once (--route gives it one at boot).
#
#   ruby firmware/ruby/slam-standalone/sim/web.rb [--port 8080] [--route X,Y]
require "optparse"
require_relative "../../../../host/slam/lib/rover_slam"
require_relative "../brain"
require_relative "../sense"
require_relative "../controller"
require_relative "../web"

opts = { port: 8080, route: nil }
OptionParser.new do |o|
  o.on("--port N", Integer) { |v| opts[:port] = v }
  o.on("--route X,Y", Array, "start with this route stored (shuttles after START_DELAY_S)") do |v|
    opts[:route] = [v[0].to_f, v[1].to_f, 0.0]
  end
end.parse!

dt = 0.01 # main.rb's CONTROL_PERIOD_MS
puts "Open http://localhost:#{opts[:port]}/ (Ctrl-C ends)"

world = RoverSlam::World.sample_room
rover = RoverSlam::SimRover.new(world)
brain = Brain.new
controller = Controller.new(opts[:route])
controller.autostart(START_DELAY_S) unless opts[:route].nil?
web = Web.new(opts[:port], controller, "")
odom = [0.0, 0.0, 0.0]
bytes = "".b
started = Process.clock_gettime(Process::CLOCK_MONOTONIC)
next_wake = started
k = 0
next_map = 0
puts opts[:route].nil? ? "Booted with no route" : "Booted with the route to (#{opts[:route][0]}, #{opts[:route][1]})"
loop do
  next_wake += dt
  wait = next_wake - Process.clock_gettime(Process::CLOCK_MONOTONIC)
  sleep wait if wait.positive?

  rover.step(dt).each do |pkt|
    case (p = RoverSlam::Protocol.decode(pkt))
    when RoverSlam::Protocol::Odom then odom = [p.x, p.y, p.theta]
    when RoverSlam::Protocol::Lidar then bytes << p.bytes
    end
  end
  t_ms = rover.t_ms
  t = t_ms / 1000.0
  web.poll(t)
  if (k % (SENSE_PERIOD_MS / 10)).zero?
    msg = Sense::Message.new(Sense.encode(t_ms, *odom, controller.mode, controller.has_goal?,
                                          controller.sx, controller.sy, controller.stheta,
                                          controller.gx, controller.gy, controller.gtheta, bytes))
    bytes = "".b
    brain.sense(msg.t_ms, msg.x, msg.y, msg.theta, msg.mode, msg.has_goal?,
                IntSlam::FPose.new(msg.sx, msg.sy, msg.stheta),
                IntSlam::FPose.new(msg.gx, msg.gy, msg.gtheta), msg.bytes)
    controller.report(brain.report, t, 0.0, 0.0, t_ms) if brain.command_due?(t_ms)
    if t_ms >= next_map
      controller.map = brain.map_json
      next_map = t_ms + MAP_PERIOD_MS
    end
  end
  k += 1
  controller.tick(t)
  puts "Route stored: #{controller.route.map { |v| v.round(3) }}" if controller.take_save
  puts "Route forgotten" if controller.take_forget
  if controller.commanded?(t)
    rover.command(*controller.wheels(t))
  else
    rover.command(0.0, 0.0)
  end
  puts format("%6.1f s  truth %s  %s", t, rover.truth, brain.status) if (t_ms % 5000).zero?
end

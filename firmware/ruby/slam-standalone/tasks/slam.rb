# The slam VM of the standalone mode, on core 1 (main.rb starts it): takes
# the odometry and the X2's bytes main.rb sends on :sense, runs Brain (SLAM,
# planner, navigator) on them, and answers on :command with the velocity
# command every COMMAND_PERIOD_MS. Prints Brain's status every few seconds.
require "task"
require_relative "../standalone_config"
require_relative "../route"
require_relative "../sense"
require_relative "../brain"

STATUS_PERIOD_MS = 3000

sense_q = Task::Queue.new(:sense, 16)
command_q = Task::Queue.new(:command, 4)
r = Route.load
goal = r.nil? ? IntSlam::FPose.new(0.0, 0.0, 0.0) : IntSlam::FPose.new(r[0], r[1], r[2])
brain = Brain.new(goal)
puts "slam: ready on core #{Task.core}, shuttling between the start and #{goal}"
next_status = 0
loop do
  m = Sense::Message.new(sense_q.pop)
  brain.sense(m.t_ms, m.x, m.y, m.theta, (m.flags & Sense::RUN) != 0, m.bytes)
  command_q.push(Sense.command(brain.v, brain.w), timeout: 0) if brain.command_due?(m.t_ms)
  if m.t_ms >= next_status
    next_status = m.t_ms + STATUS_PERIOD_MS
    puts "slam: #{brain.status}"
  end
end

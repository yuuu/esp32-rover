# The slam VM, on core 1 (main.rb starts it): takes the odometry, the mode,
# the start, the goal and the X2's bytes main.rb sends on :sense, runs Brain (SLAM,
# planner, navigator) on them, and answers on :command with the velocity
# command and the pose every COMMAND_PERIOD_MS, and on :map with the map for
# the page every MAP_PERIOD_MS. Prints Brain's status every few seconds.
require "task"
require_relative "../standalone_config"
require_relative "../sense"
require_relative "../brain"

STATUS_PERIOD_MS = 3000

sense_q = Task::Queue.new(:sense, 16)
command_q = Task::Queue.new(:command, 4)
map_q = Task::Queue.new(:map, 1)
brain = Brain.new
puts "slam: ready on core #{Task.core}"
next_status = 0
next_map = 0
loop do
  m = Sense::Message.new(sense_q.pop)
  brain.sense(m.t_ms, m.x, m.y, m.theta, m.mode, m.has_goal?, IntSlam::FPose.new(m.sx, m.sy, m.stheta),
              IntSlam::FPose.new(m.gx, m.gy, m.gtheta), m.bytes)
  command_q.push(brain.report, timeout: 0) if brain.command_due?(m.t_ms)
  if m.t_ms >= next_map
    next_map = m.t_ms + MAP_PERIOD_MS
    map_q.push(brain.map_json, timeout: 0) # dropped while main has not taken the last one
  end
  if m.t_ms >= next_status
    next_status = m.t_ms + STATUS_PERIOD_MS
    puts "slam: #{brain.status}"
  end
end

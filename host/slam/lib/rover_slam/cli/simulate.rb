# frozen_string_literal: true

require "fileutils"
require "optparse"

module RoverSlam
  module CLI
    # bin/rover simulate: runs the whole pipeline offline. A simulated rover
    # wanders a room, its packets go through the same decoding, X2 parsing and
    # SLAM as the real rover's, and the result is compared with the ground
    # truth.
    #
    #   bin/rover simulate [--seconds 120] [--seed 1] [--out out]
    #   bin/rover simulate --goal X,Y [--legs 4] [--obstacle]
    #
    # Writes <out>/map.png (green: truth, red: odometry, blue: SLAM, orange: the
    # room's walls) and prints how far odometry and SLAM ended up from the truth.
    #
    # With --goal it shuttles between the start point and (X, Y) with Navigator
    # instead of wandering, for --legs legs, and prints how close the rover
    # really got to each end and how close it came to the walls. --obstacle
    # drops a box on the way back once the first leg is done. Try --goal
    # 2.3,1.5: the box in the middle of the room is in the straight line.
    module Simulate
      def self.run(argv)
        opts = { seconds: 120.0, seed: 1, out: CLI::OUT, goal: nil, legs: 4, obstacle: false }
        OptionParser.new do |o|
          o.banner = "usage: bin/rover simulate [options]"
          o.on("--seconds S", Float) { |v| opts[:seconds] = v }
          o.on("--goal X,Y", Array) { |v| opts[:goal] = v.map(&:to_f) }
          o.on("--legs N", Integer) { |v| opts[:legs] = v }
          o.on("--obstacle", "drop a box on the way back") { opts[:obstacle] = true }
          o.on("--seed N", Integer) { |v| opts[:seed] = v }
          o.on("--out DIR") { |v| opts[:out] = v }
        end.parse!(argv)

        world = World.sample_room
        rover = SimRover.new(world, seed: opts[:seed])
        session = Session.new
        wander = Wander.new
        nav = nil
        if opts[:goal]
          nav = Navigator.new
          nav.goal = Pose.new(*opts[:goal], 0.0)
        end
        arrivals = [] # [leg, t, error to the target]
        min_clearance = Float::INFINITY
        dropped = nil
        truth_log = [] # [t_ms, Pose]
        truth = []
        errors_odom = []
        errors_slam = []
        dt = 0.01
        cmd = [0.0, 0.0]
        started = Process.clock_gettime(Process::CLOCK_MONOTONIC)
        simulated = 0.0

        (opts[:seconds] / dt).round.times do |k|
          if (k % 10).zero? # commands at 10 Hz, as the bridge sends them
            pts = session.last_scan ? session.slam.robot_points(session.last_scan) : []
            if nav.nil?
              cmd = k * dt < 1.0 || pts.empty? ? [0.0, 0.0] : wander.command(pts)
            elsif k * dt >= 1.0 && session.last_step
              unless nav.active? || nav.legs.positive?
                nav.start = session.slam.trajectory.first
                nav.go!
              end
              legs = nav.legs
              target = nav.target
              cmd = nav.update(session.current_pose, pts, session.slam.map, k * dt)
              if nav.legs > legs
                arrivals << [nav.legs, k * dt, rover.truth.distance(target)]
                puts format("t=%5.1fs  leg %d done: %.3f m from the target (SLAM says %.3f)", k * dt, nav.legs,
                            arrivals.last[2], session.current_pose.distance(target))
                break if nav.legs >= opts[:legs]
              end
              if opts[:obstacle] && dropped.nil? && nav.legs == 1 && nav.state == :driving && nav.path
                x, y = nav.path[nav.path.size / 2]
                dropped = [x, y]
                world.segments.push([x - 0.15, y - 0.15, x + 0.15, y - 0.15], [x + 0.15, y - 0.15, x + 0.15, y + 0.15],
                                    [x + 0.15, y + 0.15, x - 0.15, y + 0.15], [x - 0.15, y + 0.15, x - 0.15, y - 0.15])
                puts format("t=%5.1fs  dropped a 30 cm box at (%.2f, %.2f)", k * dt, x, y)
              end
            end
            rover.command(*cmd)
          end
          min_clearance = [min_clearance, world.distance(rover.truth.x, rover.truth.y) - Config::ROBOT_RADIUS_M].min
          rover.step(dt).each do |packet|
            session.receive(packet).each do |step|
              t = session.last_scan_t_ms
              _, at = truth_log.min_by { |tm, _| (tm - t).abs }
              truth << at
              errors_odom << at.distance(step.odom)
              errors_slam << at.distance(step.pose)
            end
          end
          simulated = (k + 1) * dt
          truth_log << [rover.t_ms, rover.truth.dup]
          truth_log.shift while truth_log.size > 100
          if (k % 1000).zero? && k.positive?
            s = session.last_step
            puts format("t=%5.1fs  scans %4d  slam %s  odom err %.3f m  slam err %.3f m%s%s", k * dt,
                        session.slam.scans, s.pose, errors_odom.last, errors_slam.last,
                        s.matched ? "" : "  (unmatched)", nav ? "  #{nav.status}" : "")
          end
        end

        slam = session.slam
        elapsed = Process.clock_gettime(Process::CLOCK_MONOTONIC) - started
        mean = ->(a) { a.sum / a.size }
        puts
        puts format("%d scans in %.0f s simulated (%.1f s of CPU, %.0f ms a scan); %d unmatched; %d X2 checksum errors",
                    slam.scans, simulated, elapsed, elapsed * 1000 / slam.scans, slam.rejected, session.parser.errors)
        puts format("odometry: mean error %.3f m, final %.3f m", mean.call(errors_odom), errors_odom.last)
        puts format("SLAM:     mean error %.3f m, final %.3f m", mean.call(errors_slam), errors_slam.last)
        heading = ->(a, b) { (Pose.wrap(a.theta - b.theta) * 180 / Math::PI).abs }
        puts format("final heading error: odometry %.1f deg, SLAM %.1f deg",
                    heading.call(truth.last, slam.odom_trajectory.last), heading.call(truth.last, slam.trajectory.last))

        if nav
          puts format("navigation: %d of %d legs; arrived within %s m of the target; closest to a wall %.3f m%s",
                      nav.legs, opts[:legs], arrivals.map { |a| format("%.3f", a[2]) }.join(", "), min_clearance,
                      min_clearance.negative? ? "  COLLISION" : "")
        end

        FileUtils.mkdir_p(opts[:out])
        path = File.join(opts[:out], "map.png")
        MapImage.render(slam.map, walls: world.segments,
                                  trajectories: { [40, 170, 40] => truth, [220, 40, 40] => slam.odom_trajectory,
                                                  [40, 80, 230] => slam.trajectory },
                                  paths: nav&.path ? { [160, 40, 200] => nav.path } : {},
                                  marks: nav ? { [40, 170, 40] => [[nav.start.x, nav.start.y]],
                                                 [240, 140, 0] => [[nav.goal.x, nav.goal.y]] } : {}).save(path)
        puts "wrote #{path}"
      end
    end
  end
end

# frozen_string_literal: true

require "fileutils"
require "io/console"
require "optparse"
require "socket"

module RoverSlam
  module CLI
    # bin/rover drive: talks to the rover (firmware/c/slam-bridge,
    # firmware/ruby/slam-bridge, firmware/ruby/slam-standalone in teaching, or
    # bin/rover fake): sends velocity commands at 10 Hz, runs SLAM on what
    # comes back, and writes the map to <out>/map.png every few seconds.
    #
    #   bin/rover drive ROVER_ADDRESS [--port 5600] [--auto] [--goal X,Y] [--seconds S] [--out out]
    #
    # Keys: w/s forward/back, a/d turn, space stop, q quit. --auto wanders by
    # itself instead (for the fake rover, or a clear floor). Without a
    # terminal on stdin no keys are read. The rover stops by itself half a
    # second after the last command, so quitting stops it.
    #
    # Going back and forth between two points: where SLAM starts is the start
    # point (h marks the current position as the start instead). Drive to the
    # other end and press g to mark it as the goal, then n: the rover plans a
    # path around what the map shows, shuttles between the two, and stops and
    # plans again when something gets in the way. Space or w/a/s/d take over.
    # --goal X,Y (metres in the map) sets the goal and starts at once.
    #
    # With firmware/ruby/slam-standalone, g does the rest too: it sends the
    # route (the goal as seen from the start) until the rover has stored it,
    # drives the rover back to the start, turns it the way it faced there, and
    # restarts it into standalone, where it starts shuttling 10 s after boot
    # (bin/rover drive quits then). w/a/s/d or space cancel the way back. X
    # forgets the stored route; bin/rover teach forgets and restarts into
    # teaching, without SLAM. (With the slam-bridge firmware the rover stores
    # nothing: g only marks the goal, for n.)
    module Drive
      SPEED = 0.15
      TURN = 1.2

      def self.run(argv)
        opts = { port: Protocol::DEFAULT_PORT, auto: false, goal: nil, seconds: nil, out: CLI::OUT }
        usage = "usage: bin/rover drive ROVER_ADDRESS [options]"
        OptionParser.new do |o|
          o.banner = usage
          o.on("--port N", Integer) { |v| opts[:port] = v }
          o.on("--auto", "wander by itself") { opts[:auto] = true }
          o.on("--goal X,Y", Array, "shuttle between the start and (X, Y)") { |v| opts[:goal] = v.map(&:to_f) }
          o.on("--seconds S", Float, "quit after S seconds") { |v| opts[:seconds] = v }
          o.on("--out DIR") { |v| opts[:out] = v }
        end.parse!(argv)
        address = argv.shift or abort(usage)

        sock = UDPSocket.new
        sock.connect(address, opts[:port])
        session = Session.new
        wander = Wander.new
        nav = Navigator.new
        nav.goal = Pose.new(*opts[:goal], 0.0) if opts[:goal]
        go_at_once = !opts[:goal].nil?
        cmd = [0.0, 0.0]
        seq = 0
        FileUtils.mkdir_p(opts[:out])
        map_path = File.join(opts[:out], "map.png")
        started = Process.clock_gettime(Process::CLOCK_MONOTONIC)
        next_cmd = started
        next_save = started + 5
        next_status = started + 1
        interactive = !opts[:auto] && $stdin.tty?
        route_start = nil  # the start of the route g sent
        restarting = false # after g: going back to route_start, then restarting the rover
        reboot_at = nil    # when the restart was last asked; nil until then
        reboot_sent = false
        route_packet = nil # g: the route being sent, until the rover confirms it
        route_until = route_next = nil
        last_rx = started  # when the last packet came from the rover

        save_map = lambda do
          slam = session.slam
          marks = {}
          marks[[40, 170, 40]] = [[nav.start.x, nav.start.y]] if nav.start
          marks[[240, 140, 0]] = [[nav.goal.x, nav.goal.y]] if nav.goal
          MapImage.render(slam.map, trajectories: { [220, 40, 40] => slam.odom_trajectory,
                                                    [40, 80, 230] => slam.trajectory },
                                    paths: nav.path ? { [160, 40, 200] => nav.path } : {}, marks: marks).save(map_path)
        end

        key = lambda do
          return nil unless interactive

          $stdin.read_nonblock(1, exception: false).then { |c| c.is_a?(String) ? c : nil }
        end

        run = lambda do
          keys = "keys: w/s/a/d, space stops, h marks the start, g the goal (stored on the rover, which then " \
                 "returns and runs it), n shuttles, X forgets the route, q quits"
          puts "talking to #{address}:#{opts[:port]}; #{opts[:auto] ? "wandering" : keys}\r"
          loop do
            now = Process.clock_gettime(Process::CLOCK_MONOTONIC)
            break if opts[:seconds] && now - started > opts[:seconds]

            # the first SLAM pose is the start point unless h marked another
            nav.start ||= session.slam.trajectory.first
            if go_at_once && nav.ready?
              nav.go!
              go_at_once = false
            end

            k = key.call
            if %w[w s a d].include?(k) || k == " "
              nav.stop!
              if (restarting || route_packet) && !reboot_sent
                restarting = false
                reboot_at = nil
                route_packet = nil
                print "going back and restarting cancelled\r\n"
              end
            end
            case k
            when "w" then cmd = [SPEED, 0.0]
            when "s" then cmd = [-SPEED, 0.0]
            when "a" then cmd = [0.0, TURN]
            when "d" then cmd = [0.0, -TURN]
            when " " then cmd = [0.0, 0.0]
            when "g", "h"
              pose = session.current_pose
              if pose.nil?
                print "no position yet\r\n"
              else
                k == "g" ? nav.goal = pose : nav.start = pose
                print "#{k == "g" ? "goal" : "start"} marked at #{pose}\r\n"
                o = session.odom
                if k == "g" && o && o.flags & Protocol::FLAG_STANDALONE != 0
                  print "the rover is running standalone: bin/rover teach first, to teach it a new route\r\n"
                elsif k == "g" && nav.ready?
                  r = nav.start.relative(nav.goal)
                  route_packet = [r.x, r.y, r.theta]
                  route_until = now + 5.0
                  route_next = now
                  route_start = nav.start
                  cmd = [0.0, 0.0]
                  nav.stop!
                  print "sending the route to the rover: goal at #{r} from the start\r\n"
                end
              end
            when "n"
              if nav.ready?
                cmd = [0.0, 0.0]
                nav.go!
              else
                print "mark the goal first (g)\r\n"
              end
            when "X"
              sock.send(Protocol.forget(seq: seq += 1), 0)
              print "asked the rover to forget its route\r\n"
            when "q", "\u0003" then break
            end

            if now >= next_cmd
              next_cmd += 0.1
              pts = session.last_scan ? session.slam.robot_points(session.last_scan) : []
              if nav.active?
                cmd = nav.update(session.current_pose, pts, session.slam.map, now)
              elsif opts[:auto]
                cmd = pts.empty? ? [0.0, 0.0] : wander.command(pts)
              end
              sock.send(Protocol.command(*cmd, seq: seq += 1, t_ms: ((now - started) * 1000).round), 0)
            end

            while IO.select([sock], nil, nil, 0)
              data = sock.recv_nonblock(2048, exception: false)
              break unless data.is_a?(String)

              session.receive(data)
              last_rx = now
            end

            # g: send the route until the rover's flags show it stored it, then go
            # back to the start
            if route_packet
              if session.odom && session.odom.flags & Protocol::FLAG_ROUTE != 0 && now > route_next - 0.4
                print "the rover stored the route [ROUTE STORED]; going back to the start #{route_start}, " \
                      "then restarting it (w/a/s/d or space cancel)\r\n"
                route_packet = nil
                restarting = true
                nav.home!(route_start)
              elsif now >= route_until
                print "the rover did not store the route (not the slam-standalone firmware, or lost): " \
                      "g again to retry, n to shuttle from here\r\n"
                route_packet = nil
              elsif now >= route_next
                sock.send(Protocol.route(*route_packet, seq: seq += 1), 0)
                route_next = now + 0.5
              end
            end

            # back at the start: ask every second until the rover goes quiet: it has
            # restarted
            if restarting
              reboot_at ||= now - 1.0 if nav.home?
              if reboot_at
                if reboot_sent && now - last_rx > 1.0
                  print "the rover is restarting (standalone with a route: it shuttles 10 s after boot)\r\n"
                  break
                end
                if now - reboot_at >= 1.0
                  sock.send(Protocol.reboot(seq: seq += 1), 0)
                  reboot_at = now
                  reboot_sent = true
                end
              end
            end

            if now >= next_status
              next_status += 1
              s = session.last_step
              o = session.odom
              status = if s
                         format("scans %d  pose %s  match %.2f%s  X2 %.1f Hz  cmd %.2f %.2f", session.slam.scans,
                                s.pose, s.score, s.matched ? "" : " (odometry)", session.last_scan.frequency, *cmd)
                       elsif o
                         format("odometry only (no X2 data yet)  odom (%.3f, %.3f)  cmd %.2f %.2f", o.x, o.y, *cmd)
                       else
                         "waiting for the rover..."
                       end
              flags = o && o.flags & Protocol::FLAG_ESTOP != 0 ? "  [E-STOP]" : ""
              flags += "  [ROUTE STORED]" if o && o.flags & Protocol::FLAG_ROUTE != 0
              print "#{status}#{flags}  #{nav.status}\r\n"
            end
            if now >= next_save && session.slam.scans.positive?
              next_save += 5
              save_map.call
            end
            sleep 0.005
          end
        end

        if interactive
          $stdin.raw { run.call }
        else
          run.call
        end
        sock.send(Protocol.command(0.0, 0.0, seq: seq + 1), 0)
        if session.slam.scans.positive?
          save_map.call
          puts "wrote #{map_path} (#{session.slam.scans} scans)"
        end
      end
    end
  end
end

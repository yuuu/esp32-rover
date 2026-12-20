# frozen_string_literal: true

require "json"
require "optparse"
require_relative "params"
require_relative "bench"
require_relative "run"

module DriveTuning
  # bin/tune: tests on the rover running firmware/ruby/drive-tuning, over Wi-Fi.
  #
  #   bin/tune [--host ADDRESS] COMMAND [args] [options]
  #
  # Commands (each run writes its 10 ms ticks to out/<time>-<command>.csv):
  #   ping                  is it there: the stream's rates and SLAM
  #   params                the rover's parameters
  #   set NAME=VALUE ...    change them (f_turn=X sets all four wheels' f_turn_*), and keep them in
  #                         out/params.json: every later command sends them first, a reboot or not
  #   reset                 back to the defaults (forgets out/params.json)
  #   duty LEFT RIGHT       hold the duties for --seconds
  #   ramp                  duty up to --max and down at --rate, forward then backward, both wheels
  #                         (--spin: opposite ways); per wheel the duty that starts it, the one it
  #                         stops at, and the line speed = full_speed * (duty - friction)
  #   step V W              drive at (V, W) for --seconds: each wheel's speed, duty and settling
  #   turn DEG              turn on the spot (counterclockwise +) by the encoders at --rate, then
  #                         say how far the encoders and SLAM say it went
  #   straight M            the same driving M metres (back if negative) at --speed: how far, and
  #                         how the heading wandered by SLAM
  #   turngo DEG            turn DEG on the spot and drive off at once for 1 s: how far it goes on turning
  #
  # The address: --host, else $ROVER_HOST, else the last one that answered (out/host), else a
  # broadcast on the network.
  module CLI
    OUT = Run::OUT
    SAVED = File.join(OUT, "params.json")
    HOST_FILE = File.join(OUT, "host")

    module_function

    def run(argv)
      opts = { host: ENV["ROVER_HOST"], seconds: 2.0, max: 0.6, rate: 0.15, spin: false, turn_rate: 0.8, speed: 0.15 }
      parser = OptionParser.new do |o|
        o.banner = "usage: bin/tune [--host ADDRESS] COMMAND [args] [options] (see lib/drive_tuning/cli.rb)"
        o.on("--host ADDRESS") { |v| opts[:host] = v }
        o.on("--seconds S", Float) { |v| opts[:seconds] = v }
        o.on("--max DUTY", Float, "ramp: the top") { |v| opts[:max] = v }
        o.on("--rate R", Float, "ramp: duty per second; turn: rad/s") { |v| opts[:rate] = v; opts[:turn_rate] = v }
        o.on("--spin", "ramp: the wheels opposite ways") { opts[:spin] = true }
        o.on("--speed V", Float, "straight, turngo: m/s") { |v| opts[:speed] = v }
      end
      # negative numbers are arguments, not options
      argv = parser.parse(argv.map { _1.match?(/\A-\d/) ? "neg:#{_1}" : _1 }).map { _1.delete_prefix("neg:") }
      command = argv.shift or abort(parser.banner)

      if command == "reset"
        File.delete(SAVED) if File.exist?(SAVED)
        bench = connect(opts)
        bench.set_params(Params::DEFAULTS.each_with_index.to_h { |v, k| [k, v] })
        return print_params(bench.params)
      end

      bench = connect(opts)
      case command
      when "ping" then ping(bench)
      when "params" then print_params(bench.params)
      when "set" then set(bench, argv)
      when "duty" then duty(bench, Float(argv[0]), Float(argv[1]), opts)
      when "ramp" then ramp(bench, opts)
      when "step" then step(bench, Float(argv[0]), Float(argv[1]), opts)
      when "turn" then turn(bench, Float(argv[0]), opts)
      when "straight" then straight(bench, Float(argv[0]), opts)
      when "turngo" then turngo(bench, Float(argv[0]), opts)
      else abort "no command #{command}"
      end
    end

    def connect(opts)
      address = opts[:host] || (File.read(HOST_FILE).strip if File.exist?(HOST_FILE))
      bench = address && Bench.new(address)
      unless bench&.connect
        warn "#{address} does not answer; asking the network" if address
        finder = Bench.new("255.255.255.255")
        abort "no rover answered (is it on the network, running drive-tuning?)" unless finder.connect && finder.peer
        puts "found the rover at #{finder.peer}"
        bench = Bench.new(finder.peer)
        abort "#{finder.peer} answered once, then not" unless bench.connect
      end
      FileUtils.mkdir_p(OUT)
      File.write(HOST_FILE, "#{bench.address}\n") unless bench.address == "255.255.255.255"
      saved = File.exist?(SAVED) ? JSON.parse(File.read(SAVED)) : {}
      bench.set_params(saved.to_h { |name, v| [Params.index(name), v] })
      bench
    end

    def print_params(values)
      Params::NAMES.each_with_index do |name, k|
        mark = (values[k] - Params::DEFAULTS[k]).abs > 1e-6 ? "  (default #{Params::DEFAULTS[k]})" : ""
        puts format("  %-16s %8.4f%s", name, values[k], mark)
      end
    end

    def set(bench, assignments)
      changes = Params.parse(assignments)
      saved = File.exist?(SAVED) ? JSON.parse(File.read(SAVED)) : {}
      changes.each { |k, v| saved[Params::NAMES[k]] = v }
      File.write(SAVED, JSON.pretty_generate(saved))
      bench.set_params(changes)
      print_params(bench.params)
    end

    def ping(bench)
      ticks = 0
      bench.pump(3.0) { ticks += 1 }
      puts format("%.0f ticks/s, %.0f X2 bytes/s, %d scans; SLAM pose %s",
                  ticks / 3.0, bench.lidar_bytes / 3.0, bench.session.slam.scans,
                  bench.slam_pose ? format("(%.3f, %.3f, %.1f deg)", bench.slam_pose.x, bench.slam_pose.y, deg(bench.slam_pose.theta)) : "none yet")
    end

    def duty(bench, left, right, opts)
      run = Run.new(bench, "duty")
      run.drive(opts[:seconds]) do |_t, _k|
        bench.duty(left, right)
        nil
      end
      run.settle(0.5)
      moving = run.ticks.select { |k| k.mode == Bench::DUTY }
      tail = moving.last(moving.size / 2)
      puts format("duty L %.2f R %.2f: speed L %.3f R %.3f m/s (the last half's mean)", left, right,
                  mean(tail.map { _1.speed[0] }), mean(tail.map { _1.speed[1] }))
      puts run.write
    end

    def ramp(bench, opts)
      run = Run.new(bench, opts[:spin] ? "ramp-spin" : "ramp")
      up = opts[:max] / opts[:rate]
      phases = []
      [1.0, -1.0].each do |sign|
        start = nil
        run.drive(2 * up + 0.1) do |t, k|
          start ||= k.t_ms
          d = t < up ? opts[:rate] * t : opts[:max] - opts[:rate] * (t - up)
          d = 0.0 if d.negative?
          bench.duty(sign * (opts[:spin] ? -d : d), sign * d)
          nil
        end
        phases << [sign, start]
        run.settle(0.8)
      end
      puts "#{run.write}\n"
      2.times do |i|
        name = i.zero? ? "left " : "right"
        [1.0, -1.0].each do |sign|
          s = sign * (opts[:spin] && i.zero? ? -1 : 1)
          ticks = run.ticks.select { |k| k.mode == Bench::DUTY && (k.duty[i] * s).positive? }
          next if ticks.empty?

          d = ticks.map { s * _1.duty[i] }
          v = ticks.map { s * _1.speed[i] }
          top = d.index(d.max)
          start = (0...top).find { |j| v[j..j + 4].all? { _1 > 0.01 } }
          stop = (top...d.size).find { |j| v[j..].all? { _1 < 0.01 } }
          moving = (0...d.size).select { |j| v[j] > 0.03 }
          a, b = fit(moving.map { d[_1] }, moving.map { v[_1] })
          puts format("  %s %-8s starts at %s, stops at %s; speed = %.3f * (duty - %.3f)  [%.3f m/s at %.2f]",
                      name, sign.positive? ? "forward" : "back",
                      start ? format("%.3f", d[start]) : "-", stop ? format("%.3f", d[stop]) : "-",
                      a || 0, a && a.nonzero? ? -b / a : 0, v[top], d[top])
        end
      end
    end

    def step(bench, v, w, opts)
      run = Run.new(bench, "step")
      before = pose_of(bench)
      run.drive(opts[:seconds]) do |_t, _k|
        bench.velocity(v, w)
        nil
      end
      driving = run.ticks.select { |k| k.mode == Bench::VELOCITY }
      run.settle(1.5)
      after = pose_of(bench)
      puts run.write
      tail = driving.last(driving.size / 2)
      2.times do |i|
        target = tail.last&.target&.at(i) || 0.0
        speeds = tail.map { _1.speed[i] }
        reach = driving.index { |k| target.nonzero? && k.speed[i] / target >= 0.9 }
        peak = driving.map { _1.speed[i] * (target.negative? ? -1 : 1) }.max || 0.0
        puts format("  %s target %.3f: speed %.3f +- %.3f, duty %.3f +- %.3f; 90%% at %s, peak %.3f",
                    i.zero? ? "left " : "right", target, mean(speeds), sd(speeds),
                    mean(tail.map { _1.duty[i] }), sd(tail.map { _1.duty[i] }),
                    reach ? format("%.2f s", run.t(driving[reach]) - run.t(driving[0])) : "never", peak)
      end
      report_motion(before, after)
    end

    def turn(bench, degrees, opts)
      run = Run.new(bench, "turn")
      before = pose_of(bench)
      goal = degrees * Math::PI / 180
      dir = goal.negative? ? -1 : 1
      ended = nil
      run.drive(30.0) do |_t, k|
        if (k.theta - before[:odom][2]) * dir >= goal.abs
          ended = k
          bench.stop
          :done
        else
          bench.velocity(0.0, dir * opts[:turn_rate])
          nil
        end
      end
      run.settle(1.5)
      after = pose_of(bench)
      puts run.write
      puts format("  went on %.1f deg after the stop", deg(after[:odom][2] - ended.theta)) if ended
      report_motion(before, after)
    end

    def straight(bench, metres, opts)
      run = Run.new(bench, "straight")
      before = pose_of(bench)
      dir = metres.negative? ? -1 : 1
      x0, y0, th0 = before[:odom]
      run.drive(30.0) do |_t, k|
        gone = (k.x - x0) * Math.cos(th0) + (k.y - y0) * Math.sin(th0)
        if gone * dir >= metres.abs
          bench.stop
          :done
        else
          bench.velocity(dir * opts[:speed], 0.0)
          nil
        end
      end
      run.settle(1.5)
      after = pose_of(bench)
      puts run.write
      report_motion(before, after)
      slam = run.ticks.filter_map(&:slam)
      if before[:slam] && slam.size > 1
        rel = slam.map { deg(wrap(_1.theta - before[:slam].theta)) }
        puts format("  heading by SLAM while driving: %.1f to %.1f deg", rel.min, rel.max)
      end
      odom = run.ticks.map { deg(_1.theta - th0) }
      puts format("  heading by the encoders: %.1f to %.1f deg", odom.min, odom.max)
    end

    def turngo(bench, degrees, opts)
      run = Run.new(bench, "turngo")
      before = pose_of(bench)
      goal = degrees * Math::PI / 180
      dir = goal.negative? ? -1 : 1
      off = nil
      run.drive(30.0) do |t, k|
        off ||= [t, k.theta] if (k.theta - before[:odom][2]) * dir >= goal.abs
        if off.nil?
          bench.velocity(0.0, dir * opts[:turn_rate])
        elsif t - off[0] < 1.0
          bench.velocity(opts[:speed], 0.0)
        else
          :done
        end
      end
      run.settle(1.5)
      after = pose_of(bench)
      puts run.write
      puts format("  turned %.1f deg more by the encoders after driving off", deg(after[:odom][2] - off[1])) if off
      report_motion(before, after)
    end

    # ---- helpers

    def pose_of(bench)
      bench.pump(0.3)
      k = bench.last
      { odom: [k.x, k.y, k.theta], slam: bench.slam_pose }
    end

    def report_motion(before, after)
      ox, oy, oth = before[:odom]
      dx = after[:odom][0] - ox
      dy = after[:odom][1] - oy
      fwd = dx * Math.cos(oth) + dy * Math.sin(oth)
      puts format("  encoders: %.3f m ahead, %.3f m left, turned %.1f deg", fwd,
                  -dx * Math.sin(oth) + dy * Math.cos(oth), deg(after[:odom][2] - oth))
      b = before[:slam]
      a = after[:slam]
      return puts("  SLAM: no pose (no X2 bytes, or not yet a map)") if a.nil? || b.nil?

      sx = a.x - b.x
      sy = a.y - b.y
      sfwd = sx * Math.cos(b.theta) + sy * Math.sin(b.theta)
      turned = deg((after[:odom][2] - oth) + wrap(a.theta - b.theta - (after[:odom][2] - oth)))
      puts format("  SLAM:     %.3f m ahead, %.3f m left, turned %.1f deg", sfwd,
                  -sx * Math.sin(b.theta) + sy * Math.cos(b.theta), turned)
    end

    def fit(xs, ys)
      return [nil, nil] if xs.size < 5

      mx = mean(xs)
      my = mean(ys)
      sxx = xs.sum { (_1 - mx)**2 }
      return [nil, nil] if sxx.zero?

      a = xs.zip(ys).sum { |x, y| (x - mx) * (y - my) } / sxx
      [a, my - a * mx]
    end

    def mean(a) = a.empty? ? 0.0 : a.sum / a.size
    def sd(a) = a.size < 2 ? 0.0 : Math.sqrt(a.sum { (_1 - mean(a))**2 } / (a.size - 1))
    def deg(r) = r * 180 / Math::PI
    def wrap(a) = Math.atan2(Math.sin(a), Math.cos(a))
  end
end

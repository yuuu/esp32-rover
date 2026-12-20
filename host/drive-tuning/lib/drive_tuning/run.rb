# frozen_string_literal: true

require "fileutils"

module DriveTuning
  # One test: commands the rover every 20 ms from a block, keeps every 10 ms tick the rover sends
  # back, and writes them to out/<time>-<name>.csv.
  class Run
    COMMAND_PERIOD = 0.02
    OUT = File.expand_path("../../out", __dir__)

    attr_reader :ticks, :name

    def initialize(bench, name)
      @bench = bench
      @name = name
      @ticks = []
      @t0 = nil
    end

    # Seconds since the run started, by the rover's clock
    def t(tick) = (tick.t_ms - @t0) / 1000.0

    # Yields (seconds, the last tick) every 20 ms until the block answers :done; the block sends
    # the command itself (bench.velocity, bench.duty or bench.stop). At most limit seconds.
    def drive(limit)
      start = now
      @t0 ||= @bench.last&.t_ms || 0
      loop do
        elapsed = now - start
        tick = @bench.last
        break if elapsed > limit
        break if tick && yield(elapsed, tick) == :done

        @bench.pump(COMMAND_PERIOD) { |tk| record(tk) }
      end
    end

    # Brakes and keeps recording for seconds (SLAM catches up meanwhile)
    def settle(seconds)
      @t0 ||= @bench.last&.t_ms || 0
      start = now
      while now - start < seconds
        @bench.stop
        @bench.pump(COMMAND_PERIOD) { |tk| record(tk) }
      end
    end

    def write
      FileUtils.mkdir_p(OUT)
      path = File.join(OUT, "#{Time.now.strftime('%Y%m%d-%H%M%S')}-#{@name}.csv")
      File.open(path, "w") do |f|
        f.puts "t,mode,target_l,target_r,speed_l,speed_r,duty_l,duty_r,x,y,theta,count_l,count_r,slam_x,slam_y,slam_theta"
        @ticks.each do |k|
          s = k.slam
          f.puts [format("%.3f", t(k)), k.mode, *k.target.map { format("%.4f", _1) }, *k.speed.map { format("%.4f", _1) },
                  *k.duty.map { format("%.3f", _1) }, format("%.4f", k.x), format("%.4f", k.y), format("%.4f", k.theta),
                  *k.count, s ? format("%.4f", s.x) : "", s ? format("%.4f", s.y) : "", s ? format("%.4f", s.theta) : ""].join(",")
        end
      end
      path
    end

    private

    def now = Process.clock_gettime(Process::CLOCK_MONOTONIC)

    def record(tick)
      @ticks << tick
      warn "  the rover is on emergency stop (BOOT): press it again" if tick.estop && @ticks.size % 100 == 1
    end
  end
end

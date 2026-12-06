# frozen_string_literal: true

require_relative "slam_setup"
require_relative "scan_matcher"
require_relative "byte_matcher"
require_relative "scan_codec"

# The benchmarks that need nothing of espinel's, so CRuby runs them too
# (sim/host_bench.rb) for numbers to compare against.
module Bench
  def self.now
    Process.clock_gettime(Process::CLOCK_MONOTONIC)
  end

  # Where each loop's result goes, so the C compiler cannot drop the loop
  @sink = 0.0

  def self.sink(v)
    @sink += v
  end

  # Milliseconds per run of the block, over reps runs
  def self.ms(reps = 1)
    t = now
    reps.times { yield }
    (now - t) * 1000.0 / reps
  end

  def self.f(v, digits = 2)
    format("%.#{digits}f", v)
  end

  # 1. Float (double, in software on the ESP32-S3) against Integer
  def self.arith(n = 200_000)
    puts "== arithmetic, ns per iteration (#{n} iterations, loop included)"
    empty = ms do
      i = 0
      i += 1 while i < n
    end
    int = ms do
      s = 0
      i = 0
      while i < n
        s = (s * 3 + i) & 0xffff
        i += 1
      end
      sink(s)
    end
    flt = ms do
      s = 0.0
      i = 0
      while i < n
        s = s * 0.999 + 1.5
        i += 1
      end
      sink(s)
    end
    div = ms do
      s = 0.0
      i = 0
      while i < n
        s += 1.0 / (i + 1)
        i += 1
      end
      sink(s)
    end
    cos = ms do
      s = 0.0
      i = 0
      while i < n
        s += Math.cos(i * 0.001)
        i += 1
      end
      sink(s)
    end
    arr_f = Array.new(1000, 0.5)
    arr_b = "\x80".b * 1000
    get_f = ms do
      s = 0.0
      i = 0
      while i < n
        s += arr_f[i % 1000]
        i += 1
      end
      sink(s)
    end
    get_b = ms do
      s = 0
      i = 0
      while i < n
        s += arr_b.getbyte(i % 1000)
        i += 1
      end
      sink(s)
    end
    [["empty loop", empty], ["int  s = (s*3+i) & 0xffff", int], ["float s = s*0.999 + 1.5", flt],
     ["float s += 1.0/(i+1)", div], ["Math.cos", cos], ["s += float_array[k]", get_f],
     ["s += string.getbyte(k)", get_b]].each do |name, t|
      puts "  #{name.ljust(28)} #{f(t * 1e6 / n, 1).rjust(8)} ns"
    end
    puts "  (checksum #{f(@sink, 1)})"
  end

  # 3. A scan through a String and back
  def self.codec
    puts "== scan codec (pack / unpack \"s<*\")"
    points = SlamSetup.scan
    str = ""
    enc = ms(10) { str = ScanCodec.encode(SlamSetup::GUESS, points) }
    back = nil
    dec = ms(10) { back = ScanCodec.decode(str) }
    worst = 0.0
    points.each_with_index do |(x, y), i|
      bx, by = back[1][i]
      d = [(x - bx).abs, (y - by).abs].max
      worst = d if d > worst
    end
    puts "  #{points.size} points -> #{str.bytesize} bytes; encode #{f(enc)} ms, decode #{f(dec)} ms; " \
         "worst error #{f(worst * 1000)} mm"
  end

  # 4. The host's scan matcher as it is, and with the byte field
  def self.matching(reps = 3)
    puts "== scan matching (map #{SlamSetup::MAP_M} m at 3 cm, #{Room::RAYS} rays)"
    map = nil
    t_map = ms { map = SlamSetup.build_map }
    points = nil
    t_scan = ms { points = SlamSetup.scan }
    puts "  build map (#{Room::MAPPING_POSES.size} scans inserted) #{f(t_map)} ms, " \
         "one insert #{f(t_map / Room::MAPPING_POSES.size)} ms; make a scan #{f(t_scan)} ms (#{points.size} points)"
    guess = SlamSetup.guess_pose
    float_m = RoverSlam::ScanMatcher.new
    byte_m = nil
    t_bytes = ms { byte_m = RoverSlam::ByteMatcher.new(map) }
    puts "  byte field from the map #{f(t_bytes)} ms (#{byte_m.bytes.bytesize} bytes)"
    pts = points.first(180)
    t_score = ms(20) { float_m.score(map, pts, guess) }
    puts "  one score (180 points, interpolated) #{f(t_score)} ms"
    [["float (host's ScanMatcher)", float_m], ["byte coarse + float refine", byte_m]].each do |name, m|
      result = nil
      t = ms(reps) { result = m.match(map, points, guess) }
      e_mm, e_deg = SlamSetup.error(result[0])
      puts "  #{name.ljust(28)} #{f(t, 1).rjust(8)} ms  error #{f(e_mm, 1)} mm, #{f(e_deg)} deg, score #{f(result[1], 3)}"
    end
    [map, byte_m]
  end

  # 4b. The same with Integers in every per-point step (int_slam.rb), on a
  # full-size map
  def self.int_matching(reps = 3)
    puts "== scan matching in Integers (int_slam.rb, map 16 m at 3 cm in bytes)"
    map = nil
    t_map = ms { map = SlamSetup.build_int_map }
    puts "  build map (#{Room::MAPPING_POSES.size} scans inserted) #{f(t_map)} ms, " \
         "one insert #{f(t_map / Room::MAPPING_POSES.size)} ms (#{map.size} x #{map.size} cells)"
    matcher = IntSlam::Matcher.new
    guess = IntSlam::Pose.new(0, 0, 0.0)
    scan = SlamSetup.int_scan(map, SlamSetup.scan, guess)
    matcher.thin(scan.xs, scan.ys)
    t_score = ms(20) { matcher.score(map, guess) }
    puts "  one score (180 points, interpolated) #{f(t_score, 3)} ms"
    result = nil
    t = ms(reps) { result = matcher.match(map, scan) }
    e_mm, e_deg = SlamSetup.int_error(map, result)
    puts "  match                        #{f(t, 1).rjust(8)} ms  error #{f(e_mm, 1)} mm, #{f(e_deg)} deg, score #{f(matcher.last_score, 3)}"
    t_ins = ms(reps) { map.insert(result, scan.xs, scan.ys) }
    puts "  insert (#{scan.xs.size} points)          #{f(t_ins, 1).rjust(8)} ms"
    str = ScanCodec.encode(SlamSetup::GUESS, SlamSetup.scan)
    t_dec = ms(reps) { ScanCodec.decode_scan(str, map) }
    puts "  decode the queue's String    #{f(t_dec, 1).rjust(8)} ms"
    str = ScanCodec.encode(SlamSetup::GUESS, SlamSetup.scan)
    t_step = ms(reps) { result = SlamSetup.int_step(map, matcher, str) }
    e_mm, e_deg = SlamSetup.int_error(map, result)
    puts "  whole step (decode, match, insert) #{f(t_step, 1).rjust(8)} ms  error #{f(e_mm, 1)} mm, #{f(e_deg)} deg " \
         "(the X2 turns every 120 ms)"
    [map, matcher]
  end

  # 4c. Where the time goes: the same score on a map in internal RAM (3 m:
  # 10 KB, under malloc's 16 KB internal limit) and in PSRAM (16 m), and
  # random reads of a String of each size
  def self.int_profile
    puts "== where the time goes"
    matcher = IntSlam::Matcher.new
    [3.0, 16.0].each do |size_m|
      map = SlamSetup.build_int_map(size_m)
      guess = IntSlam::Pose.new(0, 0, 0.0)
      scan = SlamSetup.int_scan(map, SlamSetup.scan, guess)
      matcher.thin(scan.xs, scan.ys)
      t = ms(20) { matcher.score(map, guess) }
      puts "  one score on a #{size_m} m map (#{map.size * map.size} bytes) #{f(t, 3)} ms"
    end
    [[1_000, 0x80], [10_000, 0x80], [300_000, 0x80], [10_000, 0], [300_000, 0]].each do |n, fill|
      str = fill.chr.b * n
      str.setbyte(n / 2, 7)
      reps = 100_000
      t = ms do
        sum = 0
        k = 1
        i = 0
        while i < reps
          k = (k * 75 + 74) % 65_537
          sum += str.getbyte((k * 7) % n)
          i += 1
        end
        sink(sum)
      end
      puts "  random getbyte in a #{n}-byte String of #{fill}s #{f(t * 1e6 / reps, 1).rjust(8)} ns (LCG included)"
    end
  end
end

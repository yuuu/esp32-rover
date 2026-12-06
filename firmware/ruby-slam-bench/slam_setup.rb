# frozen_string_literal: true

require_relative "pose"
require_relative "grid_map"
require_relative "room"
require_relative "int_slam"
require_relative "scan_codec"

# What the benchmarks share: the map of the room and the scan to match.
module SlamSetup
  MAP_M = 3.0 # small enough for internal RAM; the matching cost does not depend on it
  # Where the scan to match is taken, and the guess (odometry's) it starts from
  TRUTH = [0.05, -0.03, 3.0 * Math::PI / 180].freeze
  GUESS = [0.0, 0.0, 0.0].freeze

  def self.build_map
    map = RoverSlam::GridMap.new(resolution: 0.03, size_m: MAP_M)
    Room::MAPPING_POSES.each_with_index do |(x, y, th), i|
      map.insert([x, y], Room.to_world(Room.scan(x, y, th, i + 1), x, y, th))
    end
    map
  end

  def self.scan
    Room.scan(TRUTH[0], TRUTH[1], TRUTH[2], 99)
  end

  def self.guess_pose
    RoverSlam::Pose.new(GUESS[0], GUESS[1], GUESS[2])
  end

  # A Room scan (robot frame, m) in map's units, as flat Integer arrays
  def self.int_scan(map, points, guess)
    xs = points.map { |x, _| map.to_u((x * 1000).round) }
    ys = points.map { |_, y| map.to_u((y * 1000).round) }
    IntSlam::Scan.new(xs, ys, guess)
  end

  # The map of the room in IntSlam's Integers, at host/ruby-slam's full size
  # (16 m at 3 cm), which as bytes fits
  def self.build_int_map(size_m = 16.0)
    map = IntSlam::Map.new(res_mm: 30, size_m: size_m)
    Room::MAPPING_POSES.each_with_index do |(x, y, th), i|
      pose = IntSlam::Pose.new(map.to_u((x * 1000).round), map.to_u((y * 1000).round), th)
      scan = int_scan(map, Room.scan(x, y, th, i + 1), pose)
      map.insert(pose, scan.xs, scan.ys)
    end
    map
  end

  # One SLAM step as the rover would run it: a scan as it comes over the
  # queue, matched from its guess, then inserted at the pose found.
  # Answers the pose (matcher.last_score its score).
  def self.int_step(map, matcher, str)
    scan = ScanCodec.decode_scan(str, map)
    pose = matcher.match(map, scan)
    map.insert(pose, scan.xs, scan.ys)
    pose
  end

  # How far an IntSlam pose is from the truth: [mm, degrees]
  def self.int_error(map, pose)
    k = map.res_mm / 256.0 / 1000
    [Math.hypot(pose.x * k - TRUTH[0], pose.y * k - TRUTH[1]) * 1000, (pose.theta - TRUTH[2]).abs * 180 / Math::PI]
  end

  # How far a result is from the truth: [mm, degrees]
  def self.error(pose)
    [Math.hypot(pose.x - TRUTH[0], pose.y - TRUTH[1]) * 1000, (pose.theta - TRUTH[2]).abs * 180 / Math::PI]
  end
end

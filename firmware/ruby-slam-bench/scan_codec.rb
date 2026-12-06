# frozen_string_literal: true

require_relative "int_slam"

# A scan as one binary String, for Task::Queue (which carries Strings only):
# the guess pose in mm and centidegrees, then each point's x, y in mm, all
# little-endian int16.
module ScanCodec
  def self.encode(guess, points)
    vals = [(guess[0] * 1000).round, (guess[1] * 1000).round, (guess[2] * 18_000 / Math::PI).round]
    points.each do |x, y|
      vals << (x * 1000).round
      vals << (y * 1000).round
    end
    vals.pack("s<*")
  end

  # The scan as IntSlam wants it, in map's units (U) and flat Integer
  # arrays, without an Array of pairs or a Float per point on the way
  #: (String, IntSlam::Map) -> IntSlam::Scan
  def self.decode_scan(str, map)
    vals = str.unpack("s<*")
    n = (vals.size - 3) / 2
    xs = Array.new(n, 0)
    ys = Array.new(n, 0)
    k = 0
    while k < n
      xs[k] = map.to_u(vals[3 + 2 * k].to_i)
      ys[k] = map.to_u(vals[4 + 2 * k].to_i)
      k += 1
    end
    guess = IntSlam::Pose.new(map.to_u(vals[0].to_i), map.to_u(vals[1].to_i), vals[2].to_i * Math::PI / 18_000)
    IntSlam::Scan.new(xs, ys, guess)
  end

  # Answers [guess, points]
  def self.decode(str)
    vals = str.unpack("s<*")
    guess = [vals[0] / 1000.0, vals[1] / 1000.0, vals[2] * Math::PI / 18_000]
    points = []
    k = 3
    while k + 1 < vals.size
      points << [vals[k] / 1000.0, vals[k + 1] / 1000.0]
      k += 2
    end
    [guess, points]
  end
end

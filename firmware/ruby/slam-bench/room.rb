# frozen_string_literal: true

# A small walled room to scan, the same on every run and in every VM: the
# benchmarks build their map from it and match scans taken in it.
module Room
  # Walls as [x0, y0, x1, y1] [m]: a 2.6 x 2.2 m room with a box in it
  SEGMENTS = [
    [-1.0, -1.0, 1.6, -1.0], [1.6, -1.0, 1.6, 1.2], [1.6, 1.2, -1.0, 1.2], [-1.0, 1.2, -1.0, -1.0],
    [0.6, 0.3, 0.9, 0.3], [0.9, 0.3, 0.9, 0.6], [0.9, 0.6, 0.6, 0.6], [0.6, 0.6, 0.6, 0.3]
  ].freeze
  RAYS = 500     # about what the X2 gives in one turn
  NOISE_M = 0.01 # the most a range is off by

  # The hits of one turn from pose [x, y, theta], as [x, y] in the robot
  # frame. seed picks the noise (a small LCG, so CRuby and Spinel agree and
  # the Integers stay 32-bit).
  def self.scan(x, y, theta, seed = 1)
    n = seed
    points = []
    RAYS.times do |k|
      a = theta + 2 * Math::PI * k / RAYS
      d = range(x, y, Math.cos(a), Math.sin(a))
      next if d.nil?

      n = (n * 75 + 74) % 65_537
      d += NOISE_M * (2.0 * n / 65_537 - 1.0)
      b = a - theta
      points << [d * Math.cos(b), d * Math.sin(b)]
    end
    points
  end

  # The nearest wall along a ray from (x, y) in direction (c, s), or nil
  def self.range(x, y, c, s)
    best = nil
    SEGMENTS.each do |x0, y0, x1, y1|
      ex = x1 - x0
      ey = y1 - y0
      den = c * ey - s * ex
      next if den.abs < 1e-9

      t = ((x0 - x) * ey - (y0 - y) * ex) / den  # along the ray
      u = ((x0 - x) * s - (y0 - y) * c) / den    # along the wall
      next if t <= 0.0 || u < 0.0 || u > 1.0

      best = t if best.nil? || t < best
    end
    best
  end

  # The robot-frame points turned into world points from pose [x, y, theta]
  def self.to_world(points, x, y, theta)
    c = Math.cos(theta)
    s = Math.sin(theta)
    points.map { |px, py| [x + c * px - s * py, y + s * px + c * py] }
  end

  # Where the map is built from: the start and a few steps around it
  MAPPING_POSES = [[0.0, 0.0, 0.0], [0.3, 0.0, 0.2], [0.0, 0.4, -0.3], [-0.3, -0.3, 0.5]].freeze
end

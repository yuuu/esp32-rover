# frozen_string_literal: true

# host/ruby-slam's GridMap and ScanMatcher with Integers wherever it counts:
# the ESP32-S3 computes a double in software (a Float add is about 150
# cycles, an Integer one a few), so every per-point step here is Integer.
#
# Lengths are in units of 1/256 of a cell (U), so a cell index is u >> 8 and
# the fraction within it u & 255. A rotation is cos and sin scaled by 2**14,
# worked out once per candidate pose (the only Float left in the loops).
# Points come in mm; a 6 m range is 51200 U, which times 2**14 stays under
# 2**31 (espinel's Integers are 32-bit). A scan is two flat Arrays, xs and
# ys, never an Array of pairs, which Spinel cannot type.
#
# The #: comments are inline RBS, which Spinel reads to keep every value
# here a plain C integer: without them the arrays of points and the poses
# widen to boxed values and a score takes ten times as long. CRuby ignores
# them.
module IntSlam
  SUB = 256
  SHIFT = 8
  Q = 14 # cos / sin scale

  # A pose: x, y in U, theta in radians
  class Pose
    attr_reader :x, :y #: Integer
    attr_reader :theta #: Float

    #: (Integer, Integer, Float) -> void
    def initialize(x, y, theta)
      @x = x
      @y = y
      @theta = theta
    end
  end

  # One turn of the LiDAR in the robot frame, in U, and odometry's guess of
  # where it was taken
  class Scan
    attr_reader :xs, :ys #: Array[Integer]
    attr_reader :guess #: Pose

    #: (Array[Integer], Array[Integer], Pose) -> void
    def initialize(xs, ys, guess)
      @xs = xs
      @ys = ys
      @guess = guess
    end
  end

  #: (Float) -> Integer
  def self.qcos(a)
    (Math.cos(a) * (1 << Q)).round
  end

  #: (Float) -> Integer
  def self.qsin(a)
    (Math.sin(a) * (1 << Q)).round
  end

  # The occupancy grid: log-odds times 10 in bytes (offset by 128), and the
  # likelihood field in bytes (0 to 255)
  class Map
    HIT = 9
    MISS = -4
    LIMIT = 50
    OCCUPIED = 15
    SIGMA_M = 0.05

    attr_reader :size, :half, :res_mm #: Integer
    attr_reader :likelihood #: String

    #: (?res_mm: Integer, ?size_m: Float) -> void
    def initialize(res_mm: 30, size_m: 16.0)
      @res_mm = res_mm
      @size = (size_m * 1000 / res_mm).ceil
      @half = @size / 2
      n = @size * @size
      @log_odds = "\x80".b * n
      @likelihood = "\0".b * n
      @stamped = "\0".b * n
      res = res_mm / 1000.0
      r = (3 * SIGMA_M / res).ceil
      @kdx = [0]
      @kdy = [0]
      @kw = [0]
      @kdx.clear
      @kdy.clear
      @kw.clear
      (-r..r).each do |dy|
        (-r..r).each do |dx|
          next unless dx * dx + dy * dy <= r * r

          d2 = (dx * dx + dy * dy) * res * res
          @kdx << dx
          @kdy << dy
          @kw << (255 * Math.exp(-d2 / (2 * SIGMA_M * SIGMA_M))).round
        end
      end
    end

    # mm to U
    #: (Integer) -> Integer
    def to_u(mm)
      mm * SUB / @res_mm
    end

    # Insert a scan (robot frame, U) seen from pose
    #: (Pose, Array[Integer], Array[Integer]) -> void
    def insert(pose, xs, ys)
      c = IntSlam.qcos(pose.theta)
      s = IntSlam.qsin(pose.theta)
      oi = (pose.x >> SHIFT) + @half
      oj = (pose.y >> SHIFT) + @half
      n = xs.size
      k = 0
      while k < n
        x = xs[k]
        y = ys[k]
        hi = ((pose.x + ((c * x - s * y) >> Q)) >> SHIFT) + @half
        hj = ((pose.y + ((s * x + c * y) >> Q)) >> SHIFT) + @half
        trace(oi, oj, hi, hj)
        add(hi, hj, HIT)
        k += 1
      end
    end

    private

    #: (Integer, Integer, Integer) -> void
    def add(i, j, delta)
      return unless i >= 0 && j >= 0 && i < @size && j < @size

      k = j * @size + i
      v = @log_odds.getbyte(k) - 128 + delta
      v = LIMIT if v > LIMIT
      v = -LIMIT if v < -LIMIT
      @log_odds.setbyte(k, v + 128)
      stamp(i, j, k) if v > OCCUPIED && @stamped.getbyte(k).zero?
    end

    #: (Integer, Integer, Integer) -> void
    def stamp(i, j, k)
      @stamped.setbyte(k, 1)
      n = @kw.size
      m = 0
      while m < n
        x = i + @kdx[m]
        y = j + @kdy[m]
        if x >= 0 && y >= 0 && x < @size && y < @size
          kk = y * @size + x
          w = @kw[m]
          @likelihood.setbyte(kk, w) if w > @likelihood.getbyte(kk)
        end
        m += 1
      end
    end

    # Bresenham, marking every cell before the last as missed
    #: (Integer, Integer, Integer, Integer) -> void
    def trace(i0, j0, i1, j1)
      dx = (i1 - i0).abs
      dy = -(j1 - j0).abs
      sx = i0 < i1 ? 1 : -1
      sy = j0 < j1 ? 1 : -1
      err = dx + dy
      i = i0
      j = j0
      until i == i1 && j == j1
        add(i, j, MISS)
        e2 = 2 * err
        if e2 >= dy
          err += dy
          i += sx
        end
        if e2 <= dx
          err += dx
          j += sy
        end
      end
    end
  end

  # Correlative scan matching as host/ruby-slam's ScanMatcher: a brute-force
  # search over whole cells and angle steps, then a hill climb on the
  # interpolated likelihood
  class Matcher
    attr_reader :last_score #: Float

    #: (?window_m: Float, ?window_deg: Float, ?step_deg: Float, ?max_points: Integer) -> void
    def initialize(window_m: 0.15, window_deg: 8.0, step_deg: 1.0, max_points: 180)
      @window_m = window_m
      @window = window_deg * Math::PI / 180
      @step = step_deg * Math::PI / 180
      @max_points = max_points
      @last_score = 0.0
      @xs = [0]
      @ys = [0]
      @bases = [0]
    end

    # Answers the pose; last_score is its score, 0 to 1
    #: (Map, Scan) -> Pose
    def match(map, scan)
      thin(scan.xs, scan.ys)
      best = coarse(map, scan.guess)
      refine(map, best)
    end

    # The interpolated likelihood summed over the thinned points (0 to
    # 255 * 256 each)
    #: (Map, Pose) -> Integer
    def score(map, pose)
      c = IntSlam.qcos(pose.theta)
      s = IntSlam.qsin(pose.theta)
      lik = map.likelihood
      size = map.size
      half = map.half
      px = pose.x
      py = pose.y
      xs = @xs
      ys = @ys
      total = 0
      n = xs.size
      k = 0
      while k < n
        x = xs[k]
        y = ys[k]
        # less half a cell, so (i, j) is the cell centre below and left
        u = px + ((c * x - s * y) >> Q) - 128
        v = py + ((s * x + c * y) >> Q) - 128
        i = (u >> SHIFT) + half
        j = (v >> SHIFT) + half
        if i >= 0 && j >= 0 && i + 1 < size && j + 1 < size
          ax = u & 255
          ay = v & 255
          b = j * size + i
          top = lik.getbyte(b) * (256 - ax) + lik.getbyte(b + 1) * ax
          bottom = lik.getbyte(b + size) * (256 - ax) + lik.getbyte(b + size + 1) * ax
          # >> 8 keeps the sum of 180 points under 2**31
          total += (top * (256 - ay) + bottom * ay) >> 8
        end
        k += 1
      end
      total
    end

    # Keeps at most max_points of the scan, evenly spread, in @xs / @ys
    #: (Array[Integer], Array[Integer]) -> void
    def thin(xs, ys)
      @xs.clear
      @ys.clear
      n = xs.size
      m = n < @max_points ? n : @max_points
      k = 0
      while k < m
        i = k * n / m
        @xs << xs[i]
        @ys << ys[i]
        k += 1
      end
    end

    private

    #: (Integer, Integer) -> Float
    def normalize(total, n)
      total / (255.0 * 256 * n)
    end

    # Every rotation in the window, and every whole-cell shift for each. For
    # a rotation each point's byte index is found once; a shift adds the same
    # offset to all of them. Points that could leave the map are dropped.
    #: (Map, Pose) -> Pose
    def coarse(map, guess)
      n = (@window_m * 1000 / map.res_mm).ceil
      size = map.size
      half = map.half
      lik = map.likelihood
      xs = @xs
      ys = @ys
      bases = @bases
      count = xs.size
      best_score = -1
      best = guess
      steps = (@window / @step).round
      k = -steps
      while k <= steps
        th = guess.theta + k * @step
        c = IntSlam.qcos(th)
        s = IntSlam.qsin(th)
        bases.clear
        m = 0
        while m < count
          x = xs[m]
          y = ys[m]
          i = ((guess.x + ((c * x - s * y) >> Q)) >> SHIFT) + half
          j = ((guess.y + ((s * x + c * y) >> Q)) >> SHIFT) + half
          bases << j * size + i if i >= n && j >= n && i < size - n && j < size - n
          m += 1
        end
        nb = bases.size
        dj = -n
        while dj <= n
          di = -n
          while di <= n
            off = dj * size + di
            total = 0
            m = 0
            while m < nb
              total += lik.getbyte(bases[m] + off)
              m += 1
            end
            if total > best_score
              best_score = total
              best = Pose.new(guess.x + di * SUB, guess.y + dj * SUB, th)
            end
            di += 1
          end
          dj += 1
        end
        k += 1
      end
      best
    end

    # The six neighbours of a pose: +-x, +-y, +-theta
    DX = [1, -1, 0, 0, 0, 0].freeze
    DY = [0, 0, 1, -1, 0, 0].freeze
    DTH = [0.0, 0.0, 0.0, 0.0, 1.0, -1.0].freeze

    #: (Map, Pose) -> Pose
    def refine(map, pose)
      best = score(map, pose)
      dl = SUB / 2
      da = @step / 2
      6.times do
        improved = true
        while improved
          improved = false
          m = 0
          while m < 6
            cand = Pose.new(pose.x + DX[m] * dl, pose.y + DY[m] * dl, pose.theta + DTH[m] * da)
            sc = score(map, cand)
            if sc > best
              best = sc
              pose = cand
              improved = true
            end
            m += 1
          end
        end
        dl /= 2
        da /= 2
      end
      @last_score = normalize(best, @xs.size)
      pose
    end
  end
end

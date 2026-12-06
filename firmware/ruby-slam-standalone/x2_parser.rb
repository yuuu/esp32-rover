# frozen_string_literal: true

require_relative "int_slam"

# host/ruby-slam's YDLidarX2::Parser in Integers: turns the X2's byte stream
# into rotations of robot-frame points in IntSlam's units (U).
#
# Each packet is
#
#   PH (0xAA 0x55)  CT  LSN  FSA (2)  LSA (2)  CS (2)  LSN samples (2 each)
#
# little-endian. CT bit 0 marks the packet at the start of a rotation (its
# upper bits are the scan frequency in 0.1 Hz); FSA and LSA are the angles
# of the first and last sample (bits 15-1, in 1/64 degree); a sample is the
# distance in 1/4 mm (0: nothing measured). CS is the XOR of every other
# 16-bit word. The angles are clockwise seen from above.
#
# The triangulation correction and the cos and sin of each angle come from
# tables made once, so a sample costs no Float.
class X2Parser
  ANGLE_K = 21.8
  ANGLE_D = 155.3
  FULL = 360 * 64     # a turn in 1/64 degree
  TABLE_STEP = 4      # the cos / sin table every 4/64 = 1/16 degree
  MAX_TABLE_MM = 8000 # the correction table's reach (the X2 measures to 8 m)

  # One rotation: robot-frame points in U, and the scan frequency the start
  # packet gave in 0.1 Hz
  class Rotation
    attr_reader :xs, :ys #: Array[Integer]
    attr_reader :freq10 #: Integer

    #: (Array[Integer], Array[Integer], Integer) -> void
    def initialize(xs, ys, freq10)
      @xs = xs
      @ys = ys
      @freq10 = freq10
    end

    # How long the rotation took [ms]
    def period_ms
      @freq10 > 0 ? 10_000 / @freq10 : 140
    end
  end

  attr_reader :errors, :packets #: Integer

  # map: for its units; offset_deg: the robot angle (counterclockwise from
  # forward) of the X2's 0 degrees; samples outside min_mm..max_mm are dropped
  #: (IntSlam::Map, Float, Integer, Integer) -> void
  def initialize(map, offset_deg, min_mm, max_mm)
    @map = map
    @offset = (offset_deg * 64).round
    @min_mm = min_mm
    @max_mm = max_mm
    n = FULL / TABLE_STEP
    @cos = Array.new(n, 0)
    @sin = Array.new(n, 0)
    n.times do |k|
      a = k * TABLE_STEP * Math::PI / (180 * 64)
      @cos[k] = (Math.cos(a) * (1 << IntSlam::Q)).round
      @sin[k] = (Math.sin(a) * (1 << IntSlam::Q)).round
    end
    # the angle a sample at d mm is off by, in 1/64 degree
    @corr = Array.new(MAX_TABLE_MM + 1, 0)
    (1..MAX_TABLE_MM).each do |d|
      @corr[d] = (Math.atan(ANGLE_K * (ANGLE_D - d) / (ANGLE_D * d)) * 180 * 64 / Math::PI).round
    end
    @buf = "".b
    @xs = [0]
    @ys = [0]
    @xs.clear
    @ys.clear
    @freq10 = 0
    @started = false
    @errors = 0
    @packets = 0
    @done = [Rotation.new([0], [0], 0)]
    @done.clear
  end

  # Takes bytes as they come, in any pieces; answers the rotations they
  # completed
  #: (String) -> Array[Rotation]
  def feed(bytes)
    @buf << bytes
    @done = []
    buf = @buf
    len = buf.bytesize
    pos = 0
    while pos + 1 < len
      if buf.getbyte(pos) != 0xAA || buf.getbyte(pos + 1) != 0x55
        pos += 1
        next
      end
      break if pos + 10 > len

      lsn = buf.getbyte(pos + 3)
      size = 10 + lsn * 2
      break if pos + size > len

      if valid?(buf, pos, lsn)
        @packets += 1
        take(buf, pos, lsn)
        pos += size
      else
        @errors += 1
        pos += 2
      end
    end
    @buf = buf.byteslice(pos, len - pos)
    @done
  end

  private

  #: (String, Integer) -> Integer
  def word(buf, at)
    buf.getbyte(at) | (buf.getbyte(at + 1) << 8)
  end

  #: (String, Integer, Integer) -> bool
  def valid?(buf, pos, lsn)
    sum = word(buf, pos) ^ word(buf, pos + 2) ^ word(buf, pos + 4) ^ word(buf, pos + 6)
    k = 0
    while k < lsn
      sum ^= word(buf, pos + 10 + 2 * k)
      k += 1
    end
    sum == word(buf, pos + 8)
  end

  #: (String, Integer, Integer) -> void
  def take(buf, pos, lsn)
    ct = buf.getbyte(pos + 2)
    if ct & 1 == 1
      finish if @started
      @started = true
      @freq10 = ct >> 1
      return
    end
    return unless @started && lsn > 0

    first = word(buf, pos + 4) >> 1
    last = word(buf, pos + 6) >> 1
    span = last - first
    span += FULL if span < 0
    n = FULL / TABLE_STEP
    k = 0
    while k < lsn
      raw = word(buf, pos + 10 + 2 * k)
      dist = raw >> 2
      if dist >= @min_mm && dist <= @max_mm
        corr = dist <= MAX_TABLE_MM ? @corr[dist] : @corr[MAX_TABLE_MM]
        deg = first + (lsn > 1 ? span * k / (lsn - 1) : 0) + corr
        # the X2 turns clockwise: the robot angle is the offset less it
        a = (@offset - deg) % FULL
        t = (a / TABLE_STEP) % n
        @xs << @map.to_u((dist * @cos[t]) >> IntSlam::Q)
        @ys << @map.to_u((dist * @sin[t]) >> IntSlam::Q)
      end
      k += 1
    end
  end

  def finish
    @done << Rotation.new(@xs, @ys, @freq10) unless @xs.empty?
    @xs = []
    @ys = []
  end
end

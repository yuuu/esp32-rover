# frozen_string_literal: true

# What the two VMs say to each other over Task::Queue, which carries Strings.
#
# :sense, main -> slam, every SENSE_PERIOD_MS: the wheel odometry at t_ms
# and the X2's bytes since the last message, as they came.
#
#   x, y (0.1 mm), theta (1e-4 rad), t_ms: int32;  flags: uint8;  X2 bytes...
#
# (t_ms is signed: espinel's Integers are 32-bit, and ms since boot stay
# under 2**31 for 24 days.)
#
# :command, slam -> main: the velocity command, v [m/s] and w [rad/s] as two
# float32.
module Sense
  HEADER = "l<l<l<l<C"
  HEADER_SIZE = 17
  RUN = 0x01 # the rover is meant to be shuttling (BOOT started it)

  def self.encode(t_ms, x, y, theta, flags, bytes)
    [(x * 10_000).round, (y * 10_000).round, (theta * 10_000).round, t_ms, flags].pack(HEADER) + bytes
  end

  # A received message's parts
  class Message
    attr_reader :t_ms, :flags #: Integer
    attr_reader :x, :y, :theta #: Float
    attr_reader :bytes #: String

    #: (String) -> void
    def initialize(str)
      v = str.unpack(HEADER)
      @x = v[0].to_i / 10_000.0
      @y = v[1].to_i / 10_000.0
      @theta = v[2].to_i / 10_000.0
      @t_ms = v[3].to_i
      @flags = v[4].to_i
      @bytes = str.byteslice(HEADER_SIZE, str.bytesize - HEADER_SIZE)
    end
  end

  def self.command(v, w) = [v, w].pack("e2")

  # [v, w] from a command message
  def self.decode_command(str)
    str.unpack("e2")
  end
end

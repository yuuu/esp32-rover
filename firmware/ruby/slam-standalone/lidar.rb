require "uart"
require_relative "rover_config"
require_relative "standalone_config"

# The YDLIDAR X2's byte stream, unparsed: the host parses it, so the firmware does not depend on
# the LiDAR being there. The X2 only transmits, at 115200 baud 8N1.
class Lidar
  attr_reader :total

  def initialize
    @uart = UART.new(LIDAR_UART, baudrate: LIDAR_BAUDRATE, rxd_pin: PIN_LIDAR_RX)
    @buf = "".b
    @total = 0 # bytes since the last take_total
    puts "Reading the X2 on GPIO#{PIN_LIDAR_RX}"
  end

  # Keeps what has come, without waiting
  def poll
    n = @uart.bytes_available
    return if n == 0

    @buf = @buf + @uart.read(n)
    @total += n
  end

  def pending = @buf.bytesize

  # Up to LIDAR_CHUNK bytes of what has come, oldest first
  def take
    n = @buf.bytesize < LIDAR_CHUNK ? @buf.bytesize : LIDAR_CHUNK
    chunk = @buf.byteslice(0, n)
    @buf = @buf.byteslice(n, @buf.bytesize - n)
    chunk
  end

  # Everything that has come
  def take_all
    chunk = @buf
    @buf = "".b
    chunk
  end

  def take_total
    t = @total
    @total = 0
    t
  end
end

require "socket"

# The UDP link to the SLAM host, as firmware/ruby/packages/rover's Link (the
# packets of firmware/c/slam-bridge/main/protocol.h, with slam-standalone's
# P, Q, F and B on top; host/slam/lib/rover_slam/protocol.rb is the other
# side), on PicoRuby's UDPSocket: recvfrom_nonblock answers nil when nothing
# has come.
#
# It sends nothing until a host sends it a packet, then streams to the address
# the last one came from.
class Link
  MAGIC = 0x52 # 'R'
  CMD = 0x43   # 'C': host -> rover, v and w as two floats
  ODOM = 0x4f  # 'O': rover -> host, x, y, theta, v, w as floats and a flags byte
  LIDAR = 0x4c # 'L': rover -> host, the X2's bytes as they came
  ROUTE = 0x50 # 'P': host -> rover, the goal seen from the start: x, y, theta as three floats
  PING = 0x51   # 'Q': host -> rover, nothing: asks for the ODOM stream (the state in its flags)
  FORGET = 0x46 # 'F': host -> rover, forget the stored route (and stop)
  REBOOT = 0x42 # 'B': host -> rover, restart (to teaching with no route, standalone with one)
  HEADER = 8

  FLAG_STOPPED = 0x01 # stopped by the BOOT button or the command watchdog
  FLAG_ESTOP = 0x02   # stopped by the BOOT button
  FLAG_ROUTE = 0x04   # a route is stored (the host's 'P' was taken)
  FLAG_STANDALONE = 0x08 # running standalone, not teaching
  FLAG_RUNNING = 0x10    # standalone: shuttling (BOOT started it)

  attr_reader :host, :cmd_v, :cmd_w

  # cmd_timeout_ms: how long a command counts as fresh
  def initialize(port, cmd_timeout_ms)
    @sock = UDPSocket.new
    @sock.bind("0.0.0.0", port)
    @host = nil
    @host_port = 0
    @seq_odom = 0
    @seq_lidar = 0
    @cmd_v = 0.0
    @cmd_w = 0.0
    @cmd_at = -1
    @cmd_timeout = cmd_timeout_ms
    @route = nil
    @forget = false
    @reboot = false
  end

  # Whether the host asked, since the last call, to forget the route
  def take_forget
    f = @forget
    @forget = false
    f
  end

  # Whether the host asked, since the last call, to restart
  def take_reboot
    r = @reboot
    @reboot = false
    r
  end

  # The route the host sent since the last call, as [x, y, theta], or nil
  def take_route
    r = @route
    @route = nil
    r
  end

  # Takes every packet that has come. t_ms: now, for the command's age
  def poll(t_ms)
    while (got = @sock.recvfrom_nonblock(64))
      data = got[0]
      addr = got[1]
      next if data.bytesize < HEADER || data.getbyte(0) != MAGIC

      if @host != addr[3] || @host_port != addr[1]
        @host = addr[3]
        @host_port = addr[1]
        puts "Streaming to #{@host}:#{@host_port}"
      end
      type = data.getbyte(1)
      if type == ROUTE && data.bytesize >= HEADER + 12
        @route = data.byteslice(HEADER, 12).unpack("eee")
      elsif type == FORGET
        @forget = true
      elsif type == REBOOT
        @reboot = true
      elsif type == CMD && data.bytesize >= HEADER + 8
        vw = data.byteslice(HEADER, 8).unpack("ee")
        @cmd_v = vw[0]
        @cmd_w = vw[1]
        @cmd_at = t_ms
      end
    end
  end

  # Whether a command came within cmd_timeout_ms
  def fresh?(t_ms)
    @cmd_at >= 0 && t_ms - @cmd_at < @cmd_timeout
  end

  def send_odom(t_ms, odom, v, w, flags)
    return if @host.nil?

    @seq_odom = (@seq_odom + 1) & 0xffff
    send_packet([MAGIC, ODOM, @seq_odom, t_ms, odom.x, odom.y, odom.theta, v, w, flags]
                .pack("CCvVeeeeeC"))
  end

  def send_lidar(t_ms, bytes)
    return if @host.nil?

    @seq_lidar = (@seq_lidar + 1) & 0xffff
    send_packet([MAGIC, LIDAR, @seq_lidar, t_ms].pack("CCvV") + bytes)
  end

  private

  # A full send buffer drops the packet; the next one carries newer data anyway
  def send_packet(packet)
    @sock.send(packet, 0, @host, @host_port)
  rescue StandardError
    nil
  end
end

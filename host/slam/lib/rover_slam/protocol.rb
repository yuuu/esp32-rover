# frozen_string_literal: true

module RoverSlam
  # UDP packets between the rover and the host. The other side is
  # firmware/c/slam-bridge/main/protocol.h: keep the two the same. The
  # packets and flags marked slam-standalone are only in
  # firmware/ruby/packages/rover/link.rb, for firmware/ruby/slam-standalone;
  # the bridges ignore them.
  # Little-endian, packed: a header of magic 'R', type, seq (u16) and t_ms
  # (u32), then the payload.
  module Protocol
    MAGIC = 0x52
    CMD = "C".ord   # host -> rover: v, w (float32)
    ODOM = "O".ord  # rover -> host: x, y, theta, v, w (float32), flags (u8)
    LIDAR = "L".ord # rover -> host: raw YDLIDAR X2 bytes
    ROUTE = "P".ord # host -> rover: the goal seen from the start, x, y, theta (float32),
                    # for firmware/ruby/slam-standalone to store and run without the host
    # host -> rover, no payload, for slam-standalone (bin/rover status/teach):
    PING = "Q".ord   # asks for the ODOM stream, whose flags tell the rover's state
    FORGET = "F".ord # forget the stored route
    REBOOT = "B".ord # restart: to teaching with no route, standalone with one
    HEADER = "CCvV"
    HEADER_SIZE = 8
    DEFAULT_PORT = 5600

    FLAG_STOPPED = 0x01
    FLAG_ESTOP = 0x02
    FLAG_ROUTE = 0x04      # slam-standalone: a route is stored
    FLAG_STANDALONE = 0x08 # slam-standalone: running standalone, not teaching
    FLAG_RUNNING = 0x10    # slam-standalone: shuttling

    Odom = Struct.new(:t_ms, :x, :y, :theta, :v, :w, :flags, keyword_init: true)
    Lidar = Struct.new(:t_ms, :bytes, keyword_init: true)
    Command = Struct.new(:t_ms, :v, :w, keyword_init: true)
    Route = Struct.new(:t_ms, :x, :y, :theta, keyword_init: true)

    module_function

    def header(type, seq, t_ms) = [MAGIC, type, seq & 0xffff, t_ms & 0xffffffff].pack(HEADER)

    def command(v, w, seq: 0, t_ms: 0) = header(CMD, seq, t_ms) + [v, w].pack("e2")

    # The goal as seen from the start (Pose#relative), for the rover to keep
    def route(x, y, theta, seq: 0, t_ms: 0) = header(ROUTE, seq, t_ms) + [x, y, theta].pack("e3")

    def ping(seq: 0) = header(PING, seq, 0)
    def forget(seq: 0) = header(FORGET, seq, 0)
    def reboot(seq: 0) = header(REBOOT, seq, 0)

    def odom(odom, seq: 0)
      header(ODOM, seq, odom.t_ms) + [odom.x, odom.y, odom.theta, odom.v, odom.w].pack("e5") + [odom.flags].pack("C")
    end

    def lidar(bytes, t_ms:, seq: 0) = header(LIDAR, seq, t_ms) + bytes.b

    # A packet as an Odom, Lidar, Command or Route, or nil for anything else.
    def decode(data)
      data = data.b
      return nil if data.bytesize < HEADER_SIZE

      magic, type, _seq, t_ms = data.unpack(HEADER)
      return nil if magic != MAGIC

      body = data.byteslice(HEADER_SIZE..)
      case type
      when ODOM
        return nil if body.bytesize < 21

        x, y, theta, v, w = body.unpack("e5")
        Odom.new(t_ms: t_ms, x: x, y: y, theta: theta, v: v, w: w, flags: body.getbyte(20))
      when LIDAR
        Lidar.new(t_ms: t_ms, bytes: body)
      when CMD
        return nil if body.bytesize < 8

        v, w = body.unpack("e2")
        Command.new(t_ms: t_ms, v: v, w: w)
      when ROUTE
        return nil if body.bytesize < 12

        x, y, theta = body.unpack("e3")
        Route.new(t_ms: t_ms, x: x, y: y, theta: theta)
      end
    end
  end
end

# frozen_string_literal: true

require "socket"
require_relative "../../../slam/lib/rover_slam"

module DriveTuning
  # The UDP link to firmware/ruby/drive-tuning, and SLAM on the X2's bytes it streams, so a
  # test can say where the rover really went. main.rb there has the packets.
  class Bench
    PORT = 5601
    MAGIC = 0x52
    STOP_MODE = 0
    VELOCITY = 1
    DUTY = 2

    # One 10 ms tick of the rover: target, speed, duty and count are [left, right]
    Tick = Struct.new(:t_ms, :mode, :estop, :target, :speed, :duty, :x, :y, :theta, :count, :slam)

    attr_reader :params, :session, :address

    def initialize(address, port: PORT)
      @address = address
      @sock = UDPSocket.new
      @sock.setsockopt(Socket::SOL_SOCKET, Socket::SO_BROADCAST, true)
      @sock.connect(address, port) unless address == "255.255.255.255"
      @port = port
      @seq = 0
      @params = nil
      @session = RoverSlam::Session.new
      @last = nil
      @lidar_bytes = 0
    end

    attr_reader :lidar_bytes, :peer

    # Asks for the stream and the parameters; true once both came
    def connect(timeout: 3.0)
      deadline = now + timeout
      @params = nil
      while now < deadline
        send_packet("Q".ord, "")
        pump(0.2)
        return true if @params && @last
      end
      false
    end

    def set_params(changes)
      return if changes.empty?

      body = changes.map { |k, v| [k, v].pack("Ce") }.join
      @params = nil
      5.times do
        send_packet("K".ord, body)
        pump(0.2)
        return if @params
      end
      raise "the rover did not answer the parameters"
    end

    def velocity(v, w) = send_packet("C".ord, [v, w].pack("e2"))
    def duty(left, right) = send_packet("D".ord, [left, right].pack("e2"))
    def stop = send_packet("S".ord, "")

    # The last tick that came
    def last = @last

    # Takes what comes for up to seconds; yields each tick
    def pump(seconds)
      deadline = now + seconds
      loop do
        left = deadline - now
        break if left <= 0

        next unless IO.select([@sock], nil, nil, left)

        while (data = recv)
          tick = receive(data)
          yield tick if tick && block_given?
        end
      end
    end

    # Where SLAM says the rover is now (the last scan's pose moved on by the odometry), or nil
    def slam_pose = @session.current_pose

    private

    def now = Process.clock_gettime(Process::CLOCK_MONOTONIC)

    def recv
      data, from = @sock.recvfrom_nonblock(4096)
      @peer = from[3]
      data
    rescue IO::WaitReadable
      nil
    end

    def send_packet(type, body)
      @seq = (@seq + 1) & 0xffff
      packet = [MAGIC, type, @seq, 0].pack("CCvV") + body
      if @address == "255.255.255.255"
        @sock.send(packet, 0, @address, @port)
      else
        @sock.send(packet, 0)
      end
    end

    def receive(data)
      data = data.b
      return nil if data.bytesize < 8 || data.getbyte(0) != MAGIC

      type = data.getbyte(1)
      t_ms = data.byteslice(4, 4).unpack1("V")
      case type
      when "T".ord
        f = data.byteslice(10, 36).unpack("e9")
        c = data.byteslice(46, 8).unpack("l<2")
        odom = RoverSlam::Protocol::Odom.new(t_ms: t_ms, x: f[6], y: f[7], theta: f[8], v: 0.0, w: 0.0, flags: 0)
        @session.receive(RoverSlam::Protocol.odom(odom))
        @last = Tick.new(t_ms, data.getbyte(8), data.getbyte(9) & 1 == 1, f[0, 2], f[2, 2], f[4, 2],
                         f[6], f[7], f[8], c, @session.current_pose)
      when "k".ord
        @params = data.byteslice(8..).unpack("e*")
        nil
      when "L".ord
        @lidar_bytes += data.bytesize - 8
        @session.receive(data)
        nil
      end
    end
  end
end

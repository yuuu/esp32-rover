# frozen_string_literal: true

require_relative "sim_world"
require_relative "../../../../host/ruby-slam/lib/rover_slam"

# espinel's UART, as the YDLIDAR X2 on it: host/ruby-slam's SimRover, kept at SimWorld's true
# pose, scans its sample room and its X2 bytes come out here as time passes
class UART
  NONE = 0

  def initialize(_unit, baudrate: 9600, rxd_pin: nil)
    @rover = RoverSlam::SimRover.new(RoverSlam::World.sample_room)
    @buf = "".b
  end

  def bytes_available
    advance
    @buf.bytesize
  end

  def read(count)
    advance
    s = @buf.byteslice(0, count)
    @buf = @buf.byteslice(s.bytesize..)
    s
  end

  private

  def advance
    while @rover.time < SimWorld.time
      t = @rover.truth
      t.x, t.y, t.theta = SimWorld.truth
      @rover.step(0.01).each do |p|
        pkt = RoverSlam::Protocol.decode(p)
        @buf << pkt.bytes if pkt.is_a?(RoverSlam::Protocol::Lidar)
      end
    end
  end
end

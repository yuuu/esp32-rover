# Drive tuning: the rover as a test bench for its own wheel control, driven over Wi-Fi from
# host/drive-tuning (bin/tune), so tests on the floor need no USB cable. Run by espinel.
#
# After joining Wi-Fi it listens on UDP port UDP_PORT. Once a host sends it a packet it streams
# to that host, every 10 ms tick, what the wheels did ('T'), and the YDLIDAR X2's bytes ('L')
# for SLAM to say where the rover really went. The host drives it by velocity ('C') or by each
# motor's duty ('D'), and changes the controller's parameters while it runs ('K'; the rover
# answers with all of them, 'k'). It brakes when no command came for CMD_TIMEOUT_MS, so it never
# moves on its own; the BOOT button is an emergency stop (press again to release).
#
# The packets are slam-bridge's header (magic 'R', type, seq u16, t_ms u32; little-endian), then:
#   'C' host -> rover  v, w (float32)                   drive at (v, w)
#   'D' host -> rover  left, right (float32)            set the duties
#   'S' host -> rover  nothing                           brake (and keep streaming)
#   'K' host -> rover  (index u8, value float32) * n    set parameters; answered by 'k'
#   'Q' host -> rover  nothing                           start streaming; answered by 'k'
#   'T' rover -> host  mode u8, flags u8 (1: emergency stop), then float32 target L R, speed
#                      L R, duty L R, odometry x y theta, then the encoder counts L R (u32)
#   'k' rover -> host  every parameter (float32), by index (tunable_drive.rb)
#   'L' rover -> host  the X2's bytes as they came
#
#   cp config.example.rb config.rb   # and set WIFI_SSID and WIFI_PASSWORD in it
#   espinel flash monitor   (in this directory; gem install espinel)
require "network"
require "socket"
require "rover"
require "rover/lidar"
require_relative "tuning_config"
require_relative "tunable_drive"
require_relative "config"

MAGIC = 0x52
DT = CONTROL_PERIOD_MS / 1000.0

def now = Process.clock_gettime(Process::CLOCK_MONOTONIC)

def join_wifi
  Network::WiFi.init
  puts "Connecting to \"#{WIFI_SSID}\""
  until Network::WiFi.connect_timeout(WIFI_SSID, WIFI_PASSWORD, Network::WiFi::Auth::WPA2_AES_PSK, 30)
    puts "The access point refused (a wrong password?); retrying"
    sleep 5
  end
  puts "Got address #{Network::WiFi.ipv4_address}"
end

# The UDP side: who to stream to, and the packets
class Bench
  attr_reader :host

  def initialize(port)
    @sock = UDPSocket.new
    @sock.bind("0.0.0.0", port)
    @host = nil
    @host_port = 0
    @seq = 0
    @cmd_at = -1.0
    @send_params = false
  end

  # Whether a driving command came within timeout seconds
  def fresh?(t, timeout) = @cmd_at >= 0.0 && t - @cmd_at < timeout

  # Takes every packet that has come, and acts on it
  def poll(t, drive)
    while IO.select([@sock], nil, nil, 0)
      data, addr = @sock.recvfrom(256)
      next if data.bytesize < 8 || data.getbyte(0) != MAGIC

      if @host != addr[3] || @host_port != addr[1]
        @host = addr[3]
        @host_port = addr[1]
        puts "Streaming to #{@host}:#{@host_port}"
      end
      type = data.getbyte(1)
      if type == 0x43 && data.bytesize >= 16 # 'C'
        vw = data.byteslice(8, 8).unpack("ee")
        drive.command(vw[0], vw[1])
        @cmd_at = t
      elsif type == 0x44 && data.bytesize >= 16 # 'D'
        lr = data.byteslice(8, 8).unpack("ee")
        drive.command_duty(lr[0], lr[1])
        @cmd_at = t
      elsif type == 0x53 # 'S'
        drive.stop
        @cmd_at = -1.0
      elsif type == 0x4b # 'K'
        off = 8
        while off + 5 <= data.bytesize
          k = data.getbyte(off)
          value = data.byteslice(off + 1, 4).unpack("e")[0]
          drive.set_param(k, value)
          puts format("  parameter %d = %.4f", k, value)
          off += 5
        end
        @send_params = true
      elsif type == 0x51 # 'Q'
        @send_params = true
      end
    end
  end

  def send_telemetry(t_ms, drive, flags)
    return if @host.nil?

    o = drive.odometry
    tg = drive.target
    sp = drive.speed
    du = drive.duty
    c = drive.count
    @seq = (@seq + 1) & 0xffff
    packet = [MAGIC, 0x54, @seq, t_ms & 0xffffffff, drive.mode, flags,
              tg[0], tg[1], sp[0], sp[1], du[0], du[1], o.x, o.y, o.theta,
              c[0] & 0xffffffff, c[1] & 0xffffffff].pack("CCvVCCeeeeeeeeeVV")
    send_packet(packet)
  end

  def send_params_if_asked(t_ms, drive)
    return if @host.nil? || !@send_params

    @send_params = false
    packet = +""
    packet << [MAGIC, 0x6b, 0, t_ms & 0xffffffff].pack("CCvV")
    drive.params.each { |p| packet << [p].pack("e") }
    send_packet(packet)
  end

  def send_lidar(t_ms, bytes)
    return if @host.nil?

    send_packet([MAGIC, 0x4c, 0, t_ms & 0xffffffff].pack("CCvV") + bytes)
  end

  private

  # A full send buffer drops the packet; the next one carries newer data anyway
  def send_packet(packet)
    @sock.send(packet, 0, @host, @host_port)
  rescue IOError, SystemCallError
    nil
  end
end

drive = TunableDrive.new
drive.stop
button = Button.new
join_wifi
bench = Bench.new(UDP_PORT)
puts "Listening on UDP port #{UDP_PORT}: host/drive-tuning's bin/tune drives it"
lidar = Lidar.new

estop = false
was_pressed = false
was_fresh = false
lidar_ticks = 0
started = now
last_log = started
next_wake = started

loop do
  next_wake += DT
  wait = next_wake - now
  if wait > 0
    sleep wait
  else
    next_wake = now # fell behind: do not try to catch up
  end
  t = now
  t_ms = ((t - started) * 1000).to_i

  pressed = button.pressed?
  if pressed && !was_pressed
    estop = !estop
    puts estop ? "Emergency stop (press BOOT again to release)" : "Emergency stop released"
  end
  was_pressed = pressed

  bench.poll(t, drive)
  fresh = bench.fresh?(t, CMD_TIMEOUT_MS / 1000.0)
  drive.stop if (estop || !fresh) && drive.mode != TunableDrive::STOP
  if fresh != was_fresh
    puts fresh ? "Commands arriving" : "No command: braking"
    was_fresh = fresh
  end
  drive.tick(DT)

  bench.send_telemetry(t_ms, drive, estop ? 1 : 0)
  bench.send_params_if_asked(t_ms, drive)

  lidar.poll
  lidar_ticks += 1
  if lidar.pending >= LIDAR_CHUNK || (lidar_ticks >= LIDAR_FLUSH_MS / CONTROL_PERIOD_MS && lidar.pending > 0)
    lidar_ticks = 0
    bench.send_lidar(t_ms, lidar.take(LIDAR_CHUNK)) while lidar.pending > 0
  end

  if t - last_log >= 10.0
    puts "#{lidar.take_total / 10} bytes/s from the X2"
    last_log = t
  end
end

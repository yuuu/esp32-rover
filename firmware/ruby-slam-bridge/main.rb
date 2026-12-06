# SLAM bridge: the rover as a Wi-Fi sensor and actuator node for a host running SLAM
# (host/ruby-slam). The Ruby version of firmware/c-slam-bridge, run by espinel
# (https://github.com/yuuu/espinel).
#
# After joining Wi-Fi it listens on UDP (link.rb). Once a host sends it a packet, it streams
# wheel odometry every ODOM_PERIOD_MS and the YDLIDAR X2's raw bytes to that host, and drives at
# the velocity the host commands. Unlike ruby-square it never moves on its own: with no command
# for CMD_TIMEOUT_MS it stops. The BOOT button is an emergency stop; press it again to release.
#
# Everything runs in one 10 ms loop: the wheel control, the UDP packets and the X2's bytes.
#
#   cp config.example.rb config.rb   # and set WIFI_SSID and WIFI_PASSWORD in it
#   bundle exec rake flash monitor PROJECT=<this directory>   (in the espinel checkout)
require "network"
require_relative "rover_config"
require_relative "bridge_config"
require_relative "config"
require_relative "drive"
require_relative "button"
require_relative "link"
require_relative "lidar"

DT = CONTROL_PERIOD_MS / 1000.0

def now = Process.clock_gettime(Process::CLOCK_MONOTONIC)

def clamp(v, lo, hi)
  return lo if v < lo
  return hi if v > hi
  v
end

# Move cur toward target by at most step
def approach(cur, target, step) = cur + clamp(target - cur, -step, step)

def join_wifi
  Network::WiFi.init
  puts "Connecting to \"#{WIFI_SSID}\""
  until Network::WiFi.connect_timeout(WIFI_SSID, WIFI_PASSWORD, Network::WiFi::Auth::WPA2_AES_PSK, 30)
    puts "The access point refused (a wrong password?); retrying"
    sleep 5
  end
  puts "Got address #{Network::WiFi.ipv4_address}"
end

drive = Drive.new
drive.stop
button = Button.new
join_wifi
link = Link.new(UDP_PORT)
puts "Listening on UDP port #{UDP_PORT}"
lidar = Lidar.new

v = 0.0 # commanded velocities after the acceleration limits
w = 0.0
estop = false
was_pressed = false
was_fresh = false
odom_ticks = 0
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
  drive.tick(DT)

  pressed = button.pressed?
  if pressed && !was_pressed
    estop = !estop
    puts estop ? "Emergency stop (press BOOT again to release)" : "Emergency stop released"
  end
  was_pressed = pressed

  link.poll(t)
  fresh = link.fresh?(t)
  if fresh != was_fresh
    puts fresh ? "Commands arriving" : "No command for #{CMD_TIMEOUT_MS} ms: stopping"
    was_fresh = fresh
  end
  stopped = estop || !fresh
  if stopped
    if v != 0.0 || w != 0.0
      drive.stop
      v = 0.0
      w = 0.0
    end
  else
    v = approach(v, clamp(link.cmd_v, -MAX_SPEED, MAX_SPEED), LINEAR_ACCEL * DT)
    w = approach(w, clamp(link.cmd_w, -MAX_TURN_RATE, MAX_TURN_RATE), ANGULAR_ACCEL * DT)
    if v == 0.0 && w == 0.0
      drive.stop # brake rather than hold zero speed with the PI loop
    else
      drive.set(v, w)
    end
  end

  odom_ticks += 1
  if odom_ticks >= ODOM_PERIOD_MS / CONTROL_PERIOD_MS
    odom_ticks = 0
    flags = (stopped ? Link::FLAG_STOPPED : 0) | (estop ? Link::FLAG_ESTOP : 0)
    link.send_odom(t_ms, drive.odometry, drive.measured_v, drive.measured_w, flags)
  end

  lidar.poll
  lidar_ticks += 1
  if lidar.pending >= LIDAR_CHUNK || (lidar_ticks >= LIDAR_FLUSH_MS / CONTROL_PERIOD_MS && lidar.pending > 0)
    lidar_ticks = 0
    link.send_lidar(t_ms, lidar.take) while lidar.pending > 0
  end

  if t - last_log >= 10.0
    puts "#{lidar.take_total / 10} bytes/s from the X2"
    last_log = t
  end
end

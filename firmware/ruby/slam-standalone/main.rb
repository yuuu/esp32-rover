# Standalone SLAM rover: shuttles between two points with no PC, running
# host/slam's SLAM, planner and navigator on the rover itself, in Ruby on
# espinel (https://github.com/yuuu/espinel), driven from a phone's browser.
#
# The rover brings Wi-Fi up at boot, either as an access point of its own
# (WIFI_MODE = :ap in config.rb: join AP_SSID and the phone opens the page by
# itself, a captive portal; the rover is http://192.168.4.1/) or by joining
# a network (:sta: open the address it prints). The page's arrows drive it,
# "Set goal position" stores where it is in the flash, "Start auto driving"
# shuttles between the start and the goal, and "Reset start position" makes
# where it is the start (and forgets the goal).
#
# The map is built anew on every boot from where the rover is: that is the
# start. With a route stored it starts shuttling START_DELAY_S after boot
# ("Stop auto driving" or an arrow on the page, or BOOT, before then keeps it still), so it must be put back on
# the start, facing as when it was taught. BOOT stops and starts the
# shuttle; holding BOOT for LONG_PRESS_S forgets the route.
#
# Two VMs share the work: this one (core 0) runs the 10 ms wheel control,
# BOOT, the X2's UART and the page, and hands the X2's bytes, the odometry
# and the mode to tasks/slam.rb (core 1), which runs SLAM and the navigator
# and answers with velocity commands and the pose. See README.md.
#
#   cp config.example.rb config.rb   # the Wi-Fi settings
#   espinel flash monitor   (in this directory; gem install espinel)
require "task"
require "network"
require "memory"
require "socket"
require "rover"
require "rover/lidar"
require_relative "standalone_config"
require_relative "route"
require_relative "calibration"
require_relative "calibrated_drive"
require_relative "calibrator"
require_relative "sense"
require_relative "controller"
require_relative "web"
require_relative "config"

DT = CONTROL_PERIOD_MS / 1000.0

def now = Process.clock_gettime(Process::CLOCK_MONOTONIC)

def clamp(v, lo, hi)
  return lo if v < lo
  return hi if v > hi
  v
end

# Move cur toward target by at most step
def approach(cur, target, step) = cur + clamp(target - cur, -step, step)

# Sleeps until the next period; answers the new wake time
def wait_tick(next_wake)
  next_wake += DT
  wait = next_wake - now
  if wait > 0
    sleep wait
    next_wake
  else
    now # fell behind: do not try to catch up
  end
end

# Joins the Wi-Fi network, trying for up to wait_s seconds; answers whether it did
def join_wifi(wait_s)
  Network::WiFi.init
  puts "Connecting to \"#{WIFI_SSID}\""
  deadline = now + wait_s
  loop do
    begin
      left = deadline - now
      left = 1.0 if left < 1.0
      if Network::WiFi.connect_timeout(WIFI_SSID, WIFI_PASSWORD, Network::WiFi::Auth::WPA2_AES_PSK, left)
        puts "Got address #{Network::WiFi.ipv4_address}: open http://#{Network::WiFi.ipv4_address}/"
        return true
      end
      puts "The access point refused (a wrong password?)"
    rescue Network::ConnectTimeout
      puts "No answer from the access point"
    end
    return false if now >= deadline

    sleep 2
  end
end

# Starts the rover's own access point; answers whether it is up
def start_ap
  Network::WiFi.init
  Network::WiFi::AccessPoint.start(AP_SSID, AP_PASSWORD, channel: AP_CHANNEL, max_connections: 2)
  puts "Access point \"#{AP_SSID}\" up: join it, and the page opens (or open " \
       "http://#{Network::WiFi::AccessPoint.ipv4_address}/)"
  true
rescue IOError => e
  puts "The access point did not start: #{e.message}"
  false
end

def internal_ram(where)
  h = Memory.heap(:internal)
  puts "memory #{where}: internal #{h[:free] / 1024} KB free, #{h[:minimum_free] / 1024} KB at least, " \
       "largest block #{h[:largest_free_block] / 1024} KB"
end

route = Route.load
internal_ram("at boot")
booted = now
# The slam VM, its stack and the queues first, while internal RAM is free:
# FreeRTOS takes stacks and queues from internal RAM only, and Ruby's small
# objects fill it up (see ../slam-bench).
sense_q = Task::Queue.new(:sense, 16)
command_q = Task::Queue.new(:command, 4)
map_q = Task::Queue.new(:map, 1)
Task.new(:slam, core: SLAM_CORE, stack_size: 32 * 1024)
internal_ram("with the slam VM")
puts route.nil? ? "No route stored: drive the rover to the goal from the page and set it there" : "Route: #{Route.describe(route)}"

drive = CalibratedDrive.new
drive.stop
cal = Calibration.load
if cal.nil?
  puts "No calibration stored: the wheels run on the defaults (the page's Calibrate measures this floor)"
else
  drive.apply(cal)
  puts "Calibration: #{Calibration.describe(cal)}"
end
calibrator = Calibrator.new
controller = Controller.new(route)
web = nil
dns = nil
up = false
if WIFI_MODE == :ap
  up = start_ap
else
  # with no route the page is the only way to teach: keep trying
  up = join_wifi(WIFI_WAIT_S)
  up = join_wifi(60) until up || !route.nil?
end
if up
  internal_ram("with Wi-Fi")
  if WIFI_MODE == :ap
    ip = Network::WiFi::AccessPoint.ipv4_address
    dns = Dns.new(ip)
    web = Web.new(HTTP_PORT, controller, ip)
  else
    web = Web.new(HTTP_PORT, controller, "")
  end
  internal_ram("with the web server")
else
  puts "Running without Wi-Fi: only BOOT controls the rover"
end
unless route.nil?
  controller.autostart(booted + START_DELAY_S)
  puts "Shuttling by itself #{START_DELAY_S.to_i} s after boot: the rover must be on the start point, facing " \
       "as when it was taught. The page's Stop auto driving or arrows, or BOOT, before then keep it still; BOOT stops and starts; hold it " \
       "#{LONG_PRESS_S.to_i} s to forget the route."
end

button = Button.new
lidar = Lidar.new
v = 0.0
w = 0.0
pressed_at = -1.0
long_done = false
button_up = false # BOOT seen up since boot
pending = "".b
sense_ticks = 0
memory_ticks = 0
started = now
next_wake = started
was_fresh = false

loop do
  next_wake = wait_tick(next_wake)
  t = now
  t_ms = ((t - started) * 1000).to_i
  drive.tick(DT)

  # BOOT: a click starts or stops, a long press forgets the route. Only once it
  # has been seen up: a serial monitor that resets the board through USB may
  # hold BOOT's pin (GPIO0) down after the reset, which took for a long press
  button_up = true unless button.pressed?
  if button_up && button.pressed?
    pressed_at = t if pressed_at < 0
    if !long_done && t - pressed_at >= LONG_PRESS_S
      long_done = true
      controller.long_press
    end
  elsif pressed_at >= 0
    controller.click(t) unless long_done
    pressed_at = -1.0
    long_done = false
  end

  dns&.poll
  web&.poll(t)
  while (c = command_q.pop(timeout: 0))
    controller.report(c, t, drive.measured_v, drive.measured_w, t_ms)
  end
  if (mj = map_q.pop(timeout: 0))
    controller.map = mj
  end
  controller.tick(t)
  if controller.take_save
    r = controller.route
    Route.save(r[0], r[1], r[2])
    puts "Route stored: #{Route.describe(r)}"
  end
  if controller.take_forget
    Route.clear
    puts "Route forgotten: drive to a new goal and set it"
  end
  calibrator.start(t, drive) if controller.take_calibrate
  calibrator.cancel(drive) if controller.take_cancel_calibration
  controller.calibrating = calibrator.active?
  controller.calibration_status = calibrator.status

  # internal RAM is what runs short (Wi-Fi and FreeRTOS need it): watch it
  memory_ticks += 1
  if memory_ticks >= MEMORY_PERIOD_MS / CONTROL_PERIOD_MS
    memory_ticks = 0
    internal_ram("now")
  end

  sense_ticks += 1
  if sense_ticks >= SENSE_PERIOD_MS / CONTROL_PERIOD_MS
    sense_ticks = 0
    lidar.poll
    pending << lidar.take_all
    o = drive.odometry
    msg = Sense.encode(t_ms, o.x, o.y, o.theta, controller.mode, controller.has_goal?,
                       controller.sx, controller.sy, controller.stheta,
                       controller.gx, controller.gy, controller.gtheta, pending)
    if sense_q.push(msg, timeout: 0)
      pending = "".b
    elsif pending.bytesize > SENSE_BACKLOG
      # the slam VM has fallen far behind: drop the oldest bytes
      pending = pending.byteslice(pending.bytesize - SENSE_BACKLOG, SENSE_BACKLOG)
    end
  end

  fresh = controller.fresh_report?(t)
  if fresh != was_fresh
    puts "No report from the slam VM for #{CMD_TIMEOUT_MS} ms: the navigator cannot drive" unless fresh
    was_fresh = fresh
  end

  if calibrator.active?
    # Calibrator drives the wheels itself, on SLAM's pose
    calibrator.tick(t, DT, drive, controller.px, controller.py, controller.ptheta, controller.started?)
    v = 0.0
    w = 0.0
    unless calibrator.active?
      r = calibrator.take_result
      Calibration.save(r) unless r.nil?
    end
  elsif !controller.commanded?(t)
    if v != 0.0 || w != 0.0
      drive.stop
      v = 0.0
      w = 0.0
    end
  else
    target = controller.wheels(t)
    v = approach(v, clamp(target[0], -MAX_SPEED, MAX_SPEED), LINEAR_ACCEL * DT)
    w = approach(w, clamp(target[1], -MAX_TURN_RATE, MAX_TURN_RATE), ANGULAR_ACCEL * DT)
    if v == 0.0 && w == 0.0
      drive.stop # brake rather than hold zero speed with the PI loop
    else
      drive.set(v, w)
    end
  end
end

# Standalone SLAM rover: shuttles between two points with no PC, running
# host/slam's SLAM, planner and navigator on the rover itself, in Ruby on
# espinel (https://github.com/yuuu/espinel).
#
# Two modes, chosen at boot by whether a route is stored in the flash:
#
# Wi-Fi is either the rover's own access point (WIFI_MODE = :ap in config.rb:
# the host joins AP_SSID and finds the rover at 192.168.4.1) or a network
# the rover joins (:sta).
#
# - Teaching (no route): the SLAM bridge of ruby/slam-bridge. Over Wi-Fi the
#   host (host/slam's bin/rover drive) drives the rover, marks the
#   start and the goal (g), and sends the route; the rover stores it, and the
#   host drives it back to the start and restarts it.
# - Standalone (a route): put the rover on the start point, facing the way
#   it faced when the start was marked, and reset it: it starts shuttling
#   START_DELAY_S after boot (BOOT before then keeps it still). BOOT stops
#   and starts the shuttle. Holding BOOT for LONG_PRESS_S forgets the route, so the next
#   reset teaches again.
#
# In both modes the host can also, over Wi-Fi, forget the route and restart
# the rover (host/slam's bin/rover teach, or X in bin/rover drive):
# standalone brings Wi-Fi up at boot too (as an access point at once, or
# trying to join the network for WIFI_WAIT_S at most), but only listens for
# those (and runs without it if there is none).
#
# In standalone mode two VMs share the work: this one (core 0) runs the
# 10 ms wheel control, reads the X2 and hands its bytes and the odometry to
# tasks/slam.rb (core 1), which runs SLAM and the navigator and answers with
# velocity commands. See README.md.
#
#   cp config.example.rb config.rb   # the Wi-Fi settings, for teaching
#   bundle exec rake flash monitor PROJECT=<this directory>   (in the espinel checkout)
require "task"
require "network"
require "machine"
require "memory"
require "rover"
require "rover/lidar"
require "rover/link"
require_relative "standalone_config"
require_relative "route"
require_relative "sense"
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
        puts "Got address #{Network::WiFi.ipv4_address}"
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
  puts "Access point \"#{AP_SSID}\" up: join it from the host, the rover is #{Network::WiFi::AccessPoint.ipv4_address}"
  true
rescue IOError => e
  puts "The access point did not start: #{e.message}"
  false
end

# Brings Wi-Fi up as config.rb's WIFI_MODE says: the access point, or
# joining the network for up to wait_s seconds. Answers whether it is up
def start_wifi(wait_s)
  WIFI_MODE == :ap ? start_ap : join_wifi(wait_s)
end

# The host asked to restart: stop the wheels, let the last packets go, restart
def reboot(drive)
  drive.stop
  puts "Restarting at the host's request"
  sleep REBOOT_DELAY_MS / 1000.0
  Machine.reset
end

# ---------------------------------------------------------------- standalone

def internal_ram(where)
  h = Memory.heap(:internal)
  puts "memory #{where}: internal #{h[:free] / 1024} KB free, #{h[:minimum_free] / 1024} KB at least, " \
       "largest block #{h[:largest_free_block] / 1024} KB"
end

def standalone(route)
  internal_ram("at boot")
  booted = now
  # The slam VM, its stack and the queues first, while internal RAM is free:
  # FreeRTOS takes stacks and queues from internal RAM only, and Ruby's small
  # objects fill it up (see ../slam-bench).
  sense_q = Task::Queue.new(:sense, 16)
  command_q = Task::Queue.new(:command, 4)
  Task.new(:slam, core: SLAM_CORE, stack_size: 32 * 1024)
  internal_ram("with the slam VM")
  puts "Standalone: #{Route.describe(route)}"

  drive = Drive.new
  drive.stop
  link = nil
  if start_wifi(WIFI_WAIT_S)
    internal_ram("with Wi-Fi")
    link = Link.new(UDP_PORT, CMD_TIMEOUT_MS)
    puts "Listening on UDP port #{UDP_PORT} (the host can forget the route and restart the rover)"
  else
    puts "Running without Wi-Fi: only BOOT controls the rover"
  end
  autostart_at = booted + START_DELAY_S
  puts "Shuttling by itself #{START_DELAY_S.to_i} s after boot: the rover must be on the start point, facing " \
       "as when it was taught. BOOT before then keeps it still; BOOT stops and starts; hold it " \
       "#{LONG_PRESS_S.to_i} s to forget the route."
  button = Button.new
  lidar = Lidar.new
  running = false
  v = 0.0
  w = 0.0
  cmd_v = 0.0
  cmd_w = 0.0
  cmd_at = -1.0
  pressed_at = -1.0
  long_done = false
  pending = "".b
  sense_ticks = 0
  state_ticks = 0
  memory_ticks = 0
  route_flag = Link::FLAG_ROUTE
  started = now
  next_wake = started
  was_fresh = false

  loop do
    next_wake = wait_tick(next_wake)
    t = now
    t_ms = ((t - started) * 1000).to_i
    drive.tick(DT)

    if autostart_at >= 0 && t >= autostart_at
      autostart_at = -1.0
      running = true
      puts "Shuttling (BOOT stops)"
    end

    # BOOT: a click starts or stops, a long press forgets the route
    if button.pressed?
      autostart_at = -1.0 # BOOT before the start: BOOT decides
      pressed_at = t if pressed_at < 0
      if !long_done && t - pressed_at >= LONG_PRESS_S
        long_done = true
        running = false
        autostart_at = -1.0
        Route.clear
        route_flag = 0
        puts "Route forgotten: reset the rover to teach a new one"
      end
    elsif pressed_at >= 0
      unless long_done
        running = !running
        puts running ? "Shuttling (BOOT stops)" : "Stopped (BOOT starts again)"
      end
      pressed_at = -1.0
      long_done = false
    end

    if link
      link.poll(t)
      if link.take_forget
        running = false
        autostart_at = -1.0
        Route.clear
        route_flag = 0
        puts "Route forgotten at the host's request: restart the rover to teach a new one"
      end
      reboot(drive) if link.take_reboot
      state_ticks += 1
      if state_ticks >= STATE_PERIOD_MS / CONTROL_PERIOD_MS
        state_ticks = 0
        flags = Link::FLAG_STANDALONE | route_flag | (running ? Link::FLAG_RUNNING : Link::FLAG_STOPPED)
        link.send_odom(t_ms, drive.odometry, drive.measured_v, drive.measured_w, flags)
      end
    end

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
      msg = Sense.encode(t_ms, o.x, o.y, o.theta, running ? Sense::RUN : 0, pending)
      if sense_q.push(msg, timeout: 0)
        pending = "".b
      elsif pending.bytesize > SENSE_BACKLOG
        # the slam VM has fallen far behind: drop the oldest bytes
        pending = pending.byteslice(pending.bytesize - SENSE_BACKLOG, SENSE_BACKLOG)
      end
    end

    while (c = command_q.pop(timeout: 0))
      cmd_v, cmd_w = Sense.decode_command(c)
      cmd_at = t
    end
    fresh = cmd_at >= 0 && t - cmd_at < CMD_TIMEOUT_MS / 1000.0
    if fresh != was_fresh
      puts "No command from the slam VM for #{CMD_TIMEOUT_MS} ms: stopping" unless fresh
      was_fresh = fresh
    end

    if !running || !fresh
      if v != 0.0 || w != 0.0
        drive.stop
        v = 0.0
        w = 0.0
      end
    else
      v = approach(v, clamp(cmd_v, -MAX_SPEED, MAX_SPEED), LINEAR_ACCEL * DT)
      w = approach(w, clamp(cmd_w, -MAX_TURN_RATE, MAX_TURN_RATE), ANGULAR_ACCEL * DT)
      if v == 0.0 && w == 0.0
        drive.stop # brake rather than hold zero speed with the PI loop
      else
        drive.set(v, w)
      end
    end
  end
end

# ---------------------------------------------------------------- teaching

def teach
  puts "No route stored: teaching. On the host: bin/rover drive <this rover's address>, " \
       "drive to the goal and press g: the host stores the route, brings the rover back and restarts it."
  drive = Drive.new
  drive.stop
  button = Button.new
  sleep 5 until start_wifi(60)
  link = Link.new(UDP_PORT, CMD_TIMEOUT_MS)
  puts "Listening on UDP port #{UDP_PORT}"
  lidar = Lidar.new

  v = 0.0
  w = 0.0
  estop = false
  was_pressed = false
  was_fresh = false
  route_flag = 0
  odom_ticks = 0
  lidar_ticks = 0
  started = now
  next_wake = started

  loop do
    next_wake = wait_tick(next_wake)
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
    r = link.take_route
    if r
      Route.save(r[0], r[1], r[2])
      route_flag = Link::FLAG_ROUTE
      puts "Route stored: #{Route.describe(r)}. Put the rover on the start point and restart it to run it."
    end
    if link.take_forget
      Route.clear
      route_flag = 0
      puts "Route forgotten"
    end
    reboot(drive) if link.take_reboot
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
        drive.stop
      else
        drive.set(v, w)
      end
    end

    odom_ticks += 1
    if odom_ticks >= ODOM_PERIOD_MS / CONTROL_PERIOD_MS
      odom_ticks = 0
      flags = (stopped ? Link::FLAG_STOPPED : 0) | (estop ? Link::FLAG_ESTOP : 0) | route_flag
      link.send_odom(t_ms, drive.odometry, drive.measured_v, drive.measured_w, flags)
    end

    lidar.poll
    lidar_ticks += 1
    if lidar.pending >= LIDAR_CHUNK || (lidar_ticks >= LIDAR_FLUSH_MS / CONTROL_PERIOD_MS && lidar.pending > 0)
      lidar_ticks = 0
      link.send_lidar(t_ms, lidar.take(LIDAR_CHUNK)) while lidar.pending > 0
    end
  end
end

route = Route.load
if route.nil?
  teach
else
  standalone(route)
end

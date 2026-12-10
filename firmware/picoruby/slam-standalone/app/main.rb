# Standalone SLAM rover on PicoRuby (R2P2-ESP32): shuttles between two points
# with no PC, as firmware/ruby/slam-standalone does on espinel. R2P2 loads it
# at boot (/home/app.rb requires it; bin/install puts the files in place).
#
# Two modes, chosen at boot by whether a route is stored (in NVS):
#
# - Teaching (no route): the SLAM bridge of ruby/slam-bridge. Over Wi-Fi the
#   host (host/slam's bin/rover drive) drives the rover, marks the start and
#   the goal (g), and sends the route; the rover stores it, and the host
#   drives it back to the start and restarts it.
# - Standalone (a route): put the rover on the start point, facing the way it
#   faced when the start was marked, and reset it: it starts shuttling
#   START_DELAY_S after boot (BOOT before then keeps it still). BOOT stops and
#   starts the shuttle. Holding BOOT for LONG_PRESS_S forgets the route, so
#   the next reset teaches again.
#
# In both modes the host can also, over Wi-Fi, forget the route and restart
# the rover (host/slam's bin/rover teach, or X in bin/rover drive).
#
# One Ruby VM (core 0) runs everything but the heavy work: the 10 ms wheel
# control, BOOT, Wi-Fi, and the navigator every COMMAND_PERIOD_MS. SlamCore
# (the picoruby-slam_core mrbgem, in C) reads the X2 and runs SLAM and the
# planner on core 1. See README.md.
require "machine"
require "picorubyvm"
require "slam_core"
require_relative "standalone_config"
require_relative "rover_config"
require_relative "drive"
require_relative "button"
require_relative "route"
require_relative "link"
require_relative "brain"
require_relative "config"

DT = CONTROL_PERIOD_MS / 1000.0

def clamp(v, lo, hi)
  return lo if v < lo
  return hi if v > hi

  v
end

# Move cur toward target by at most step
def approach(cur, target, step)
  cur + clamp(target - cur, -step, step)
end

# The time since the last call [s], from t_ms; a stall (a long GC, Wi-Fi
# setup) counts as one period, so the speed estimate does not jump
def elapsed(t_ms, last_ms)
  dt = (t_ms - last_ms) / 1000.0
  dt > 5 * DT || dt <= 0.0 ? DT : dt
end

# Joins the Wi-Fi network, trying for up to wait_s seconds; answers whether it did
def join_wifi(wait_s)
  require "network"
  Network::WiFi.init
  puts "Connecting to \"#{WIFI_SSID}\""
  deadline = SlamCore.now_ms + wait_s * 1000
  loop do
    begin
      left = (deadline - SlamCore.now_ms) / 1000
      left = 1 if left < 1
      if Network::WiFi.connect_timeout(WIFI_SSID, WIFI_PASSWORD, Network::WiFi::Auth::WPA2_AES_PSK, left)
        puts "Got address #{Network::WiFi.ipv4_address}"
        return true
      end
      puts "The access point refused (a wrong password?)"
    rescue StandardError => e
      puts "No answer from the access point (#{e.message})"
    end
    return false if SlamCore.now_ms >= deadline

    sleep 2
  end
end

# Starts the rover's own access point; answers whether it is up
def start_ap
  addr = SlamCore.wifi_ap(AP_SSID, AP_PASSWORD, AP_CHANNEL, 2)
  if addr
    puts "Access point \"#{AP_SSID}\" up: join it from the host, the rover is #{addr}"
    true
  else
    puts "The access point did not start"
    false
  end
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
  sleep_ms REBOOT_DELAY_MS
  Machine.reboot
end

def memory(where)
  m = SlamCore.memory
  vm = PicoRubyVM.memory_statistics
  puts "memory #{where}: internal #{m[0] / 1024} KB free (#{m[1] / 1024} KB at least, largest block " \
       "#{m[2] / 1024} KB), PSRAM #{m[3] / 1024} KB free, Ruby heap #{vm[:free] / 1024} of #{vm[:total] / 1024} KB free, " \
       "VM stack #{m[4]} B never used"
end

# R2P2 gives its VM task 8 KB of stack unless PICORB_TASK_STACK_SIZE says
# otherwise, and this app runs past 8 KB: the task then writes over the heap
# with nothing to say so. Says so, when less than that is left at boot
def check_stack
  left = SlamCore.memory[4]
  return if left >= VM_STACK_LEFT_MIN

  puts "WARNING: only #{left} B of the VM task's stack is left: build R2P2 with PICORB_TASK_STACK_SIZE=32768 " \
       "in .env (see README.md), or the rover may crash"
end

# ---------------------------------------------------------------- standalone

def standalone(route)
  memory("at boot")
  booted = SlamCore.now_ms
  # SlamCore takes its tasks' stacks from internal RAM: start them before Wi-Fi does
  SlamCore.lidar_start(LIDAR_UART, PIN_LIDAR_RX, LIDAR_BAUD) or puts "The X2's UART did not start"
  brain = Brain.new(FPose.new(route[0], route[1], route[2]))
  memory("with SLAM")
  puts "Standalone: #{Route.describe(route)}"

  drive = Drive.new
  drive.stop
  begin
    standalone_loop(route, brain, drive, booted)
  ensure
    drive.stop # whatever ends the loop (an error, Ctrl-C), the wheels stop
  end
end

def standalone_loop(route, brain, drive, booted)
  link = nil
  if start_wifi(WIFI_WAIT_S)
    memory("with Wi-Fi")
    link = Link.new(UDP_PORT, CMD_TIMEOUT_MS)
    puts "Listening on UDP port #{UDP_PORT} (the host can forget the route and restart the rover)"
  else
    puts "Running without Wi-Fi: only BOOT controls the rover"
  end
  autostart_at = booted + (START_DELAY_S * 1000).to_i
  puts "Shuttling by itself #{START_DELAY_S.to_i} s after boot: the rover must be on the start point, facing " \
       "as when it was taught. BOOT before then keeps it still; BOOT stops and starts; hold it " \
       "#{LONG_PRESS_S.to_i} s to forget the route."
  button = Button.new
  running = false
  v = 0.0
  w = 0.0
  cmd_v = 0.0
  cmd_w = 0.0
  pressed_at = -1
  long_done = false
  route_flag = Link::FLAG_ROUTE
  last_ms = SlamCore.now_ms
  next_state = last_ms
  next_status = last_ms + STATUS_PERIOD_MS
  next_memory = last_ms + MEMORY_PERIOD_MS
  max_busy = 0 # the longest loop pass [ms], at most a period is good
  late = 0     # passes longer than a period

  loop do
    t_ms = SlamCore.now_ms
    drive.tick(elapsed(t_ms, last_ms))
    last_ms = t_ms

    if autostart_at >= 0 && t_ms >= autostart_at
      autostart_at = -1
      running = true
      puts "Shuttling (BOOT stops)"
    end

    # BOOT: a click starts or stops, a long press forgets the route
    if button.pressed?
      autostart_at = -1 # BOOT before the start: BOOT decides
      pressed_at = t_ms if pressed_at < 0
      if !long_done && t_ms - pressed_at >= LONG_PRESS_S * 1000
        long_done = true
        running = false
        Route.clear
        route_flag = 0
        puts "Route forgotten: reset the rover to teach a new one"
      end
    elsif pressed_at >= 0
      unless long_done
        running = !running
        puts running ? "Shuttling (BOOT stops)" : "Stopped (BOOT starts again)"
      end
      pressed_at = -1
      long_done = false
    end

    if link
      link.poll(t_ms)
      if link.take_forget
        running = false
        autostart_at = -1
        Route.clear
        route_flag = 0
        puts "Route forgotten at the host's request: restart the rover to teach a new one"
      end
      reboot(drive) if link.take_reboot
      if t_ms >= next_state
        next_state = t_ms + STATE_PERIOD_MS
        flags = Link::FLAG_STANDALONE | route_flag | (running ? Link::FLAG_RUNNING : Link::FLAG_STOPPED)
        link.send_odom(t_ms, drive.odometry, drive.measured_v, drive.measured_w, flags)
      end
    end

    o = drive.odometry
    brain.sense(t_ms, o.x, o.y, o.theta, running)
    if brain.command_due?(t_ms)
      cmd_v = brain.v
      cmd_w = brain.w
    end

    if running
      v = approach(v, clamp(cmd_v, -MAX_SPEED, MAX_SPEED), LINEAR_ACCEL * DT)
      w = approach(w, clamp(cmd_w, -MAX_TURN_RATE, MAX_TURN_RATE), ANGULAR_ACCEL * DT)
    else
      v = 0.0
      w = 0.0
    end
    if v == 0.0 && w == 0.0
      drive.stop # brake rather than hold zero speed with the PI loop
    else
      drive.set(v, w)
    end

    if t_ms >= next_status
      next_status = t_ms + STATUS_PERIOD_MS
      puts "#{brain.status}  loop #{max_busy} ms at most (#{late} late)"
      max_busy = 0
      late = 0
    end
    if t_ms >= next_memory
      next_memory = t_ms + MEMORY_PERIOD_MS
      memory("now")
    end

    busy = SlamCore.now_ms - t_ms
    max_busy = busy if busy > max_busy
    late += 1 if busy > CONTROL_PERIOD_MS
    sleep_ms CONTROL_PERIOD_MS # to the next tick of the VM (10 ms)
  end
end

# ---------------------------------------------------------------- teaching

def teach
  puts "No route stored: teaching. On the host: bin/rover drive <this rover's address>, " \
       "drive to the goal and press g: the host stores the route, brings the rover back and restarts it."
  SlamCore.lidar_start(LIDAR_UART, PIN_LIDAR_RX, LIDAR_BAUD) or puts "The X2's UART did not start"
  drive = Drive.new
  drive.stop
  begin
    teach_loop(drive)
  ensure
    drive.stop
  end
end

def teach_loop(drive)
  button = Button.new
  sleep 5 until start_wifi(60)
  link = Link.new(UDP_PORT, CMD_TIMEOUT_MS)
  puts "Listening on UDP port #{UDP_PORT}"

  v = 0.0
  w = 0.0
  estop = false
  was_pressed = false
  was_fresh = false
  route_flag = 0
  last_ms = SlamCore.now_ms
  next_odom = last_ms
  next_lidar = last_ms
  pending = ""

  loop do
    t_ms = SlamCore.now_ms
    drive.tick(elapsed(t_ms, last_ms))
    last_ms = t_ms

    pressed = button.pressed?
    if pressed && !was_pressed
      estop = !estop
      puts estop ? "Emergency stop (press BOOT again to release)" : "Emergency stop released"
    end
    was_pressed = pressed

    link.poll(t_ms)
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
    fresh = link.fresh?(t_ms)
    if fresh != was_fresh
      puts fresh ? "Commands arriving" : "No command for #{CMD_TIMEOUT_MS} ms: stopping"
      was_fresh = fresh
    end
    stopped = estop || !fresh
    if stopped
      v = 0.0
      w = 0.0
    else
      v = approach(v, clamp(link.cmd_v, -MAX_SPEED, MAX_SPEED), LINEAR_ACCEL * DT)
      w = approach(w, clamp(link.cmd_w, -MAX_TURN_RATE, MAX_TURN_RATE), ANGULAR_ACCEL * DT)
    end
    if v == 0.0 && w == 0.0
      drive.stop
    else
      drive.set(v, w)
    end

    if t_ms >= next_odom
      next_odom = t_ms + ODOM_PERIOD_MS
      flags = (stopped ? Link::FLAG_STOPPED : 0) | (estop ? Link::FLAG_ESTOP : 0) | route_flag
      link.send_odom(t_ms, drive.odometry, drive.measured_v, drive.measured_w, flags)
    end

    pending += SlamCore.lidar_read(LIDAR_CHUNK - pending.bytesize) if pending.bytesize < LIDAR_CHUNK
    if pending.bytesize >= LIDAR_CHUNK || (t_ms >= next_lidar && pending.bytesize > 0)
      next_lidar = t_ms + LIDAR_FLUSH_MS
      link.send_lidar(t_ms, pending)
      pending = ""
    end

    sleep_ms CONTROL_PERIOD_MS
  end
end

check_stack
route = Route.load
if route.nil?
  teach
else
  standalone(route)
end

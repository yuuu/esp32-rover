# frozen_string_literal: true

require_relative "standalone_config"
require_relative "sense"

# What the rover is meant to do, decided on main's side (core 0) from the
# browser's requests, BOOT and the slam VM's reports. No hardware and no
# socket in it: main.rb, Web and sim/web.rb drive it.
#
# Modes (Sense): MANUAL, the browser's arrows drive the wheels (stopped when
# none came for CMD_TIMEOUT_MS); SHUTTLE, the slam VM's navigator shuttles
# between the start and the goal; HOME, it drives back to the start once,
# turns to face as there, and the mode falls back to MANUAL.
#
# The start and the goal are poses in the map, which is built from where the
# rover booted: the start is there until the page moves it to where the
# rover is. The flash keeps the goal as seen from the start (route), so the
# rover runs it after being put back on the start, facing the same way.
#
#   c = Controller.new(route)         # [x, y, theta] stored in the flash, or nil
#   c.api(name, query, t)             # a browser request: the state as JSON, "" if unknown
#   c.report(str, t)                  # the slam VM's report (:command)
#   c.map = json                      # the slam VM's map for the page (:map), /api/map
#   c.tick(t); c.commanded?(t) and c.wheels(t)   # every control period: the velocity to drive
#   c.take_save and c.route / take_forget   # what main.rb must do in the flash
#   c.take_calibrate / take_cancel_calibration   # start or stop Calibrator (main.rb)
class Controller
  # the navigator's states (slam/navigator.rb's STATE_NAMES; the slam VM's file, not loaded here)
  NAV_STATES = %w[idle planning driving blocked no_path arrived aligning].freeze
  MODE_NAMES = %w[manual shuttle home].freeze

  attr_reader :mode #: Integer
  attr_writer :map #: String
  attr_reader :sx, :sy, :stheta #: Float
  attr_reader :gx, :gy, :gtheta #: Float
  attr_reader :px, :py, :ptheta #: Float
  # Calibrator's state, which main.rb keeps up to date (calibrator.rb)
  attr_accessor :calibrating #: bool
  attr_accessor :calibration_status #: String

  #: (Array[Float]?) -> void
  def initialize(route)
    @mode = Sense::MANUAL
    @sx = 0.0
    @sy = 0.0
    @stheta = 0.0
    @has_goal = !route.nil?
    @gx = 0.0
    @gy = 0.0
    @gtheta = 0.0
    unless route.nil?
      @gx = route[0]
      @gy = route[1]
      @gtheta = route[2]
    end
    @cmd_v = 0.0
    @cmd_w = 0.0
    @cmd_at = -1.0
    # the slam VM's last report
    @v = 0.0
    @w = 0.0
    @px = 0.0
    @py = 0.0
    @ptheta = 0.0
    @nav = 0
    @legs = 0
    @homes = 0
    @started = false
    @report_at = -1.0
    @log = Array.new(LOG_N * LOG_F, 0.0)
    @log_i = 0
    @log_n = 0
    @homes_asked = 0
    @autostart_at = -1.0
    @save = false
    @forget = false
    @map = '{"w":0}'
    @calibrating = false
    @calibration_status = ""
    @calibrate = false
    @cancel_calibration = false
  end

  # Whether SLAM has its first scan (the pose is the map's)
  def started? = @started

  def has_goal? = @has_goal

  # Start shuttling at t, unless something else is asked first
  #: (Float) -> void
  def autostart(t)
    @autostart_at = t if @has_goal
  end

  # A request from the browser: /api/<name>?<query>. Answers the state as
  # JSON, or "" for no such request.
  #: (String, String, Float) -> String
  def api(name, query, t)
    case name
    when "state"
      nil
    when "map"
      return @map
    when "log"
      return log_csv
    when "cmd" # d=f|b|l|r|s: drive by hand, taking over from the navigator
      @autostart_at = -1.0
      @cancel_calibration = true if @calibrating
      @mode = Sense::MANUAL
      @cmd_v = 0.0
      @cmd_w = 0.0
      d = param(query, "d")
      @cmd_v = MANUAL_SPEED if d == "f"
      @cmd_v = -MANUAL_BACK_SPEED if d == "b"
      @cmd_w = MANUAL_TURN_RATE if d == "l"
      @cmd_w = -MANUAL_TURN_RATE if d == "r"
      @cmd_at = t
    when "goal" # the goal is where the rover is now
      if @started
        @gx = @px
        @gy = @py
        @gtheta = @ptheta
        @has_goal = true
        @save = true
        puts format("Goal set at (%.3f, %.3f) m, %.0f deg in the map", @gx, @gy, @gtheta * 180 / Math::PI)
      end
    when "home"
      return state(t) if @calibrating
      @autostart_at = -1.0
      @homes_asked = @homes
      @mode = Sense::HOME
      puts "Going back to the start"
    when "start"
      @autostart_at = -1.0
      if @has_goal && !@calibrating
        @mode = Sense::SHUTTLE
        puts "Shuttling"
      end
    when "stop"
      stop
    when "calibrate" # measure the floor (main.rb runs Calibrator)
      if @started && !@calibrating
        stop
        @calibrate = true
        puts "Calibrating the floor"
      end
    when "reset" # the start is where the rover is now; the goal is forgotten
      if @started
        forget
        @sx = @px
        @sy = @py
        @stheta = @ptheta
        puts format("Start moved to (%.3f, %.3f) m, %.0f deg in the map", @sx, @sy, @stheta * 180 / Math::PI)
      end
    else
      return ""
    end
    state(t)
  end

  # The state, as the page reads it
  #: (Float) -> String
  def state(t)
    auto = @autostart_at >= 0 ? @autostart_at - t : -1.0
    auto = 0.0 if @autostart_at >= 0 && auto < 0
    format('{"mode":"%s","sx":%.3f,"sy":%.3f,"stheta":%.3f,"goal":%s,"gx":%.3f,"gy":%.3f,"gtheta":%.3f,' \
           '"x":%.3f,"y":%.3f,"theta":%.3f,"slam":%s,"nav":"%s","legs":%d,"autostart":%.1f,"link":%s,' \
           '"cal":%s,"calmsg":"%s"}',
           MODE_NAMES[@mode], @sx, @sy, @stheta, @has_goal ? "true" : "false", @gx, @gy, @gtheta, @px, @py, @ptheta,
           @started ? "true" : "false", NAV_STATES[@nav], @legs, auto, fresh_report?(t) ? "true" : "false",
           @calibrating ? "true" : "false", @calibration_status)
  end

  # BOOT clicked: start or stop shuttling
  #: (Float) -> void
  def click(t)
    if @calibrating
      @cancel_calibration = true
    elsif @mode == Sense::MANUAL && @autostart_at < 0
      api("start", "", t)
    else
      stop
      puts "Stopped (BOOT starts again)"
    end
  end

  # BOOT held: forget the route
  def long_press
    forget
  end

  # The slam VM's report (Sense.report)
  # mv, mw: the wheels' measured velocities, t_ms: main's clock, for /api/log
  #: (String, Float, Float, Float, Integer) -> void
  def report(str, t, mv, mw, t_ms)
    r = Sense.decode_report(str)
    @v = r[0].to_f
    @w = r[1].to_f
    @px = r[2].to_f
    @py = r[3].to_f
    @ptheta = r[4].to_f
    @nav = r[5].to_i
    @legs = r[6].to_i
    @homes = r[7].to_i
    @started = (r[8].to_i & Sense::STARTED) != 0
    @report_at = t
    log(t, r, mv, mw, t_ms)
  end

  LOG_N = 600   # /api/log: the last 60 s of reports
  LOG_F = 16    # t, v, w, x, y, theta, nav, lx, ly, alpha, plans, measured v, w, lag, step, nav ms

  #: (Float, untyped, Float, Float, Integer) -> void
  def log(t, r, mv, mw, t_ms)
    k = @log_i * LOG_F
    @log[k] = t
    @log[k + 1] = r[0].to_f
    @log[k + 2] = r[1].to_f
    @log[k + 3] = r[2].to_f
    @log[k + 4] = r[3].to_f
    @log[k + 5] = r[4].to_f
    @log[k + 6] = r[5].to_f
    @log[k + 7] = r[9].to_f
    @log[k + 8] = r[10].to_f
    @log[k + 9] = r[11].to_f
    @log[k + 10] = r[12].to_f
    @log[k + 11] = mv
    @log[k + 12] = mw
    @log[k + 13] = t_ms - r[13].to_i
    @log[k + 14] = r[14].to_f
    @log[k + 15] = r[15].to_f
    @log_i = (@log_i + 1) % LOG_N
    @log_n += 1 if @log_n < LOG_N
  end

  # The reports kept, oldest first, as CSV
  #: () -> String
  def log_csv
    s = +"t,v,w,x,y,theta,nav,lx,ly,alpha,plans,mv,mw,lag_ms,step_ms,nav_ms\n"
    j = 0
    while j < @log_n
      k = ((@log_i - @log_n + j + LOG_N) % LOG_N) * LOG_F
      s << format("%.2f,%.3f,%.3f,%.4f,%.4f,%.4f,%d,%.3f,%.3f,%.3f,%d,%.3f,%.3f,%d,%.0f,%.0f\n",
                  @log[k], @log[k + 1], @log[k + 2], @log[k + 3], @log[k + 4], @log[k + 5], @log[k + 6].to_i,
                  @log[k + 7], @log[k + 8], @log[k + 9], @log[k + 10].to_i, @log[k + 11], @log[k + 12],
                  @log[k + 13].to_i, @log[k + 14], @log[k + 15])
      j += 1
    end
    s
  end

  #: (Float) -> void
  def tick(t)
    if @autostart_at >= 0 && t >= @autostart_at
      @autostart_at = -1.0
      api("start", "", t)
    end
    if @mode == Sense::HOME && @homes != @homes_asked
      @mode = Sense::MANUAL
      @cmd_at = -1.0
      puts "Back on the start"
    end
  end

  # Whether something drives the wheels now: a fresh command from the
  # browser in MANUAL, from the navigator otherwise. If not, main.rb brakes
  #: (Float) -> bool
  def commanded?(t)
    return @cmd_at >= 0 && t - @cmd_at < CMD_TIMEOUT_MS / 1000.0 if @mode == Sense::MANUAL

    fresh_report?(t)
  end

  # The velocity to drive, [v, w], while commanded?
  #: (Float) -> Array[Float]
  def wheels(t)
    @mode == Sense::MANUAL ? [@cmd_v, @cmd_w] : [@v, @w]
  end

  # Whether the slam VM reported within CMD_TIMEOUT_MS
  #: (Float) -> bool
  def fresh_report?(t) = @report_at >= 0 && t - @report_at < CMD_TIMEOUT_MS / 1000.0

  # Whether the goal was set since the last call (main.rb stores it)
  def take_save
    s = @save
    @save = false
    s
  end

  # Whether the page asked to calibrate since the last call (main.rb starts Calibrator)
  def take_calibrate
    c = @calibrate
    @calibrate = false
    c
  end

  # Whether the page or BOOT asked to stop calibrating since the last call
  def take_cancel_calibration
    c = @cancel_calibration
    @cancel_calibration = false
    c
  end

  # Whether the route was forgotten since the last call (main.rb clears it)
  def take_forget
    f = @forget
    @forget = false
    f
  end

  # The goal as seen from the start, [x, y, theta]: what the flash keeps
  #: () -> Array[Float]
  def route
    dx = @gx - @sx
    dy = @gy - @sy
    c = Math.cos(@stheta)
    s = Math.sin(@stheta)
    th = @gtheta - @stheta
    [c * dx + s * dy, c * dy - s * dx, Math.atan2(Math.sin(th), Math.cos(th))]
  end

  private

  def stop
    @cancel_calibration = true if @calibrating
    @autostart_at = -1.0
    @mode = Sense::MANUAL
    @cmd_at = -1.0
  end

  def forget
    stop
    @has_goal = false
    @forget = true
  end

  # The value of key in a query string ("a=1&b=2"), or ""
  #: (String, String) -> String
  def param(query, key)
    pairs = query.split("&")
    k = 0
    while k < pairs.size
      kv = pairs[k]
      i = kv.index("=")
      return kv[i + 1, kv.size - i - 1] if !i.nil? && kv[0, i] == key
      k += 1
    end
    ""
  end
end

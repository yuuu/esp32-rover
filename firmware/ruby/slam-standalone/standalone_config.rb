# frozen_string_literal: true

# Parameters of the standalone SLAM rover. The hardware is in
# rover_config.rb; the Wi-Fi settings (the access point or the network) in config.rb.

# ---------------------------------------------------------------- the browser (web.rb, page.rb)
HTTP_PORT = 80
CMD_TIMEOUT_MS = 500       # stop when no command came for this long (the page sends one every 150 ms)
MANUAL_SPEED = 0.15        # the arrows: forward and back [m/s], turning [rad/s]
MANUAL_BACK_SPEED = 0.10
MANUAL_TURN_RATE = 0.8     # as the navigator's: the scans are not corrected for the motion

# ---------------------------------------------------------------- driving
MAX_SPEED = 0.30           # limits on the commanded velocities [m/s], [rad/s]
MAX_TURN_RATE = 2.5
LINEAR_ACCEL = 0.50        # [m/s^2]
ANGULAR_ACCEL = 6.0        # [rad/s^2]

# ---------------------------------------------------------------- the floor (calibrated_drive.rb, calibrator.rb)
BREAKAWAY_SPEED_RATIO = 0.3 # a wheel under this of its target gets the breakaway duty, not the friction
# the page's Calibrate (calibrator.rb): about 30 s, turning on the spot and CAL_STRAIGHT_M ahead and back
CAL_SETTLE_S = 1.5         # still this long first, and after each turn and run before SLAM is read
CAL_PAUSE_S = 0.5          # braked this long between steps
CAL_BREAK_RATE = 0.25      # [duty/s] the breakaway ramp
CAL_BREAK_COUNTS = 10      # encoder counts that make a wheel turned (1.3 mm of tread)
CAL_BREAK_MAX = 0.9        # a wheel still at this duty: the calibration fails
CAL_KIN_SPEEDS = [0.05, 0.035, 0.02].freeze # [m/s] wheel speeds held to measure the friction (1.1 to 0.4 rad/s on the spot)
CAL_KIN_HOLD_S = 1.5       # each held this long,
CAL_KIN_AVG_S = 0.6        # its last this long averaged
CAL_KIN_KP = 2.0           # the PI that holds them (duty per m/s; per m/s per s)
CAL_KIN_KI = 20.0
CAL_KIN_MIN_SPEED = 0.005  # [m/s] a wheel slower than this held at a speed: the calibration fails,
CAL_KIN_MIN_SPREAD = 0.01  # [m/s] and so do speeds this close together (no line through them)
CAL_TURN_RAD = Math::PI    # turned each way by the encoders,
CAL_TURN_RATE = 0.6        # [rad/s] at this rate, as the navigator turns
CAL_STRAIGHT_M = 0.20      # driven ahead and back by the encoders,
CAL_STRAIGHT_SPEED = 0.10  # [m/s] at this speed
CAL_FRICTION_MAX = 0.8     # bounds of a believable measure
CAL_SPEED_MIN = 0.15       # [m/s per duty]
CAL_SPEED_MAX = 2.0
CAL_SCALE_MIN = 0.7        # SLAM's distance or turn per the encoders'
CAL_SCALE_MAX = 1.3

# ---------------------------------------------------------------- the two VMs
SENSE_PERIOD_MS = 20       # odometry and the X2's bytes to the slam VM at 50 Hz
COMMAND_PERIOD_MS = 100    # the slam VM's commands at 10 Hz
SLAM_CORE = 1              # the slam VM's core; main runs on the other
LONG_PRESS_S = 3.0         # holding BOOT this long forgets the route (back to teaching)
WIFI_WAIT_S = 8            # WIFI_MODE :sta with a route: how long to try joining at boot (within START_DELAY_S)
MEMORY_PERIOD_MS = 30_000  # print the internal RAM left this often
START_DELAY_S = 10.0       # with a route: start shuttling this long after boot (stop, an arrow or BOOT before it: stay)
SENSE_BACKLOG = 4096       # X2 bytes kept while the slam VM's queue is full
MAP_PERIOD_MS = 2000       # the map for the page this often
MAP_VIEW_FACTOR = 3        # its cells: this many map cells a side at least (9 cm)
MAP_VIEW_CELLS = 4096      # and at most this many (2 KB of hex): bigger cells for a bigger map

# ---------------------------------------------------------------- SLAM (host/slam/lib/rover_slam/config.rb)
MAP_SIZE_M = 16.0          # the map, centred on the start point, at 3 cm
MAP_RES_MM = 30
LIDAR_ANGLE_OFFSET_DEG = 180.0 # robot angle of the X2's 0 degrees: it faces backward on this rover
LIDAR_MIN_MM = 120         # samples outside this range are not used (the X2 measures 0.12 to 8 m)
LIDAR_MAX_MM = 6000

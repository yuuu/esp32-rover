# frozen_string_literal: true

# Parameters of the standalone SLAM rover. The hardware is in
# rover_config.rb; the Wi-Fi network (for teaching) in config.rb.

# ---------------------------------------------------------------- teaching (Wi-Fi, as ruby-slam-bridge)
UDP_PORT = 5600            # the port the rover listens on
ODOM_PERIOD_MS = 20        # odometry packets at 50 Hz
CMD_TIMEOUT_MS = 500       # stop when no command came for this long
LIDAR_UART = 1
LIDAR_BAUDRATE = 115_200
LIDAR_CHUNK = 512          # the most X2 bytes in one packet
LIDAR_FLUSH_MS = 20        # send what came at least this often

# ---------------------------------------------------------------- driving
MAX_SPEED = 0.30           # limits on the commanded velocities [m/s], [rad/s]
MAX_TURN_RATE = 2.5
LINEAR_ACCEL = 0.50        # [m/s^2]
ANGULAR_ACCEL = 6.0        # [rad/s^2]

# ---------------------------------------------------------------- standalone
SENSE_PERIOD_MS = 20       # odometry and the X2's bytes to the slam VM at 50 Hz
COMMAND_PERIOD_MS = 100    # the slam VM's commands at 10 Hz
SLAM_CORE = 1              # the slam VM's core; main runs on the other
LONG_PRESS_S = 3.0         # holding BOOT this long forgets the route (back to teaching)
WIFI_WAIT_S = 8            # standalone: how long to try Wi-Fi at boot (within START_DELAY_S)
STATE_PERIOD_MS = 200      # standalone: ODOM packets (the state in their flags) to the host
MEMORY_PERIOD_MS = 30_000   # standalone: print the internal RAM left this often
START_DELAY_S = 10.0       # standalone: start shuttling this long after boot (BOOT before it: stay)
REBOOT_DELAY_MS = 200      # after the host's reboot: the last packets go out first
SENSE_BACKLOG = 4096       # X2 bytes kept while the slam VM's queue is full

# ---------------------------------------------------------------- SLAM (host/ruby-slam/lib/rover_slam/config.rb)
MAP_SIZE_M = 16.0          # the map, centred on the start point, at 3 cm
MAP_RES_MM = 30
LIDAR_ANGLE_OFFSET_DEG = 180.0 # robot angle of the X2's 0 degrees: it faces backward on this rover
LIDAR_MIN_MM = 120         # samples outside this range are not used (the X2 measures 0.12 to 8 m)
LIDAR_MAX_MM = 6000

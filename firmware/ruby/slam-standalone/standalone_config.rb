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

# ---------------------------------------------------------------- the wheels (friction_drive.rb)
# A wheel commanded but held still (a mat or a carpet) for STALL_GRACE_S gets
# its duty raised by STALL_DUTY_RATE per second, on top of the PI's integral
STALL_GRACE_S = 0.05       # longer than the motor takes to start, so a free wheel never gets it
STALL_DUTY_RATE = 4.0      # [duty/s]
STALL_REPORT_S = 0.3       # report a wheel commanded but still (or at full duty) this long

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

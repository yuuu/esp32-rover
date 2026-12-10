# Parameters of the standalone SLAM rover on PicoRuby. The hardware is in
# rover_config.rb (firmware/ruby/packages/rover, copied in by bin/install);
# the Wi-Fi settings (the access point or the network) in config.rb.

# ---------------------------------------------------------------- teaching (Wi-Fi, as ruby/slam-bridge)
UDP_PORT = 5600            # the port the rover listens on
ODOM_PERIOD_MS = 20        # odometry packets at 50 Hz
CMD_TIMEOUT_MS = 500       # stop when no command came for this long
LIDAR_CHUNK = 512          # the most X2 bytes in one packet
LIDAR_FLUSH_MS = 20        # send what came at least this often

# ---------------------------------------------------------------- driving
MAX_SPEED = 0.30           # limits on the commanded velocities [m/s], [rad/s]
MAX_TURN_RATE = 2.5
LINEAR_ACCEL = 0.50        # [m/s^2]
ANGULAR_ACCEL = 6.0        # [rad/s^2]
MOTOR_PWM_HZ = 20_000      # the motor driver's PWM (SlamCore's LEDC: picoruby-pwm cannot do 20 kHz)

# ---------------------------------------------------------------- standalone
COMMAND_PERIOD_MS = 100    # the navigator runs at 10 Hz
SCAN_TIMEOUT_MS = 1000     # stop while the last scan is older than this (the X2 stopped, or SLAM fell behind)
LONG_PRESS_S = 3.0         # holding BOOT this long forgets the route (back to teaching)
WIFI_WAIT_S = 8            # standalone, WIFI_MODE :sta: how long to try joining at boot (within START_DELAY_S)
STATE_PERIOD_MS = 200      # standalone: ODOM packets (the state in their flags) to the host
STATUS_PERIOD_MS = 3000    # standalone: print the SLAM and navigator state this often
MEMORY_PERIOD_MS = 30_000  # standalone: print the memory left this often
START_DELAY_S = 10.0       # standalone: start shuttling this long after boot (BOOT before it: stay)
REBOOT_DELAY_MS = 200      # after the host's reboot: the last packets go out first
VM_STACK_LEFT_MIN = 12 * 1024 # at boot; the app uses 7 to 9 KB, so R2P2's 8 KB is not enough (main.rb)

# ---------------------------------------------------------------- the X2 (read by SlamCore on core 1)
LIDAR_UART = 1             # UART1, RX on PIN_LIDAR_RX; the X2 only transmits
LIDAR_BAUD = 115_200

# ---------------------------------------------------------------- SLAM (host/slam/lib/rover_slam/config.rb)
MAP_SIZE_M = 16.0          # the map, centred on the start point, at 3 cm
MAP_RES_MM = 30
LIDAR_ANGLE_OFFSET_DEG = 180.0 # robot angle of the X2's 0 degrees: it faces backward on this rover
LIDAR_MIN_MM = 120         # samples outside this range are not used (the X2 measures 0.12 to 8 m)
LIDAR_MAX_MM = 6000

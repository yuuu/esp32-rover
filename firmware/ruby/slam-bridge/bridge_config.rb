# Parameters of the SLAM bridge, the same as firmware/c/slam-bridge/main/bridge_config.h.
# The hardware is in the rover package (../packages/rover: rover_config.rb, and the X2's UART
# and baud rate in lidar.rb); the Wi-Fi network in config.rb (see config.example.rb).

UDP_PORT = 5600            # the port the rover listens on (CONFIG_ROVER_UDP_PORT)
ODOM_PERIOD_MS = 20        # odometry packets at 50 Hz
CMD_TIMEOUT_MS = 500       # stop when no command came for this long
MAX_SPEED = 0.30           # limits on the commanded velocities [m/s], [rad/s]
MAX_TURN_RATE = 2.5
LINEAR_ACCEL = 0.50        # [m/s^2]
ANGULAR_ACCEL = 6.0        # [rad/s^2]
LIDAR_CHUNK = 512          # the most X2 bytes in one packet
LIDAR_FLUSH_MS = 20        # send what came at least this often

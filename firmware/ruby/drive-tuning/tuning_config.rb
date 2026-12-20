# Parameters of drive-tuning that are not the controller's (those come from the host: see
# TunableDrive::DEFAULTS). The hardware is in the rover package; the Wi-Fi network in config.rb.

UDP_PORT = 5601        # not slam-bridge's 5600, so host/slam's bin/rover never drives this one
CMD_TIMEOUT_MS = 300   # brake when no command came for this long
LIDAR_CHUNK = 512      # the most X2 bytes in one packet
LIDAR_FLUSH_MS = 20    # send what came at least this often

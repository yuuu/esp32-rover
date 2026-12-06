# The rover's hardware in Ruby, shared by the Ruby projects (the Ruby side of
# firmware/c/components/rover): its pins and dimensions, the wheels and the BOOT button.
#
#   require "rover"         # rover_config, Drive (Motor, Encoder, Odometry) and Button
#   require "rover/lidar"   # the YDLIDAR X2's bytes from the UART
#   require "rover/link"    # the UDP link to the SLAM host (firmware/c/slam-bridge/main/protocol.h)
#
# The X2 and the link are separate requires because they pull in espinel's uart and Spinel's
# socket, which a project that does not use them should not carry.
require_relative "rover_config"
require_relative "drive"
require_relative "button"

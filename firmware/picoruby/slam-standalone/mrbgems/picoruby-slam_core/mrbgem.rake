MRuby::Gem::Specification.new('picoruby-slam_core') do |spec|
  spec.license = 'MIT'
  spec.author  = 'Yuhei Okazaki'
  spec.summary = "The esp32-rover's SLAM, X2 reader, planner, motor PWM and Wi-Fi access point in C"
  # src/*.c (the algorithms and the bindings) go into libmruby with its
  # flags; ports/esp32/*.c (the tasks, UART, LEDC, Wi-Fi) are compiled by
  # R2P2-ESP32's CMakeLists.txt with ESP-IDF.

  # The SLAM step and the planner are the rover's hot loops: speed over size
  # (R2P2 builds libmruby with -Os)
  spec.cc.flags << '-O2'
end

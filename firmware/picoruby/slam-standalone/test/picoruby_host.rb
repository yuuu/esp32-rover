# A PicoRuby (mruby VM) for this PC with picoruby-slam_core on its posix port,
# for test/replay.rb: the app's Ruby run by the VM the rover runs it with.
# test/replay.sh builds it in R2P2-ESP32's picoruby checkout (build/slam-standalone-host).
MRuby::Build.new("slam-standalone-host") do |conf|
  conf.toolchain :gcc

  conf.cc.defines << "MRB_TICK_UNIT=4"
  conf.cc.defines << "MRB_TIMESLICE_TICK_COUNT=3"
  conf.cc.defines << "PICORB_PLATFORM_POSIX"
  # Numbers as on the rover (xtensa-esp-picoruby.rb): 32-bit Integers in
  # word boxing, a Float a heap double (as word boxing keeps it on a 32-bit CPU)
  conf.cc.defines << "MRB_INT32"
  conf.cc.defines << "MRB_WORD_BOXING"
  conf.cc.defines << "MRB_WORDBOX_NO_INLINE_FLOAT"
  conf.cc.defines << "MRB_UTF8_STRING"

  conf.picoruby

  conf.gembox "mruby-posix"
  conf.gembox "minimum"
  conf.gembox "core"
  conf.gembox "stdlib"
  conf.gem gemdir: File.expand_path("../mrbgems/picoruby-slam_core", __dir__)
end

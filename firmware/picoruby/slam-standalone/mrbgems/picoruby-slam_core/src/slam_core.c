/* The gem's C: the algorithms, and the bindings of the VM it is built for */
#include "../include/slam_core.h"

#if defined(PICORB_VM_MRUBY)
#include "mruby/slam_core.c"
#elif defined(PICORB_VM_MRUBYC)
#error "picoruby-slam_core needs the mruby VM (R2P2-ESP32: rake picoruby:build)"
#endif

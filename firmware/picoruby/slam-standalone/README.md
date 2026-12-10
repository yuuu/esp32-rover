# picoruby/slam-standalone

[`ruby/slam-standalone`](../../ruby/slam-standalone/) on [PicoRuby](https://github.com/picoruby/picoruby)
([R2P2-ESP32](https://github.com/picoruby/R2P2-ESP32), the mruby VM): the rover shuttles between two
points with no PC, taught once over Wi-Fi. It is used the same way and talks to the same host
(`host/slam`'s `bin/rover`).

PicoRuby interprets its bytecode, where espinel compiles Ruby to C, so what has to be fast is in
C, in an mrbgem of this project (`mrbgems/picoruby-slam_core`), and the rest stays Ruby:

| | where | why |
|---|---|---|
| the X2's bytes, parsing, SLAM (match and map) | C, a task on core 1 | about 7 KB/s and a 360-point match every 120 ms: compiled Ruby took 80 ms of those 120 ms (`ruby/slam-bench`) |
| path planning (A*) | C, a task on core 1 | up to a few hundred ms (on a real room's map), so it runs beside the loop, not in it |
| motor PWM, the Wi-Fi access point, NVS | C (in the gem) | what PicoRuby's gems do not do: see below |
| wheel control, odometry, BOOT, the navigator (pure pursuit, stopping for obstacles), teaching, Wi-Fi packets | Ruby (`app/`), core 0 | 10 ms and 100 ms loops of a few Floats each |

The C does what the Ruby of `ruby/slam-standalone` does, to the bit: `test/compare.rb` feeds both
the same X2 bytes and odometry and checks every pose, the maps, and the paths.

**Status:** run on the rover lifted off the floor (2026-12-11), not yet on the floor. Boot,
teaching mode with the access point, and standalone with a test route (shuttling by odometry,
the wheels in the air) work; the timings are under [On the rover](#on-the-rover). Checked without
it too: the simulation (below), C against the Ruby to the bit, the app's Ruby on PicoRuby's VM
against CRuby, and a boot in QEMU.

## Use
As [`ruby/slam-standalone`](../../ruby/slam-standalone/#use): `WIFI_MODE` in `config.rb` (`:ap`, the
rover at `192.168.4.1`, or `:sta`), then

1. **Teach:** with no route stored the rover is the SLAM bridge: `bin/rover drive <address>` on the
   host from the start point, drive to the goal, press `g`. The host stores the route on the rover,
   brings it back and restarts it.
2. **Run:** with a route stored it starts shuttling 10 s after boot. BOOT stops and starts it;
   BOOT within those 10 s keeps it still.
3. **Teach again:** `bin/rover teach <address>`, or hold BOOT for 3 s and reset.

The route is in NVS (namespace `rover`, key `route`), so flashing the firmware or the files keeps
it. Every 3 s the console shows the SLAM and navigator state and how long the loop took at most,
every 30 s the memory left.

## How it runs
```
core 0  picoruby_task (Ruby)  main.rb's 10 ms loop: wheels (PCNT encoders, PI), BOOT, Wi-Fi
                              packets; the odometry to SlamCore.odometry; every 100 ms Brain:
                              the pose from SlamCore.current, the navigator, a command
core 1  slam_x2 (C, prio 6)   reads the X2's UART, parses it, and on each rotation places the
                              scan by the odometry (interpolated to its time) and runs SLAM
        slam_plan (C, prio 3) plans when the navigator asks; the navigator takes the path when
                              it is done and keeps to the old one meanwhile
```
Teaching reads the X2's bytes from the same task (raw, `SlamCore.lidar_read`) and sends them to
the host, as `ruby/slam-bridge` does.

What the gem does that PicoRuby's own gems do not (yet):
- **Motor PWM at 20 kHz.** picoruby-pwm runs LEDC at 14 bits, which tops out near 4.9 kHz, and
  sets the frequency again on every duty change. The gem uses its own LEDC timer at 10 bits.
- **The access point** (`WIFI_MODE = :ap`): picoruby-network joins networks only.
- **NVS**, for the route.

Differences from `ruby/slam-standalone`, besides the split above: the navigator does not take a
periodic replan that would turn the rover on the spot while its path is still clear. Where two
ways round something cost about the same, successive plans can pick each in turn, and the rover
turned back and forth between them for good (`sim/run.rb --seed 3`; host/slam's navigator does
the same there). It still replans at once when the way ahead is blocked.

| File | |
|---|---|
| `app/main.rb` | boot: teaching or standalone, and the loop of each |
| `app/brain.rb` | SLAM's pose and the navigator, with no hardware in it (`sim/run.rb` runs it in CRuby) |
| `app/navigator.rb` | shuttling: pure pursuit, turning on the spot, stopping for obstacles, plans asked of the planner task |
| `app/link.rb` | teaching's UDP packets (`c/slam-bridge/main/protocol.h`, with slam-standalone's `P`, `Q`, `F`, `B`) |
| `app/route.rb` | the route in NVS |
| `app/motor.rb`, `app/button.rb`, `app/fpose.rb` | the motors on the gem's PWM, BOOT, a Float pose |
| `app/standalone_config.rb` | the parameters |
| `app/config.example.rb` | the Wi-Fi settings: copy it to `app/config.rb` (ignored by git) |
| `mrbgems/picoruby-slam_core/` | the gem: `src/sc_*.c` the X2 parser, SLAM and planner (plain C); `src/mruby/slam_core.c` the `SlamCore` module; `ports/esp32/` the tasks, UART, LEDC, Wi-Fi and NVS; `ports/posix/` the same for a PC |
| `r2p2/` | the partition table and the sdkconfig additions |
| `bin/install` | puts all of it into an R2P2-ESP32 checkout |

`drive.rb`, `odometry.rb`, `encoder.rb` and `rover_config.rb` are
[`ruby/packages/rover`](../../ruby/packages/rover/)'s, copied in by `bin/install`.

## Building
In an [R2P2-ESP32](https://github.com/picoruby/R2P2-ESP32) checkout (`rake setup` done once):

```sh
cp app/config.example.rb app/config.rb   # set AP_SSID and AP_PASSWORD (or :sta and the network)
bin/install path/to/R2P2-ESP32
```

`bin/install` copies the gem to `<R2P2>/mrbgems/` and names it in
`components/picoruby-esp32/build_config/xtensa-esp-picoruby.rb`; puts `r2p2/partitions-rover.csv`
and `r2p2/sdkconfig.rover` in place; and compiles the Ruby (with the checkout's own `mrbc`) into
`storage/home/rover/*.mrb`, with a `storage/home/app.rb` that runs it at boot. It changes nothing
else; run it again after any change here. Then, in the R2P2 checkout, with this in `.env`:

```
SDKCONFIG_DEFAULTS=sdkconfig.defaults;sdkconfigs/usb_console;sdkconfigs/spiram;sdkconfigs/rover
USE_WIFI=1
PICORB_TASK_STACK_SIZE=32768
```

```sh
rake setup_esp32s3      # after changing .env (it makes sdkconfig anew)
rake picoruby:build     # the mruby VM: FemtoRuby (mruby/c) cannot take the gem
rake flash monitor
```

`sdkconfigs/rover` asks for the XIAO's 8 MB flash with a 4 MB app (R2P2's 2 MB is nearly full
with the gem and Wi-Fi), 240 MHz, `-O2`, Wi-Fi's buffers in PSRAM, and what makes the Ruby fast
enough: a 32 KB instruction cache, QIO flash and 80 MHz PSRAM. The VM runs from flash through the
cache with its heap in PSRAM, and with R2P2's 16 KB cache, DIO flash and 40 MHz PSRAM it was 3 to
10 times slower (on the rover: `Drive#tick` with the PI loop 4.8 ms against 1.1 ms, a method call
132 against 35 us, `format` 598 against 54 us); the 10 ms loop ran 20 to 38 ms at worst. The app partition comes
after `storage`, which stays at 0x210000: picoruby-littlefs uses that fixed offset rather than
looking the partition up. `rake flash` writes everything the first time (and whenever the files
change), never NVS.

`PICORB_TASK_STACK_SIZE` gives R2P2's VM task 32 KB of stack for its 8 KB. The app uses 7 to
9 KB of it, and past 8 KB the task wrote over the heap next to its stack with nothing to say so
(the next malloc found the heap broken, or a heap lock spun forever). `sdkconfigs/rover` also sets
a watchpoint at the end of every task's stack, so an overflow stops there with the task's name.
The console's memory line shows the VM stack never used so far.

The Ruby is compiled on the PC because R2P2 would compile each required `.rb` on the rover, deep
in the VM task's stack, and requires nested this deep overflowed it. Likewise
`bin/install` turns each `require_relative "x"` into `require "/home/rover/x"`: PicoRuby finds a
`require_relative`'s directory from the file name `mrbc` recorded, which is the PC's.

The rover does not move by itself after flashing: teaching drives only at the host's commands,
and with a route stored it waits 10 s, on the start point.

### On the rover
**Lift it** for the first run, and check the wheel directions as `CLAUDE.md` says. Measured
lifted, standalone with a test route, the access point up (the console's 3 s status lines):

| | |
|---|---|
| SLAM step (C, core 1) | 22 to 30 ms, 39 at most, of the X2's 120 ms; 0 bad packets |
| plan (C, core 1) | under 10 ms, 54 at most |
| navigator (Ruby, every 100 ms) | 8 to 11 ms |
| 10 ms loop | 10 to 20 ms at most; 0 to 12 passes in 300 over 10 ms (those with the navigator in them, or a GC step) |
| internal RAM | 136 KB free with SLAM and Wi-Fi; PSRAM 6.0 MB; Ruby heap 800 KB of 1 MB |

The wheel control takes the time each pass really took, so a late pass costs nothing worse than
a longer step. Lifted, the match score stayed under 0.25 even before the wheels turned, so SLAM
placed every scan by odometry; espinel's `ruby/slam-standalone` did the same lifted, and matched
on the floor. The floor run is still to do.

## Trying it without the robot
```sh
ruby sim/run.rb                      # Brain and the gem (as a CRuby extension) against host/slam's simulated rover
ruby sim/run.rb --obstacle           # and a box dropped on the way back
ruby sim/run.rb --plan-ms 500        # plans as late as from the planner task on a big map
ruby test/compare.rb --seconds 90    # the gem's C against ruby/slam-standalone's Ruby, to the bit
test/replay.sh path/to/R2P2-ESP32    # the app's Ruby on PicoRuby's VM (32-bit Integers as on the rover) against CRuby
```

`sim/run.rb` builds the gem as a CRuby extension (into `sim/ext/build/`) when its C has changed.
With the defaults: 4 legs in 120 s, 4 to 6 cm from each end, never closer than 18 cm to a wall.
Seeds 1 to 24, `--obstacle`, and plans 1 s late (`--plan-ms 1000`) all make 4 legs too. `test/replay.sh` builds a
PicoRuby for the PC with the gem (`test/picoruby_host.rb`, in the R2P2 checkout's
`components/picoruby-esp32/picoruby/build/slam-standalone-host`), records a `sim/run.rb` run and
runs `Brain` on PicoRuby with what it was given: every command must be the same.

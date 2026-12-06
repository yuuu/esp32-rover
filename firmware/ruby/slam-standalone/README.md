# ruby/slam-standalone

The rover shuttles between two points with no PC: [`host/slam`](../../../host/slam/)'s
SLAM, path planner and navigator run on the XIAO ESP32-S3 itself, in Ruby on
[espinel](https://github.com/yuuu/espinel). How they were made fast enough is in
[`ruby/slam-bench`](../slam-bench/).

## Use
The host reaches the rover over Wi-Fi in one of two ways, set by `WIFI_MODE` in `config.rb`:

- `:ap` (the default): the rover is an access point of its own. Join `AP_SSID` from the host
  (with `AP_PASSWORD`), and the rover is at `192.168.4.1`. No router is needed, so it works
  anywhere; the host is off its usual network while it is joined.
- `:sta`: the rover joins your network (`WIFI_SSID`, `WIFI_PASSWORD`), and its address comes
  from the router (it prints it at boot).

1. **Teach** (Wi-Fi, with the host). With no route stored the rover boots as the SLAM bridge of
   [`ruby/slam-bridge`](../slam-bridge/): run `bin/rover drive <rover address>` on the host
   with the rover on the start point (or press `h` there), drive it to the goal, and press `g`.
   That is all: the host sends the route (the goal as seen from the start) until the rover has
   stored it in its flash, drives it back to the start, turns it the way it faced there (in the
   simulation within 5 cm and 3°), and restarts it. `w`/`a`/`s`/`d` or space cancel the way back.
2. **Run** (no PC). With a route stored the rover boots standalone and **starts shuttling 10 s
   after boot**, so a reset or power-up on the start point (facing as when taught) runs it too.
   BOOT stops it and starts it again, and BOOT within those 10 s keeps it still. It plans around
   what its map shows, stops for anything close ahead and plans again, and waits 2 s at each end.
3. **Teach again.** `bin/rover teach <address>` forgets the route and restarts the rover into
   teaching. Without the PC: hold BOOT for 3 s while standalone, then reset it.

The map is built anew on every run, from the start point: the rover finds the goal only because
it starts where and how it was taught. Put it back the same way each time.

### From the host
Standalone, the rover still brings Wi-Fi up at boot and listens on the same UDP port, for these
only. With `:ap` the access point is up at once, and stays up: the host can join it at any
time. With `:sta` it tries to join the network for 8 s, within the 10 s before it starts (BOOT
is read only after that). In `host/slam`:

```sh
bin/rover status 192.168.4.1          # teaching or standalone, route stored, shuttling
bin/rover teach 192.168.4.1           # forget the route and restart into teaching
```

(With `:sta`, the address the rover printed in place of `192.168.4.1`.) In `bin/rover drive`,
`X` forgets the route. With `:sta`, if the rover did not find the network at boot, or loses it
later (it does not join again), only BOOT and the reset button control it.

## How it runs
```
core 0  main.rb        10 ms wheel control, BOOT, the X2's UART; every 20 ms the odometry and
                       the X2's bytes go to :sense; the commands from :command drive the wheels
                       (stopped when none came for 500 ms, or after BOOT)
core 1  tasks/slam.rb  Brain: parses the X2 (X2Parser), runs SLAM on each rotation
                       (IntSlam::Slam), plans (Planner) and follows the path (Navigator);
                       a command every 100 ms
```
The two are separate VMs (espinel's `Task`) and share nothing but the two queues. The
algorithms are host/slam's, with every per-point step in Integers and typed with inline RBS
(`#:` comments): a Float is a software double on the ESP32-S3.

| File | |
|---|---|
| `main.rb` | boot: teaching or standalone; the core 0 loop of each |
| `tasks/slam.rb` | the slam VM's loop |
| `brain.rb` | what the slam VM does, with no Task in it (`sim/run.rb` runs it in CRuby) |
| `slam/int_slam.rb` | the map, scan matcher and SLAM in Integers (from `ruby/slam-bench`). The files under `slam/` are the algorithms alone, with no project setting in them |
| `slam/x2_parser.rb` | the X2's packets into robot-frame points, in Integers, with lookup tables |
| `slam/planner.rb` | A* on the map in Integers, walls inflated by the rover's size |
| `slam/navigator.rb` | shuttling: pure pursuit, turning on the spot, stopping for obstacles |
| `sense.rb` | the messages between the VMs |
| `route.rb` | the route in the flash (espinel's `preferences` package) |
| `standalone_config.rb` | the parameters |
| `spin.toml` | the project, with the [`rover`](../packages/rover/) package (below) |
| `config.example.rb` | the Wi-Fi settings (the access point, or the network to join): copy it to `config.rb` (ignored by git) |
| `partitions.csv` | 8 MB flash with a 4 MB app |

From the rover package it takes `require "rover"` (the hardware, wheels and BOOT button),
`require "rover/lidar"` (the X2's bytes from the UART) and `require "rover/link"` (teaching's UDP
packets, with `P` (the route), `Q` (state), `F` (forget) and `B` (restart) on top of
ruby/slam-bridge's).

## Building
It needs espinel's main (its `task`, `preferences` and `pulse_counter` packages, `Machine.reset`,
`Network::WiFi::AccessPoint`,
and `spin.toml`'s path dependencies on Spinel's `-I`), with its image built from the Spinel commit
its `.spinel-version` names (`rake image` after checking that commit out: an image from an older
Spinel fails to build it), and in the espinel checkout's `sdkconfig` (generated, not in git):

```
CONFIG_SPIRAM=y
CONFIG_SPIRAM_MODE_OCT=y
CONFIG_SPIRAM_SPEED_80M=y
CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ_240=y
CONFIG_COMPILER_OPTIMIZATION_PERF=y
# CONFIG_ESPINEL_STACK_CHECK is not set
CONFIG_ESPTOOLPY_FLASHSIZE_8MB=y
CONFIG_PARTITION_TABLE_CUSTOM=y
CONFIG_PARTITION_TABLE_CUSTOM_FILENAME="build/partitions-8mb.csv"
CONFIG_SPIRAM_TRY_ALLOCATE_WIFI_LWIP=y
CONFIG_SPIRAM_MALLOC_ALWAYSINTERNAL=0
CONFIG_SPIRAM_MALLOC_RESERVE_INTERNAL=65536
```

Internal RAM is what runs short: FreeRTOS's stacks and Wi-Fi need it, and by default malloc puts
every block under 16 KB there, Ruby's objects included. With these settings Ruby's objects, the
map and Wi-Fi's buffers go to PSRAM and 64 KB is kept for what must be internal; standalone with
Wi-Fi then keeps 38 KB of internal RAM free (it prints it every 30 s), and the SLAM step stays at
71 to 86 ms. Without them Wi-Fi left 11 KB, and its driver aborted within seconds. The app outgrows espinel's 1.5 MB partition; the speed settings are what
`ruby/slam-bench` measured with. Copy `partitions.csv` to the espinel checkout's
`build/partitions-8mb.csv` (only that checkout is mounted for every build).

```sh
cp config.example.rb config.rb   # set AP_SSID and AP_PASSWORD (or WIFI_MODE = :sta and WIFI_SSID, WIFI_PASSWORD)

cd path/to/espinel
cp path/to/esp32-rover/firmware/ruby/slam-standalone/partitions.csv build/partitions-8mb.csv
bundle exec rake build PROJECT=path/to/esp32-rover/firmware/ruby/slam-standalone
bundle exec rake flash monitor PROJECT=path/to/esp32-rover/firmware/ruby/slam-standalone
```

The rover does not move by itself after flashing: teaching drives only at the host's commands,
and standalone waits for BOOT.

## Trying it without the robot
`sim/run.rb` runs `Brain` in CRuby against host/slam's simulated rover in its sample room,
faster than real time, with the messages main.rb would send:

```sh
ruby sim/run.rb                      # shuttle to (2.3, 1.5), around the box in the middle
ruby sim/run.rb --obstacle           # and a box dropped on the way back
```

It prints how close the rover really came to each end. With the defaults: 3 legs in 90 s,
4 to 6 cm from each end, never closer than 18 cm to a wall, the SLAM pose 9 mm from the truth;
with `--obstacle`, 4 legs in 110 s around the box. (host/slam's `bin/rover simulate --goal 2.3,1.5`
gives the same: 4.7 to 5.7 cm, 18 cm.)

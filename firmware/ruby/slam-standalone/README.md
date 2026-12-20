# ruby/slam-standalone

The rover shuttles between two points with no PC: [`host/slam`](../../../host/slam/)'s
SLAM, path planner and navigator run on the XIAO ESP32-S3 itself, in Ruby on
[espinel](https://github.com/yuuu/espinel). How they were made fast enough is in
[`ruby/slam-bench`](../slam-bench/).

## Use
Everything is done from a phone's (or a PC's) browser. The rover brings Wi-Fi up at boot in one of
two ways, set by `WIFI_MODE` in `config.rb`:

- `:ap` (the default): the rover is an access point of its own, `AP_SSID` (with `AP_PASSWORD`).
  Join it and **the page opens by itself**: the rover answers every DNS name with its own address
  and redirects every other page to its own, so the phone takes it for a Wi-Fi login page (a
  captive portal). If it does not open, browse to `http://192.168.4.1/`. No router is needed.
  - iPhone: the page opens in the login sheet. Leave it open while driving (or choose "Use
    Other Network"/"Cancel" → "Use Without Internet" and open the address in Safari): cancelling
    it outright may take the phone off the access point.
  - Android: tap the "Sign in to network" notification if the page does not come up, and keep
    the phone on the network when it says it has no Internet access.
- `:sta`: the rover joins your network (`WIFI_SSID`, `WIFI_PASSWORD`) and prints its address at boot:
  open `http://<that address>/`. There is no captive portal on someone else's network.

The page has a sketch of SLAM's map (walls dark, the floor it has seen light, sent every 2 s in
9 cm cells), the start (green), the goal (red), the rover (blue) and where it went,
arrows that drive the rover while held (0.15 m/s, 0.8 rad/s; it stops when the finger leaves or
no command came for 0.5 s), and three buttons:

| | |
|---|---|
| Reset start position | make where the rover is now the start (in the same map, no restart) and clear the goal from the flash |
| Set goal position | store where the rover is now (in the map) in the flash, as the goal |
| Start auto driving | shuttle between the start and the goal, waiting 2 s at each end, first to whichever is farther. While it drives (or counts down to it after boot) the button reads **Stop auto driving** and stops it |
| Calibrate for this floor | measure how the wheels behave on the floor the rover stands on and store it in the flash (below). While it runs the button above reads **Stop calibrating** |

Reset start position, Set goal position and Calibrate ask for a second tap ("Tap again to confirm"; Set
goal position only when it replaces a goal) instead of a dialog, which a phone's captive-portal sheet may not show, and say what they did
below the buttons. Pressing an arrow while the rover drives by itself takes over from it.

1. **Teach.** Drive the rover where the start should be and press Reset start position (or power
   it up there: it boots with the start where it stands). Join the access point, drive the rover to the goal with the arrows, and press Set
   goal position. Start auto driving then runs it at once, back to the start first.
2. **Run** (no phone needed). With a route stored the rover **starts shuttling 10 s after boot**, so
   a reset or power-up on the start point (facing as when taught) runs it. Stop auto driving, an
   arrow or BOOT within those 10 s keeps it still; BOOT stops and starts it. It plans around what
   its map shows, stops for anything close ahead and plans again.
3. **Teach again.** Reset start position where the new start should be (or hold BOOT for 3 s to
   clear the goal and keep the start), then drive to the new goal and set it.

The map is built anew on every boot, from where the rover is: **that place is the start**. The
flash keeps the goal as seen from the start, so the rover finds it only because it starts where and
how it was taught (where Reset start position was last pressed). Put it back the same way each time.

### Calibrating for the floor
A mat or a carpet holds the wheels far harder than a wooden floor: on one mat a wheel needed duty
0.3 to keep turning at the navigator's slow speeds, where the wheel control assumes none, and the
encoders counted 11% more than the rover really moved and turned (the tyres sink in). On the
defaults the rover is slow to start a turn there and goes on turning after it. Turning on the spot
also takes far more than driving straight, on any floor (the tyres scrub sideways and the caster
swings): 0.12 to 0.16 on a wooden floor, where driving straight needs next to nothing.

Put the rover where it will run, with 30 cm clear ahead and behind, wait for the map, and press
Calibrate for this floor (twice). In about 40 s it turns on the spot each way and drives about
16 cm ahead and back, measuring for each wheel and direction the duty that starts it turning on
the spot (static friction), the duty that keeps it turning there and the one that keeps it
driving straight (kinetic friction, beyond what the motor needs for the speed), then how far the
rover really turned and went by SLAM per what the encoders counted. The line below the buttons
says what it is doing and, at the end, what it found; the console prints it too. The flash keeps
it until the next calibration, and every boot runs on it (`CalibratedDrive`): each wheel's
feedforward is its friction on this floor, the turning and the straight one mixed as its target
is made of the turn and the forward speed (the breakaway duty in place of the turning one while
the wheel is still), on top of the target over `WHEEL_SPEED_AT_FULL_DUTY`, and the odometry and
the targets are scaled to what the rover really does. An arrow, Stop calibrating or BOOT stops it
and keeps the old calibration, and so does a measure out of bounds (the `CAL_*` settings in
`standalone_config.rb`). With no calibration stored the wheels run as the rover package's `Drive`
runs them. Calibrate again when the rover moves to another floor.

### The navigator's log
`/api/log` answers the last 60 s of the slam VM's reports as CSV, ten a second: the command, the
pose, the navigator's state, the point it steers for and how far off the heading, the paths it
has planned, the wheels' measured velocities, how old the report's pose is and the longest SLAM
step and navigator update behind it. With `WIFI_MODE = :sta` a PC on the same network can fetch
it (`curl http://<address>/api/log`). Fetch it while the rover is stopped or waiting at an end:
the 50 KB answer holds the 10 ms loop up while it goes out.

## How it runs
```
core 0  main.rb        10 ms wheel control, BOOT, the X2's UART, the page (Web) and the DNS
                       answers; every 20 ms the odometry, the mode, the start and the goal and the X2's bytes
                       go to :sense; the slam VM's reports on :command drive the wheels when it
                       drives (stopped when none came for 500 ms); a coarse map for the page
                       comes on :map every 2 s
core 1  tasks/slam.rb  Brain: parses the X2 (X2Parser), runs SLAM on each rotation
                       (IntSlam::Slam), plans (Planner) and follows the path (Navigator);
                       a report (command and pose) every 100 ms
```
The two are separate VMs (espinel's `Task`) and share nothing but the two queues. SLAM runs from
boot in every mode, so the pose the page shows, and the goal it stores, are SLAM's. The
algorithms are host/slam's, with every per-point step in Integers and typed with inline RBS
(`#:` comments): a Float is a software double on the ESP32-S3.

The web server is polled from the 10 ms loop and never waits (`IO.select` with no timeout before
every read); a request is one connection (`Connection: close`), and the page is small (6 KB) so
that it goes out in one write.

| File | |
|---|---|
| `main.rb` | boot, Wi-Fi, and the core 0 loop |
| `controller.rb` | the mode (by hand, shuttling, going home: `sim/run.rb --teach` uses it) and the page's API, with no hardware or socket in it |
| `web.rb` | `Web`, the HTTP server (the page and `/api/...`, the captive portal's redirect), and `Dns` |
| `page.rb` | the page, in one String |
| `tasks/slam.rb` | the slam VM's loop |
| `brain.rb` | what the slam VM does, with no Task in it (`sim/run.rb` runs it in CRuby) |
| `slam/int_slam.rb` | the map, scan matcher and SLAM in Integers (from `ruby/slam-bench`). The files under `slam/` are the algorithms alone, with no project setting in them |
| `slam/x2_parser.rb` | the X2's packets into robot-frame points, in Integers, with lookup tables |
| `slam/planner.rb` | A* on the map in Integers, walls inflated by the rover's size |
| `slam/navigator.rb` | shuttling and going home: pure pursuit, turning on the spot, stopping for obstacles; the last 15 cm straight at the point at 5 cm/s, stopping when it is no longer ahead |
| `sense.rb` | the messages between the VMs |
| `route.rb` | the route in the flash (espinel's `preferences` package) |
| `calibration.rb` | the floor's calibration (friction turning and straight, odometry scale) and its place in the flash |
| `calibrated_drive.rb` | `CalibratedDrive`, the rover package's `Drive` run on the calibration |
| `calibrator.rb` | `Calibrator`, the page's Calibrate: measures the floor (`sim/calibrate.rb` runs it in CRuby) |
| `standalone_config.rb` | the parameters |
| `spin.toml` | the project, with the [`rover`](../packages/rover/) package (below) |
| `config.example.rb` | the Wi-Fi settings (the access point, or the network to join): copy it to `config.rb` (ignored by git) |
| `partitions.csv` | 8 MB flash with a 4 MB app |
| `sdkconfig.defaults` | PSRAM, speed and the 8 MB flash over espinel's defaults (see Building) |

From the rover package it takes `require "rover"` (the hardware, wheels and BOOT button) and
`require "rover/lidar"` (the X2's bytes from the UART). It no longer talks to `host/slam` over UDP:
`bin/rover drive`, `status` and `teach` are for the other firmware.

## Building
With the `espinel` command (`gem install espinel`, 0.1.0 or later; see
[firmware/README.md](../../README.md)). `sdkconfig.defaults` here changes espinel's defaults
(the command applies it over them):

```
CONFIG_SPIRAM=y
CONFIG_SPIRAM_MODE_OCT=y
CONFIG_SPIRAM_SPEED_80M=y
CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ_240=y
CONFIG_COMPILER_OPTIMIZATION_PERF=y
# CONFIG_ESPINEL_STACK_CHECK is not set
CONFIG_ESPTOOLPY_FLASHSIZE_8MB=y
CONFIG_PARTITION_TABLE_CUSTOM=y
CONFIG_PARTITION_TABLE_CUSTOM_FILENAME="/project/partitions.csv"
CONFIG_SPIRAM_TRY_ALLOCATE_WIFI_LWIP=y
CONFIG_SPIRAM_MALLOC_ALWAYSINTERNAL=0
CONFIG_SPIRAM_MALLOC_RESERVE_INTERNAL=65536
```

Internal RAM is what runs short: FreeRTOS's stacks and Wi-Fi need it, and by default malloc puts
every block under 16 KB there, Ruby's objects included. With these settings Ruby's objects, the
map and Wi-Fi's buffers go to PSRAM and 64 KB is kept for what must be internal; standalone with
Wi-Fi then keeps 38 KB of internal RAM free (it prints it every 30 s), and the SLAM step stays at
71 to 86 ms. Without them Wi-Fi left 11 KB, and its driver aborted within seconds. The app outgrows espinel's 1.5 MB partition, so the table is
`partitions.csv` here (at `/project` in espinel's image, where the command mounts the project); the
speed settings are what `ruby/slam-bench` measured with. After changing `sdkconfig.defaults`,
remove `sdkconfig` and `build/` so the next build picks it up.

```sh
cp config.example.rb config.rb   # set AP_SSID and AP_PASSWORD (or WIFI_MODE = :sta and WIFI_SSID, WIFI_PASSWORD)
espinel build
espinel flash monitor
```

The rover does not move by itself after flashing with no route stored: only the page's arrows
drive it. With a route stored (in the flash, which flashing keeps) it starts shuttling 10 s after boot.

## Trying it without the robot
`sim/run.rb` runs `Brain` and `Controller` in CRuby against host/slam's simulated rover in its
sample room, faster than real time, with the messages main.rb would send:

```sh
ruby sim/run.rb                      # a route to (2.3, 1.5) stored: shuttle, around the box in the middle
ruby sim/run.rb --obstacle           # and a box dropped on the way back
ruby sim/run.rb --teach --seconds 150  # drive there with the arrows, set the goal, go home, shuttle
```

It prints how close the rover really came to each end. With the defaults: 4 legs in 105 s,
0.2 to 1.1 cm from each end, never closer than 19 cm to a wall, the SLAM pose 1 cm from the truth.
With `--teach` the goal is set 2 mm from where the rover really is, it comes home within 7 mm
and 1.6°, and shuttles 3 legs within 1.1 cm.

`sim/web.rb` serves the page against the simulated rover in real time, to try the page in a
desktop browser (no captive portal there):

```sh
ruby sim/web.rb                      # then open http://localhost:8080/
ruby sim/web.rb --route 2.3,1.5      # booted with a route stored: shuttles after 10 s
```

`sim/calibrate.rb` runs the calibration on the simulated motors of [`../sim`](../sim/) on a floor
with friction (more of it while turning on the spot: `--scrub`) and slip, SLAM's pose taken from
where the rover really is (0.15 s late), then turns on the spot and drives off, and drives 3 s
straight, with the package's `Drive` and with `CalibratedDrive`:

```sh
ruby sim/calibrate.rb --scrub 0.05                       # a mat: static 0.4, kinetic 0.3 (+0.05 on the spot), slip x0.9
ruby sim/calibrate.rb --static 0.03 --kinetic 0.02 --slip 1 --scrub 0.12  # a wooden floor
```

It measures what it was given in about 40 s. After a 2 s turn on the spot at 0.8 rad/s (92°),
`Drive` had turned 19° on the mat and 62° on the wooden floor and went on 62° and 29° after
driving off; `CalibratedDrive` turned 90° on both and went on 1.7°. Driving straight for 3 s it
went 0.436 m of 0.428 on both (`Drive` 0.348 m on the mat).

(host/slam's `bin/rover simulate --goal 2.3,1.5` stops 5 cm short instead: its navigator has no
final approach.)

# Firmware

Firmware projects, by language: `c/` for C on ESP-IDF, `ruby/` for Ruby on
[espinel](https://github.com/yuuu/espinel). Each project is a directory named for its purpose; a
project written in both languages has the same name in each. Add new projects the same way.

| Project | Language | What it does |
|---|---|---|
| [`c/square`](c/square/) | C (ESP-IDF v5.5) | Drives a 50 cm square by wheel odometry |
| [`ruby/square`](ruby/square/) | Ruby (espinel, ESP-IDF v6.1) | The same square run in Ruby |
| [`c/slam-bridge`](c/slam-bridge/) | C (ESP-IDF v5.5) | Streams odometry and LiDAR bytes to a SLAM host over Wi-Fi, drives at its commands |
| [`ruby/slam-bridge`](ruby/slam-bridge/) | Ruby (espinel, ESP-IDF v6.1) | The same SLAM bridge in Ruby |
| [`ruby/slam-standalone`](ruby/slam-standalone/) | Ruby (espinel, ESP-IDF v6.1) | Shuttles between two points with SLAM on the rover itself, no PC (taught from a phone's browser) |
| [`ruby/slam-bench`](ruby/slam-bench/) | Ruby (espinel, ESP-IDF v6.1) | Measures whether the host's SLAM can run on the rover itself (no driving) |
| [`ruby/drive-tuning`](ruby/drive-tuning/) | Ruby (espinel, ESP-IDF v6.1) | A test bench for the wheel control, driven over Wi-Fi by `host/drive-tuning` |

## Shared code
- `c/components/rover/` is an ESP-IDF component the C projects share: motors (`motor`), encoders
  (`encoder`), odometry (`odometry`), wheel speed control (`drive`), the BOOT button (`button`)
  and the wheel direction check (`check`). `include/rover_config.h` holds every hardware value:
  pins, wheel mapping and direction, dimensions, wheel control gains. C projects add it with
  `set(EXTRA_COMPONENT_DIRS ../components)`, and keep their own parameters in their own header.
- `ruby/packages/rover/` is the same for the Ruby projects, as a spin package (`spin.toml`).
  `rover_config.rb` mirrors `rover_config.h`: keep the two the same.
  - `require "rover"`: `rover_config`, `Motor`, `Encoder`, `Odometry`, `Drive` and `Button`.
  - `require "rover/lidar"`: `Lidar`, the YDLIDAR X2's bytes from the UART.
  - `require "rover/link"`: `Link`, the UDP packets of `c/slam-bridge/main/protocol.h`, with
    the packets of a standalone rover taught over UDP on top.

  A project names it in its own `spin.toml`, which espinel reads to put the package on Spinel's
  `-I`:

  ```toml
  [dependencies]
  rover = { path = "../packages/rover" }
  ```
- `ruby/sim/` runs the Ruby projects in CRuby without the board: `stubs/` stands in for espinel's
  `gpio`, `pwm`, `pulse_counter` and `preferences` packages with a simulated rover (on an ideal
  floor, or one with friction and slip: `SimWorld.floor`), and `setup.rb` puts the stubs
  and the packages on `$LOAD_PATH`. Each project's `sim/run.rb` starts from it.

## Building a C project
The project directories reach `../components`, so mount the whole `c/` directory:

```sh
cd firmware/c
docker run --rm -u $(id -u):$(id -g) -e HOME=/tmp -v "$PWD":/firmware -w /firmware/square \
  espressif/idf:v5.5.4 idf.py build
```

Flash with the esptool command printed at the end of the build (on macOS, Docker cannot reach USB
devices, so run esptool on the host).

## Building a Ruby project
With the `espinel` command (the [espinel gem](https://github.com/yuuu/espinel/tree/main/cli),
0.1.0 or later), which builds in espinel's release image (`ghcr.io/yuuu/espinel:<version>`,
pulled on first use) and flashes from the host. It needs Docker and Ruby, and no espinel or
Spinel checkout. Run it in the project's directory (or give `-C DIR`):

```sh
gem install espinel
cd firmware/ruby/square
espinel build           # an ESP32-S3 by default
espinel flash monitor   # with the rover attached over USB (--port P if there are several)
```

A build keeps `build/`, `sdkconfig` and a compiler cache (`.ccache/`) in the project, all
ignored by git. A project's `sdkconfig.defaults` (ruby/slam-standalone and ruby/slam-bench have
one: PSRAM, an 8 MB flash with their `partitions.csv`) is applied over espinel's; after changing
it, remove `sdkconfig` and `build/` so the next build picks it up. See each project's README for
what else it needs.

## Checking wheel direction
After changing the wiring, build `c/square` in check mode, which spins each wheel in turn and
prints its encoder counts:

```sh
cd firmware/c
docker run --rm -u $(id -u):$(id -g) -e HOME=/tmp -v "$PWD":/firmware -w /firmware/square \
  espressif/idf:v5.5.4 idf.py -B build_check -DCMAKE_C_FLAGS=-DROVER_CHECK_MODE=1 build
```

Then adjust `LEFT_IS_A`, `MOTOR_*_INVERT` and `ENC_*_INVERT` in
`c/components/rover/include/rover_config.h` (and `ruby/packages/rover/rover_config.rb`).

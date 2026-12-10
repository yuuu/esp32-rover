# Firmware

Firmware projects, by language: `c/` for C on ESP-IDF, `ruby/` for Ruby on
[espinel](https://github.com/yuuu/espinel), `picoruby/` for Ruby on
[PicoRuby](https://github.com/picoruby/R2P2-ESP32) (R2P2-ESP32). Each project is a directory named for its purpose; a
project written in both languages has the same name in each. Add new projects the same way.

| Project | Language | What it does |
|---|---|---|
| [`c/square`](c/square/) | C (ESP-IDF v5.5) | Drives a 50 cm square by wheel odometry |
| [`ruby/square`](ruby/square/) | Ruby (espinel, ESP-IDF v6.1) | The same square run in Ruby |
| [`c/slam-bridge`](c/slam-bridge/) | C (ESP-IDF v5.5) | Streams odometry and LiDAR bytes to a SLAM host over Wi-Fi, drives at its commands |
| [`ruby/slam-bridge`](ruby/slam-bridge/) | Ruby (espinel, ESP-IDF v6.1) | The same SLAM bridge in Ruby |
| [`ruby/slam-standalone`](ruby/slam-standalone/) | Ruby (espinel, ESP-IDF v6.1) | Shuttles between two points with SLAM on the rover itself, no PC (taught once over Wi-Fi) |
| [`picoruby/slam-standalone`](picoruby/slam-standalone/) | Ruby and C (PicoRuby, R2P2-ESP32) | The same standalone shuttle on PicoRuby's VM, with SLAM and planning in an mrbgem in C (not yet run on the rover) |
| [`ruby/slam-bench`](ruby/slam-bench/) | Ruby (espinel, ESP-IDF v6.1) | Measures whether the host's SLAM can run on the rover itself (no driving) |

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
    slam-standalone's packets on top.

  A project names it in its own `spin.toml`, which espinel reads to put the package on Spinel's
  `-I`:

  ```toml
  [dependencies]
  rover = { path = "../packages/rover" }
  ```
- `ruby/sim/` runs the Ruby projects in CRuby without the board: `stubs/` stands in for espinel's
  `gpio`, `pwm` and `pulse_counter` packages with a simulated rover, and `setup.rb` puts the stubs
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
From an espinel checkout that reads a project's `spin.toml` path dependencies
([yuuu/espinel#44](https://github.com/yuuu/espinel/pull/44)); see each project's README for what
else it needs:

```sh
cd path/to/espinel
bundle exec rake build PROJECT=path/to/esp32-rover/firmware/ruby/square
bundle exec rake flash monitor PROJECT=path/to/esp32-rover/firmware/ruby/square
```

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

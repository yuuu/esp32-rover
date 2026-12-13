# ruby/square

The [`c/square`](../../c/square/) run written in Ruby: it drives a square with 50 cm sides using
wheel odometry only, with the same structure (`motor`, `encoder`, `odometry`, `drive`, `button`)
and the same parameters. It runs on [espinel](https://github.com/yuuu/espinel), which compiles Ruby
ahead of time with Spinel into an ESP-IDF firmware.

| File | |
|---|---|
| `main.rb` | the square run (state machine, 10 ms control loop) |
| `square_config.rb` | the driving parameters, the same as `../../c/square/main/square_config.h` |
| `spin.toml` | the project, with the [`rover`](../packages/rover/) package (`require "rover"`: the hardware, motors, encoders, odometry, wheel control and BOOT button) |
| `sim/` | runs `main.rb` in CRuby against a simulated rover (no board needed) |

> ⚠️ Like `c/square`, the rover starts driving 3 s after reset. Lift it before flashing.

## Building
With the `espinel` command (`gem install espinel`; see [firmware/README.md](../../README.md)),
in this directory:

```sh
espinel build
espinel flash monitor
```

To check the wheel directions, set `CHECK_MODE = true` in `square_config.rb`.

## Trying it without the robot
`sim/run.rb` loads `main.rb` in CRuby with stand-ins for espinel's packages (`../sim/stubs/`, shared
with ruby/slam-bridge): the PWM pins drive simulated motors, the encoders count their wheels, and
`sleep` advances a simulated clock.
It presses the BOOT button after the given number of seconds and prints the true pose:

```sh
ruby sim/run.rb 22    # about one lap
```

Under espinel's QEMU (`espinel qemu`) the program starts and the control loop keeps its
10 ms period, but the BOOT button reads as pressed there (no pull-up), so the run stops at once.

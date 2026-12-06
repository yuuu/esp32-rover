# ruby/slam-bridge

The [`c/slam-bridge`](../../c/slam-bridge/) written in Ruby: it makes the rover a Wi-Fi sensor and
actuator node for a SLAM host ([`host/slam`](../../../host/slam/)), with the same packets and
parameters, so the host's `bin/rover drive` drives either. It runs on
[espinel](https://github.com/yuuu/espinel).

- Joins Wi-Fi and listens on UDP port 5600.
- Once a host sends it a packet, streams to that host:
  - wheel odometry (pose and measured velocities) every 20 ms;
  - the YDLIDAR X2's bytes as they come from its UART (GPIO44 / D7), unparsed, at least every 20 ms.
- Drives at the velocity `(v, w)` the host commands, within `MAX_SPEED` / `MAX_TURN_RATE` and
  the acceleration limits. With no command for 500 ms it stops: it never moves on its own.
- The BOOT button is an emergency stop; press it again to release.

| File | |
|---|---|
| `main.rb` | the bridge: one 10 ms loop for the wheel control, the packets and the X2's bytes |
| `bridge_config.rb` | the parameters, the same as `../../c/slam-bridge/main/bridge_config.h` |
| `config.example.rb` | the Wi-Fi network: copy it to `config.rb` (ignored by git) |
| `spin.toml` | the project, with the [`rover`](../packages/rover/) package |
| `sim/` | runs `main.rb` in CRuby against a simulated rover and X2 (no board needed) |

From the rover package it takes `require "rover"` (the hardware, wheels and BOOT button),
`require "rover/link"` (the UDP packets of `../../c/slam-bridge/main/protocol.h`) and
`require "rover/lidar"` (the X2's bytes from the UART), the same as ruby/slam-standalone.

## Differences from c/slam-bridge
- One loop instead of FreeRTOS tasks: the packets wait for the next 10 ms tick, and the X2's
  bytes for the next 20 ms flush (espinel's UART driver keeps 1 KB, about 150 ms of the X2).
- Spinel has no `recvfrom_nonblock`, so the link checks the socket with `IO.select` first.
- espinel's Wi-Fi keeps ESP-IDF's default power saving, which c/slam-bridge turns off; it can add
  some tens of ms to the commands and odometry.

## Building
The encoders need espinel's `pulse_counter` package, in espinel's main, and espinel must put
`spin.toml`'s path dependencies on Spinel's `-I`, as for ruby/square.

```sh
cp config.example.rb config.rb   # set WIFI_SSID and WIFI_PASSWORD in it

cd path/to/espinel
bundle exec rake build PROJECT=path/to/esp32-rover/firmware/ruby/slam-bridge
bundle exec rake flash monitor PROJECT=path/to/esp32-rover/firmware/ruby/slam-bridge
```

The console prints the address the rover got; give it to the host's `bin/rover drive`.

## Trying it without the robot
`sim/run.rb` loads `main.rb` in CRuby, in real time, with stand-ins for espinel's packages:
the simulated wheels of `../sim/stubs/` (shared with ruby/square), and on the UART (`sim/stubs/`)
an X2 that scans host/slam's sample room from the simulated pose. The UDP socket is CRuby's, so the host talks to it as to the rover:

```sh
ruby sim/run.rb &
cd ../../../host/slam && bin/rover drive 127.0.0.1 --auto --seconds 20
```

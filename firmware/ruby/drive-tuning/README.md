# ruby/drive-tuning

A test bench for the rover's wheel control, run over Wi-Fi from
[`host/drive-tuning`](../../../host/drive-tuning/)'s `bin/tune`, so tests on the floor need no
USB cable and every parameter can change without a new build. It runs on
[espinel](https://github.com/yuuu/espinel).

- Joins Wi-Fi and listens on UDP port 5601 (not slam-bridge's 5600, so `host/slam` never drives it).
- Once a host sends it a packet, streams to that host every 10 ms tick what the wheels did
  (target, measured speed, duty, encoder count and the odometry), and the YDLIDAR X2's bytes, for
  SLAM on the host to say where the rover really went.
- Drives by velocity `(v, w)` or by each motor's duty, as the host commands. Brakes when no command
  came for 300 ms: it never moves on its own. The BOOT button is an emergency stop (press again to
  release).
- The controller (`TunableDrive`) is the rover package's `Drive` with every number a parameter the
  host sets while it runs: gains, the speed per duty, the acceleration limits, a friction
  feedforward per wheel and direction (turning on the spot and driving straight apart, and a
  breakaway duty for a still wheel), and odometry scales. `main.rb` lists the packets.

| File | |
|---|---|
| `main.rb` | the bench: one 10 ms loop for the wheels, the packets and the X2's bytes |
| `tunable_drive.rb` | `TunableDrive` and its parameters (`host/drive-tuning/lib/drive_tuning/params.rb` names them) |
| `tuning_config.rb` | the port and the timeouts |
| `config.example.rb` | the Wi-Fi network: copy it to `config.rb` (ignored by git) |
| `sim/run.rb` | runs `main.rb` in CRuby against the simulated rover (with slam-bridge's network and X2 stubs) |

```sh
cp config.example.rb config.rb   # and set WIFI_SSID and WIFI_PASSWORD
espinel flash monitor            # prints the address it got
```

`ruby sim/run.rb [--floor STATIC,KINETIC,SLIP,SCRUB]` runs it on this machine instead (port
5601 on localhost; stop it before testing the rover, as it answers `bin/tune`'s broadcast too).

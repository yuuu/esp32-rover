# ruby/slam-bench

Checks on the XIAO ESP32-S3 itself whether [`host/slam`](../../../host/slam/)'s SLAM can
run on the rover in Ruby ([espinel](https://github.com/yuuu/espinel)), so the rover could drive
without a PC. Nothing is driven and nothing needs wiring: it prints its measurements to the console.

| # | Question | What it measures |
|---|---|---|
| 1 | Float is a `double`, and the ESP32-S3's FPU is single precision only: how slow is it? | ns per iteration of Integer and Float loops, `Math.cos`, an Array of Floats against `String#getbyte` |
| 2 | How much memory does a map take? | bytes per element of an Array of Float / Integer / true-false and of a byte String, and the host's 16 m map from them |
| 3 | Can a scan cross `Task::Queue`, which carries Strings only? | `pack` / `unpack("s<*")` of a 500-point scan, its size and time |
| 4 | How long does one scan match take? | host/slam's `ScanMatcher` as it is, `ByteMatcher` (the coarse search on a byte field), and `IntSlam` (Integers throughout): match, insert and a whole SLAM step |
| 5 | Does matching on one core leave a 10 ms control loop on the other on time? | how late the loop's ticks wake: alone, with the matching inline, with `tasks/slam.rb` matching on core 1 |

`pose.rb`, `grid_map.rb` and `scan_matcher.rb` are copies of host/slam's, unchanged.
`room.rb` scans a small simulated room, the same on every run and in every VM, so the map and
the scan to match need no sensor.

| File | |
|---|---|
| `main.rb` | the entry point: starts the slam task first, then runs 1 to 5 |
| `tasks/slam.rb` | the slam VM on core 1: builds the map, then runs an `IntSlam` step on every scan it is sent |
| `bench.rb` | 1, 3 and 4, which need nothing of espinel's |
| `byte_matcher.rb` | `ScanMatcher` with the coarse search on a byte field |
| `int_slam.rb` | `GridMap` and `ScanMatcher` in Integers, with inline RBS types: what the rover would run (kept as measured; ruby/slam-standalone's has grown from it) |
| `scan_codec.rb` | a scan as an int16 String |
| `room.rb`, `slam_setup.rb` | the room, its map and the scan to match |
| `partitions.csv` | 8 MB flash with a 4 MB app |
| `sdkconfig.defaults` | PSRAM, speed and the 8 MB flash over espinel's defaults (see Building) |
| `sim/host_bench.rb` | 1, 3 and 4 in CRuby on the PC, for comparison |

## Building
espinel's defaults have no PSRAM and a 1.5 MB app, and neither is enough here (see below), so
`sdkconfig.defaults` here changes them (the `espinel` command applies it over espinel's):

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
```

The middle three are for speed only: the run works without them (the host's matcher ran 1.5
times slower), but the results below were taken with them. The partition table is
`partitions.csv` here (at `/project` in espinel's image, where the command mounts the project).
The results below were taken with an espinel checkout (its `task-redesign` branch, before it was
merged), with the same settings in its `sdkconfig`.

With the `espinel` command (`gem install espinel`; see [firmware/README.md](../../README.md)), in
this directory:

```sh
espinel build
espinel flash monitor
```

The whole run takes a few minutes. `espinel qemu 600` runs it too, but QEMU's timings mean nothing.

## Results on the board (XIAO ESP32-S3, 2026-12-05)
One SLAM step (decode the scan from the queue, match it, insert it into a 16 m map) on core 1:

| | match | insert | step |
|---|---|---|---|
| host's `ScanMatcher` (Float), espinel's defaults (160 MHz, `-Og`, stack check) | 2650 ms | 515 ms | |
| the same at 240 MHz, `-O2`, no stack check | 1700 ms | 308 ms | |
| `IntSlam`, Integers but no type annotations | 345 ms | 98 ms | 450 to 560 ms |
| `IntSlam` with inline RBS types | 139 ms | 21 ms | 200 ms |
| `IntSlam` with flat arrays and byte offsets in the coarse search | **58 ms** | **18 ms** | **78 to 82 ms** |

The X2 turns every 120 ms, so the last keeps up: the slam task answered 82 of 83 scans in 10 s,
with the same pose as the host's matcher (3.7 to 4.6 mm, 0.00 degrees off). Meanwhile a 10 ms loop
on core 0 woke at most 0.20 ms late; the same steps inline in that loop made it up to 72 ms late.

What it took:
- **Float is the cost.** A double is done in software: a Float multiply-add takes about 620 ns,
  `Math.cos` 10.8 us, an Integer operation a few ns. Every per-point step must be Integer; a Float
  is fine once per candidate pose (its cos and sin).
- **Spinel must see the types.** Without the `#:` annotations the points and poses widened to boxed
  values (`--emit-types` lists every widened slot) and a score took 13 us a point. An Array of
  pairs is never typed, so a scan is two flat Integer arrays.
- **PSRAM is needed, and slower only for scattered reads** (a score takes 0.19 ms on a 16 m map in
  PSRAM, 0.175 ms on a 3 m map in internal RAM).
- Bytes per element: Array of Float 8.2, Integer 4.2, true/false 29.5, byte String 1.1. The host's
  16 m map (two Float arrays and one of true/false) would take 12.8 MB; `IntSlam`'s three byte
  fields take 0.86 MB.
- Without PSRAM, internal RAM has about 175 KB free, largest block 128 KB.
- With PSRAM, malloc still puts every block under 16 KB in internal RAM first, and Ruby's small
  objects use it up (0.2 KB left). FreeRTOS takes task stacks and queues from internal RAM only,
  so a task started late fails for its 32 KB stack: start tasks and queues first.
- `pack` / `unpack("s<*")` compile and carry a 500-point scan in 2 KB.
- PSRAM's driver and the second VM overflow espinel's 1.5 MB app partition.
- A busy loop keeps the IDLE task off its core, and the task watchdog prints warnings (harmless).

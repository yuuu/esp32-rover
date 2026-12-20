# host/drive-tuning

`bin/tune` runs tests on the rover running
[`firmware/ruby/drive-tuning`](../../firmware/ruby/drive-tuning/), over Wi-Fi, and checks them
against SLAM (`host/slam`'s, on the X2's bytes the rover streams). Plain Ruby, no gems.

```sh
bin/tune --host 192.168.x.y ping          # the address is kept in out/host afterwards
bin/tune ramp --spin --max 0.5 --rate 0.1 # duty up and down, on the spot: friction and speed per duty
bin/tune duty -0.4 0.4 --seconds 2        # hold duties: the speed they give
bin/tune set full_speed=0.85 f_turn=0.14 f_straight=0.14
bin/tune step 0.15 0 --seconds 1.5        # a velocity step: each wheel's speed, duty and settling
bin/tune turn 90                          # 90 deg by the encoders; how far SLAM says it turned
bin/tune straight 0.2                     # 20 cm by the encoders; how far by SLAM, and the heading
bin/tune turngo 90                        # turn, then drive off at once: how far it goes on turning
bin/tune reset                            # the defaults again
```

`set` keeps what it sets in `out/params.json` and every later command sends it first, so a
rover that rebooted gets it back. Every test writes each 10 ms tick to `out/<time>-<test>.csv`.
`lib/drive_tuning/cli.rb` has every command and option.

## What it found (2026-12-20)

| | wheels in the air | wooden floor | mat |
|---|---|---|---|
| speed per duty | 0.85 m/s | 0.85 | 0.85 |
| friction turning on the spot (duty) | 0.05 | 0.14 | 0.29 |
| friction driving straight | 0.05 | 0.14 | 0.25 |
| what SLAM says per what the encoders say | | 1.0 | 0.9 (distance and turn) |

The rover package assumed 0.60 m/s per duty and no friction (now 0.85). With no friction in
the feedforward the PI's integral carries it, and after a turn on the spot the wheel that does
not turn around keeps it while the other starts again from nothing: driving off right after a
90° turn, the rover went on turning 27° on the wooden floor and 38° on the mat. With the
friction above in the feedforward it went on 3° to 5°, and a turn reached its speed in 0.24 s
instead of 0.84 s. Clearing a wheel's integral when its target turns around (`flip=1`) then
makes no difference.

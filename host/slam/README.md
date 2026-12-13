# slam

A small 2D SLAM for the rover in plain Ruby (the standard library only), and a simulator to try
it without the hardware.

- `Session` decodes the rover's UDP packets ([protocol](../../firmware/c/slam-bridge/main/protocol.h)),
  keeps the odometry, and parses the YDLIDAR X2's byte stream into rotations.
- `Slam` matches each rotation against the map built so far (correlative scan matching on a
  likelihood field, then a hill climb), starting from where the odometry says the rover went,
  and grows a log-odds occupancy grid from the corrected pose. No loop closure yet.
- `Navigator` shuttles between two points on that map: `Planner` finds a path with A* over the
  grid with the walls inflated by the rover's size, the rover follows it (pure pursuit, turning on
  the spot when the path points well away), and it stops for anything close ahead and plans again
  with the latest scan as obstacles.
- `SimRover` stands in for the rover and the X2: it drives in a `World` of wall segments,
  its odometry drifts (a scale error on each wheel and noise), and it sends exactly the packets
  and X2 bytes the real ones would. The same `Session` and `Slam` run on its output.

Requires Ruby 3.1 or later (developed on 4.0); `rake` and `minitest` for the tests.

## Usage
Everything is one command, `bin/rover`, with subcommands (`bin/rover help` lists them, and
`bin/rover COMMAND --help` a command's options). They are in `lib/rover_slam/cli/`.

```sh
bin/rover simulate [--seconds 120]    # offline; writes out/map.png, prints odometry vs SLAM error
bin/rover simulate --goal 2.3,1.5 [--legs 4] [--obstacle]   # offline, shuttling instead of wandering
bin/rover fake [--port 5600]          # a simulated rover on UDP, in real time
bin/rover drive ADDRESS [--auto] [--goal X,Y]   # drive the rover (or the fake one) and map
bin/rover status ADDRESS              # standalone firmware taught over UDP: teaching or standalone, route stored, shuttling
bin/rover teach ADDRESS               # standalone firmware taught over UDP: forget the route and restart into teaching
rake test
```

`bin/rover drive` sends commands at 10 Hz (keys: w/s forward/back, a/d turn, space stop, q quit;
`--auto` wanders by itself), runs SLAM on every rotation and writes `out/map.png` every 5 s
(red: odometry, blue: SLAM). Against `bin/rover fake` it is the full loop over UDP without the hardware:

```sh
bin/rover fake &
bin/rover drive 127.0.0.1 --auto --seconds 60
```

## Going back and forth between two points
In `bin/rover drive`, the point where SLAM starts is the start point (`h` marks the current position
instead). Drive to the other end, press `g` to mark it as the goal, then `n`: the rover shuttles
between the two, waiting 2 s at each end. Space or `w/a/s/d` take over again. `--goal X,Y` (metres
in the map) sets the goal and sets off at once. The map shows the start (green), the goal (orange)
and the current path (purple). The points are kept only while `bin/rover drive` runs.

The rover drives at 0.15 m/s and turns at 0.8 rad/s at most, keeps its centre at least 7.5 cm from
anything it has seen (more where there is room), and stops for anything within 25 cm ahead. The
values are at the top of `lib/rover_slam/navigator.rb` and `planner.rb`. It only sees what is at
the X2's height, and nothing closer than 12 cm.

`bin/rover simulate --goal 2.3,1.5` (the box in the middle of the room is in the straight line) does 4
legs in about 105 s, ending within 6 cm of each end and never closer than 18 cm to a wall;
`--obstacle` drops a box on the way back and the rover goes the other way round.

## Simulation results
In `bin/rover simulate`'s 2-minute run (seeds 1 and 2), odometry ends about 1 m and 40° off and SLAM
within about 1 cm and 0.2°, at about 50 ms of CPU per rotation (the X2 turns at about 7 Hz).
The room is ideal (straight walls, no clutter or glass), so expect worse on a real floor.

## Before the first real run
- `LIDAR_ANGLE_OFFSET_DEG` in `lib/rover_slam/config.rb`: which way the X2's 0° faces on the
  rover. Put something straight ahead and check where it lands in the map.
- The X2's angles are taken as clockwise seen from above, as espinel's `examples/lidar` reads them.
- Scans are not corrected for the motion during a rotation; keep turns slow while mapping.

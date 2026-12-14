# frozen_string_literal: true

# ESP32 + LiDAR SLAM rover frame prototype (freecad-rb)
#
# Run:     ruby cad/frame.rb
# Output:  cad/frame.FCStd, cad/stl/*.stl
#
# Coordinates: X=forward, Y=left, Z=up, origin = on the floor directly below the midpoint of the axles
# Units: mm
require "freecad"

module RoverFrame
  P = FreeCAD::Part
  OUT_DIR = __dir__
  # STL angular deflection (rad) between facets along a curve. 0.1 is what FreeCAD's
  # Shape.tessellate used when the STLs were made with freecadcmd
  ANGLE = 0.1

  # -------------------------------------------------------------- Part dimensions
  # Tire FS90R-W: 60 dia (wheel 56 dia), width 8
  WHEEL_D = 60.0
  WHEEL_W = 8.0
  # Wheel (dimensioned from the shape of the distributed STL). Printed in one piece with the hub
  WHEEL_RIM_D = 50.0        # rim outer dia (both edges)
  WHEEL_RIM_IN_D = 47.0     # rim inner dia
  WHEEL_BEAD_D = 56.0       # tire seat at the middle of the width
  WHEEL_BEAD_W = 4.0
  WHEEL_BOSS_D = 20.0       # center disk
  WHEEL_BORE_D = 3.3        # center hole
  WHEEL_SPOKE_W = 6.0
  WHEEL_SPOKES = 6
  HUB_D = 9.0               # boss on the inner side of the wheel
  HUB_L = 3.0
  BORE_CLR = 0.33           # D-cut bore clearance (diameter and flat). TestFit_Bore: 0.3 was tight, 0.35 was just right
  GB_BOSS_D = 4.0           # bearing boss on the gearbox face (length is estimated)
  GB_BOSS_L = 1.0
  # Motor MG12A06E-060310-50 (N20 compatible)
  # Gearbox width (X), height (Z), length (Y). In the orientation where the encoder board clears
  # the cradle, the 12mm side is horizontal (confirmed by a test print)
  GB_W = 12.0
  GB_H = 10.0
  GB_L = 9.0
  CAN_D = 12.2              # motor + encoder
  CAN_L = 22.0
  CAN_H = 10.0              # the can is flat top and bottom (Z), height 10 (same orientation as the gearbox 10mm side)
  SHAFT_D = 3.0
  SHAFT_FLAT = 2.5
  SHAFT_L = 10.0
  GB_CLR = 0.3              # gearbox pocket clearance
  GB_POCKET_WALL = 2.0      # pocket side wall thickness
  GB_POCKET_TOP = 33.0      # top Z of the pocket side walls (gearbox top is 36)
  # Positions of the cable-tie slots holding the can (distance from the gearbox rear end). The rear
  # ~7mm of the can is the encoder, and a slot there is unusable (16 hit the encoder on the real part)
  TIE_SLOT_OFFSETS = [6.0, 12.0].freeze
  # PCB pcb/main (main board): 60x60, M3 holes at 50mm pitch
  PCB_SIZE = 60.0
  PCB_HOLE_PITCH = 50.0
  PCB_T = 1.6
  # Battery box BH-363-1B (6x AA back to back, 9V-type snap, no lid or switch)
  BAT_L = 58.0              # along the cells (Y)
  BAT_W = 45.0              # X
  BAT_H = 29.0              # two layers (measured height; datasheet says 28)
  BAT_SNAP = 2.4            # snap protrusion (+Y end face)
  # LiDAR YDLIDAR X2: 96 x 60.5 x 50.3 (datasheet FIG1/FIG2, Marutsu YDLIDAR_X2.pdf)
  # The rotation center is at the origin with the motor side facing +X (forward) -> scan 0 deg is forward
  LIDAR_L = 96.0
  LIDAR_W = 60.5
  LIDAR_H = 50.3
  LIDAR_HEAD_D = 60.5
  LIDAR_HOLES = [[-35.3, 0.0], [36.0, 18.0], [36.0, -18.0]].freeze   # positions of the 3 legs (standoffs)
  LIDAR_HOLE_D = 3.4        # M3 clearance hole (the datasheet gives no screw size; fastened with M3)
  LIDAR_PAD_D = 8.0         # pads under the legs (clearance for the bottom motor)
  LIDAR_PAD_H = 2.0
  LIDAR_MOTOR_GAP = 2.5     # from the leg bottom to the LiDAR motor bottom (50.3 - 47.8)
  LIDAR_LASER_Z = LIDAR_H - 7.9   # from the leg bottom to the laser center

  # -------------------------------------------------------------- Frame dimensions
  BODY_D = 130.0            # round deck diameter
  PLATE_T = 3.0
  BASE_Z = 10.0             # ground clearance of the base bottom
  AXLE_Z = WHEEL_D / 2      # axle height 30
  GB_FRONT = 38.5           # Y of the gearbox face (the shaft sticks out about 9mm from here)
  WHEEL_GAP = 0.5           # gap between the gearbox face and the hub
  WHEEL_Y = GB_FRONT + WHEEL_GAP + HUB_L + WHEEL_W / 2   # Y of the wheel center plane (=46)
  # The battery slides out rearward with the mid deck attached. To clear the rear wall, the mid
  # deck bottom is at battery top + rear wall height + lift margin
  BAT_REAR_WALL_H = 3.0     # rear wall height (just enough to keep the battery from sliding off)
  BAT_LIFT_CLR = 1.0
  MOTOR_CABLE_CLR = 5.0     # added on top of the above; keeps the motor cable connectors clear of the mid deck
  MID_Z = BASE_Z + PLATE_T + BAT_H + BAT_REAR_WALL_H + BAT_LIFT_CLR + MOTOR_CABLE_CLR   # mid deck bottom (=51)
  # Cable notch (rear). It is open to the outer edge, so cables go in from the side without unplugging
  CABLE_NOTCH_W = 10.0
  MID_NOTCH_X = -36.0       # X of the inner end of the mid deck notch
  TOP_NOTCH_X = -48.0       # X of the inner end of the top deck notch
  PCB_STANDOFF = 5.0
  PCB_CLEAR = 25.0          # component clearance above the PCB
  TOP_Z = MID_Z + PLATE_T + PCB_STANDOFF + PCB_T + PCB_CLEAR   # top deck bottom
  BALL_D = 11.7             # plastic caster ball (a 1/2" steel ball was not available)
  CASTER_X = 45.0
  # The caster ball is held by a separate holder pressed against the base from below and fastened
  # with M3 countersunk screws from above. This keeps the base bottom flat so it needs no supports
  BALL_CLR = 0.4            # ball clearance in the holder (radius). 0.2 was too tight to roll
  # How far the ball is raised off the floor in the model. With the ball at floor level the tires
  # floated 1-2mm (on the real part). The limit is the ball top reaching the base top (Z=13),
  # since the rear caster is directly under the battery
  CASTER_RAISE = 1.0
  BALL_Z = BALL_D / 2 + CASTER_RAISE   # ball center under load
  CASTER_LIP = 0.5          # retaining lip at the holder's lower opening (per side)
  # Holder bottom (ground clearance): the height where the lower opening equals ball dia - 2*CASTER_LIP (about 3.6)
  CASTER_Z0 = BALL_Z - Math.sqrt(((BALL_D / 2) + BALL_CLR)**2 - ((BALL_D / 2) - CASTER_LIP)**2)
  CASTER_CHAMFER = 1.0      # chamfer on the outer edge of the holder bottom (floor side); marks which side is which
  CASTER_R = 13.0           # holder radius
  CASTER_SCREW_Y = 9.5      # holder screw position (+-Y)
  # The ball bears on the edge of the hole in the base. The edge height is chosen first, and the
  # hole diameter is the ball's cross-section diameter at that height
  CASTER_SEAT_Z = BASE_Z + 0.5
  CASTER_SEAT_D = 2 * Math.sqrt((BALL_D / 2)**2 - (CASTER_SEAT_Z - BALL_Z)**2)
  M3_CSK_D = 6.4            # countersink diameter for an M3 flat head (head 6 dia, 90 deg)
  POST_D = 8.0              # mid -> top deck posts
  BASE_POST_D = 8.0         # base -> mid deck posts
  POST_FLARE = 3.0          # conical reinforcement at the post root (radial and height)
  SELF_TAP_M3 = 2.6         # M3 self-tapping pilot hole
  M3_CLR = 3.4
  BASE_POSTS = [1, -1].product([1, -1]).map { |sx, sy| [sx * 40.0, sy * 42.0] }.freeze
  MID_POSTS = [1, -1].product([1, -1]).map { |sx, sy| [sx * 50.0, sy * 25.0] }.freeze
  # Battery: lying at the rear (cells along Y). Leaves a gap for the cable ties between its front and the motor cradles
  BAT_X_FRONT = -10.5       # battery front X
  BAT_Y0 = -32.2            # battery -Y end face (the snap is on the +Y side)
  BAT_CLR = 0.5
  TRAY_WALL = 1.5
  TRAY_H = 8.0              # height of the -Y end wall
  # Lightening holes in the base (shorter print time). [center X, center Y, length X, length Y, corner R],
  # mirrored in Y. Keep at least 3mm from surrounding features (motor cradles, cable holes, caster
  # holders, post flares, battery strap slots)
  BASE_LIGHTEN = [
    [21.0, 21.0, 18.0, 22.0, 4.0],     # front (between the motor cradle and the cable hole)
    [49.0, 25.0, 12.0, 12.0, 6.0],     # front outer (between the post and the caster)
    [-21.5, 13.0, 15.0, 17.0, 4.0],    # under the battery (front)
    [-44.5, 21.0, 17.0, 8.0, 3.0],     # under the battery (rear corner)
  ].freeze
  # Basket for a small payload box (separate part, no screws). C-clips snap onto the two front
  # mid -> top deck posts; the decks above and below keep them from sliding up or down. Mounted at
  # the front because the battery already puts the center of gravity behind the axle (the posts
  # are symmetric, so it also fits on the rear posts turned around)
  CLIP_CLR = 0.3            # bore clearance on the post (diameter)
  CLIP_WALL = 2.2
  CLIP_OPEN = 7.0           # mouth width; on the 8 dia post each tip springs 0.5
  CLIP_LEAD = 1.0           # lead-in chamfer at the mouth
  CLIP_Z0 = MID_Z + PLATE_T + POST_FLARE + 0.5   # above the post flare
  CLIP_Z1 = TOP_Z - 0.3                          # just under the top deck
  CLIP_ARM_W = 4.0
  BASKET_X0 = BODY_D / 2 + 0.5            # rear face of the basket (just in front of the deck edge)
  BASKET_WALL = 2.0
  BASKET_FLOOR_T = 2.0
  BASKET_OUT_W = 2 * (WHEEL_Y + WHEEL_W / 2)   # no wider than the tires (=100)
  BASKET_IN_L = 70.0        # inside length (X). Longer moves the load further out (see LOAD_MASS_MAX)
  BASKET_Z0 = 30.0          # floor bottom (ground clearance of the overhang)
  BASKET_WALL_H = 30.0      # wall height above the floor
  BASKET_CORNER_R = 4.0
  LOAD_LASER_CLR = 10.0     # the load must stay this far below the scan plane
  # Payload limit: keeps the combined center of gravity within about half of the axle-to-caster
  # distance, so the wheels still carry about half the weight
  LOAD_MASS_MAX = 150       # g
  # Flashing stand (separate part, a tool rather than part of the rover). The base rests on a
  # ladder frame of walls with the tires hanging free, and the caster holders drop into pockets
  # that keep the rover from sliding off. The walls stay between the tires, so it fits either way round
  STAND_TIRE_CLR = 10.0     # tire bottom to the stand floor top
  STAND_FLOOR_T = 3.0
  STAND_WALL = 3.0
  STAND_HALF_W = 32.0       # outer Y of the side walls (the tire inner faces are at Y=+-39)
  STAND_POCKET_CLR = 1.0    # caster holder clearance in its pocket (per side)
  STAND_Z0 = -(STAND_TIRE_CLR + STAND_FLOOR_T)   # stand bottom in assembly coords (top = BASE_Z)

  module_function

  def box(lx, ly, lz, cx = 0, cy = 0, z0 = 0)
    P.box(lx, ly, lz, at: [cx - lx / 2.0, cy - ly / 2.0, z0])
  end

  def cyl(r, h, x = 0, y = 0, z = 0, d = [0, 0, 1])
    P.cylinder(r, h, at: [x, y, z], dir: d)
  end

  def rounded_slot(length, width, h, cx, cy, z0, along_x: true)
    r = width / 2.0
    s = (length - width) / 2.0
    sh = if along_x
           box(length - width, width, h, cx, cy, z0)
             .fuse(cyl(r, h, cx - s, cy, z0), cyl(r, h, cx + s, cy, z0))
         else
           box(width, length - width, h, cx, cy, z0)
             .fuse(cyl(r, h, cx, cy - s, z0), cyl(r, h, cx, cy + s, z0))
         end
    sh.remove_splitter
  end

  def rounded_rect(lx, ly, r, h, cx, cy, z0)
    # rectangular prism with corners rounded to radius r
    sh = cyl(r, h, cx - lx / 2.0 + r, cy - ly / 2.0 + r, z0).fuse(
      cyl(r, h, cx + lx / 2.0 - r, cy - ly / 2.0 + r, z0),
      cyl(r, h, cx - lx / 2.0 + r, cy + ly / 2.0 - r, z0),
      cyl(r, h, cx + lx / 2.0 - r, cy + ly / 2.0 - r, z0)
    )
    sh = sh.fuse(box(lx - 2 * r, ly, h, cx, cy, z0)) if lx > 2 * r
    sh = sh.fuse(box(lx, ly - 2 * r, h, cx, cy, z0)) if ly > 2 * r
    sh.remove_splitter
  end

  def cable_notch(x_in, z0)
    # notch open from the rear edge to X=x_in (inner end rounded)
    x_out = -BODY_D / 2 - 5
    rounded_slot(x_in - x_out, CABLE_NOTCH_W, PLATE_T + 2, (x_in + x_out) / 2.0, 0, z0 - 1)
  end

  def disk(z0) = cyl(BODY_D / 2, PLATE_T, 0, 0, z0)

  def flared_post(d, h, x, y, z1)
    # post with a conical flare at the root (harder to snap).
    # Where the flare reaches the outer edge (R65), it is trimmed 1mm inside the edge
    r = d / 2.0
    flare = P.cone(r + POST_FLARE, r, POST_FLARE, at: [x, y, z1 - 0.01])
             .common(cyl(BODY_D / 2 - 1, POST_FLARE + 1, 0, 0, z1 - 0.5))
    cyl(r, h, x, y, z1).fuse(flare)
  end

  # ============================================================== Base plate
  def make_base
    z0 = BASE_Z
    z1 = BASE_Z + PLATE_T
    p = disk(z0)
    adds = []
    cuts = []

    # --- Motor mounts (mirrored left/right)
    [1, -1].each do |s|
      # The motor drops in from above: gearbox into the pocket, can into the saddle.
      # There is no wall on the shaft side (so the shaft goes deeper into the wheel)
      gb_len = GB_L + GB_CLR                  # pocket length (Y)
      y_gb_rear = GB_FRONT - gb_len            # gearbox rear end = can saddle front end
      # Gearbox pocket (open top, side walls GB_POCKET_WALL)
      pw = GB_W + GB_CLR + 2 * GB_POCKET_WALL
      adds << box(pw, gb_len, GB_POCKET_TOP - z1, 0, s * (GB_FRONT - gb_len / 2), z1)
      cuts << box(GB_W + GB_CLR, gb_len + 0.02, 20, 0, s * (GB_FRONT - gb_len / 2), AXLE_Z - GB_H / 2)
      # Can saddle (can 12.2 dia +0.4, floor at the can's flat bottom +0.2). Its front face
      # catches the lower edge of the gearbox and stops it from moving back
      y_c = s * (y_gb_rear - CAN_L / 2)
      adds << box(16, CAN_L, AXLE_Z - z1, 0, y_c, z1)
      cuts << cyl((CAN_D + 0.4) / 2, CAN_L + 2, 0, s * (GB_FRONT - GB_L), AXLE_Z, [0, -s, 0]).common(
        box(CAN_D + 2, 2 * (CAN_L + 2), CAN_H + 0.4, 0, s * (GB_FRONT - GB_L), AXLE_Z - CAN_H / 2 - 0.2)
      )
      # Cable-tie slots (3 x 1.8)
      TIE_SLOT_OFFSETS.each do |d|
        ty = y_gb_rear - d
        cuts << box(16 + 2, 3, 1.8, 0, s * ty, AXLE_Z - 9)
      end
      # Wheel clearance (through the plate)
      cuts << box(56, WHEEL_W + 5, PLATE_T + 2, 0, s * WHEEL_Y, z0 - 1)
    end

    # --- Battery holder (rear)
    bx1 = BAT_X_FRONT
    bx0 = bx1 - BAT_W
    bcx = (bx0 + bx1) / 2
    by0 = BAT_Y0
    by1 = BAT_Y0 + BAT_L
    # Rear wall (low; the battery is lifted and slid out rearward with the mid deck attached)
    adds << box(TRAY_WALL, 50, BAT_REAR_WALL_H, bx0 - BAT_CLR - TRAY_WALL / 2, (by0 + by1) / 2, z1)
    # -Y end wall (ends only; the strap passes through the middle)
    wy = by0 - BAT_CLR - TRAY_WALL / 2
    [[bx1 - 5.5, bx1], [bx0 + 1.5, bx0 + 6.5]].each do |xa, xb|
      adds << box(xb - xa, TRAY_WALL, TRAY_H, (xa + xb) / 2, wy, z1)
    end
    # Front stopper (between the left and right motor cradles)
    adds << box(1.5, 8, 6, bx1 + BAT_CLR + 0.75, 0, z1)
    # Hook-and-loop strap slots (the strap wraps the battery along Y). The +Y one is past the snap;
    # the -Y one sits right under the end wall to stay clear of the post
    [by0 - BAT_CLR - TRAY_WALL - 0.5, by1 + BAT_SNAP + 1.5].each do |sy|
      cuts << rounded_slot(20, 3, PLATE_T + 2, bcx, sy, z0 - 1)
    end

    # --- Posts (base -> mid deck)
    BASE_POSTS.each do |x, y|
      adds << flared_post(BASE_POST_D, MID_Z - z1, x, y, z1)
      cuts << cyl(SELF_TAP_M3 / 2, 12, x, y, MID_Z - 11)
    end

    # --- Casters: ball seat + countersunk screw holes for the holder (flat bottom)
    [CASTER_X, -CASTER_X].each do |cx|
      cuts << P.sphere(BALL_D / 2, at: [cx, 0, BALL_Z])
      cuts << cyl(CASTER_SEAT_D / 2, PLATE_T + 2, cx, 0, z0 - 1)
      [1, -1].each do |sy|
        cuts << cyl(M3_CLR / 2, PLATE_T + 2, cx, sy * CASTER_SCREW_Y, z0 - 1)
        hd = (M3_CSK_D - M3_CLR) / 2
        cuts << P.cone(M3_CLR / 2, M3_CSK_D / 2 + 0.5, hd + 0.5, at: [cx, sy * CASTER_SCREW_Y, z1 - hd])
      end
    end

    # --- Cable hole / lightening
    cuts << rounded_slot(24, 10, PLATE_T + 2, 22, 0, z0 - 1)
    BASE_LIGHTEN.each do |lcx, lcy, llx, lly, lr|
      [1, -1].each do |sy|
        cuts << rounded_rect(llx, lly, lr, PLATE_T + 2, lcx, sy * lcy, z0 - 1)
      end
    end

    p.fuse(adds).cut(cuts).remove_splitter
  end

  # ============================================================== Caster holder (separate part)
  def make_caster(cx)
    # Disk pressed against the base bottom. The ball goes in from above and is retained by the
    # lower edge (below its equator). The outer edge on the floor side is chamfered so the two
    # sides can be told apart
    z1 = BASE_Z
    c = CASTER_CHAMFER
    h = cyl(CASTER_R, z1 - CASTER_Z0 - c, cx, 0, CASTER_Z0 + c)
        .fuse(P.cone(CASTER_R - c, CASTER_R, c, at: [cx, 0, CASTER_Z0]))
    rb = BALL_D / 2 + BALL_CLR
    cuts = [P.sphere(rb, at: [cx, 0, BALL_Z]),
            cyl(rb, z1 - BALL_Z + 1, cx, 0, BALL_Z)]
    [1, -1].each do |sy|
      cuts << cyl(SELF_TAP_M3 / 2, z1 - CASTER_Z0 + 2, cx, sy * CASTER_SCREW_Y, CASTER_Z0 - 1)
    end
    h.cut(cuts).remove_splitter
  end

  # ============================================================== Flashing stand (separate tool)
  def make_stand
    # Built in assembly coordinates: the wall tops touch the base bottom (Z=BASE_Z)
    z_f = STAND_Z0 + STAND_FLOOR_T          # floor top
    h = BASE_Z - z_f                        # wall height
    w = STAND_WALL
    hw = STAND_HALF_W
    floor = cyl(BODY_D / 2, STAND_FLOOR_T, 0, 0, STAND_Z0)
    walls = [1, -1].map { |sy| box(BODY_D, w, h, 0, sy * (hw - w / 2), z_f) }   # side walls
    walls << box(w, 2 * hw, h, 0, 0, z_f)                                         # middle rib
    px = CASTER_R + STAND_POCKET_CLR        # pocket half size around each caster holder
    [1, -1].each do |sx|
      cx = sx * CASTER_X
      [cx - sx * (px + w / 2), cx + sx * (px + w / 2)].each do |x|              # inner and end walls
        walls << box(w, 2 * hw, h, x, 0, z_f)
      end
      [1, -1].each do |sy|                                                      # pocket side walls
        walls << box(2 * (px + w), w, h, cx, sy * (px + w / 2), z_f)
      end
    end
    # Keep the walls inside the deck outline (the corners would stick out past the rover)
    frame = walls[0].fuse(walls[1..]).common(cyl(BODY_D / 2 - 2, h, 0, 0, z_f))
    # Lightening windows in the floor: inside each cell of the frame, and outside the side walls
    # (the full-diameter floor is only there to keep the stand from tipping over)
    m = STAND_FLOOR_T
    zc = STAND_Z0 - 1
    hc = STAND_FLOOR_T + 2
    x_in = CASTER_X - px - w                 # inner face of the pocket's inner wall
    cuts = []
    [1, -1].each do |sx|
      x0 = w / 2 + m                         # cell between the middle rib and the pocket
      x1 = x_in - m
      cuts << rounded_rect(x1 - x0, 2 * (hw - w - m), 3, hc, sx * (x0 + x1) / 2, 0, zc)
      cuts << rounded_rect(2 * (px - m), 2 * (px - m), 3, hc, sx * CASTER_X, 0, zc)
      [1, -1].each do |sy|                   # outside the side walls, split by a bar at X=0
        y0 = hw + m
        y1 = BODY_D / 2 - 5
        win = box(y1, y1 - y0, hc, sx * (y1 / 2 + m), sy * (y0 + y1) / 2, zc)
        cuts << win.common(cyl(y1, hc, 0, 0, zc))
      end
    end
    floor.cut(cuts).fuse(frame).remove_splitter
  end

  # ============================================================== Mid deck (PCB)
  def make_mid
    z0 = MID_Z
    z1 = MID_Z + PLATE_T
    p = disk(z0)
    adds = []
    cuts = []
    # Wheel clearance (open to the outer edge)
    [1, -1].each { |s| cuts << box(70, 40, PLATE_T + 2, 0, s * (WHEEL_Y + 13), z0 - 1) }
    # Holes onto the base posts (M3, no counterbore)
    BASE_POSTS.each { |x, y| cuts << cyl(M3_CLR / 2, PLATE_T + 2, x, y, z0 - 1) }
    # PCB standoffs
    h = PCB_HOLE_PITCH / 2
    [h, -h].product([h, -h]).each do |x, y|
      adds << cyl(3.5, PCB_STANDOFF, x, y, z1)
      cuts << cyl(SELF_TAP_M3 / 2, PCB_STANDOFF + PLATE_T + 2, x, y, z0 - 1)
    end
    # Posts to the top deck
    MID_POSTS.each do |x, y|
      adds << flared_post(POST_D, TOP_Z - z1, x, y, z1)
      cuts << cyl(SELF_TAP_M3 / 2, 12, x, y, TOP_Z - 11)
    end
    # Cable holes (motor wires left/right, center); battery wires go through the rear notch
    [1, -1].each { |s| cuts << rounded_slot(20, 8, PLATE_T + 2, 0, s * 38, z0 - 1) }
    cuts << cable_notch(MID_NOTCH_X, z0)
    cuts << rounded_slot(24, 8, PLATE_T + 2, 40, 0, z0 - 1, along_x: false)
    p.fuse(adds).cut(cuts).remove_splitter
  end

  # ============================================================== Top deck (LiDAR)
  def make_top
    z0 = TOP_Z
    z1 = TOP_Z + PLATE_T
    p = disk(z0)
    cuts = MID_POSTS.map { |x, y| cyl(M3_CLR / 2, PLATE_T + 2, x, y, z0 - 1) }
    # LiDAR leg pads + through holes (screwed from below)
    p = p.fuse(LIDAR_HOLES.map { |x, y| cyl(LIDAR_PAD_D / 2, LIDAR_PAD_H, x, y, z1) })
    LIDAR_HOLES.each { |x, y| cuts << cyl(LIDAR_HOLE_D / 2, PLATE_T + LIDAR_PAD_H + 2, x, y, z0 - 1) }
    # Cable notch (rear) / center cable and lightening hole
    cuts << cable_notch(TOP_NOTCH_X, z0)
    cuts << cyl(14, PLATE_T + 2, 0, 0, z0 - 1)
    p.cut(cuts).remove_splitter
  end

  # ============================================================== Payload basket (separate part, front)
  def prism(pts, h) = P.prism(pts, h)

  def clip_shape(px, y, z0, h, open_w = CLIP_OPEN)
    # C-clip around a post at (px, y), mouth toward -X (pushed on rearward). Returns [solid, cuts]
    rb = (POST_D + CLIP_CLR) / 2
    ro = rb + CLIP_WALL
    o = open_w / 2.0
    xt = px - Math.sqrt(ro**2 - o**2)        # outer corner of the tips
    cuts = [cyl(rb, h + 2, px, y, z0 - 1),
            box(ro + 1, open_w, h + 2, px - (ro + 1) / 2, y, z0 - 1),
            prism([[xt + CLIP_LEAD, y - o, z0 - 1], [xt + CLIP_LEAD, y + o, z0 - 1],
                   [xt - 1, y + o + CLIP_LEAD + 1, z0 - 1], [xt - 1, y - o - CLIP_LEAD - 1, z0 - 1]],
                  h + 2)]
    [cyl(ro, h, px, y, z0), cuts]
  end

  def make_basket
    w = BASKET_OUT_W
    wi = BASKET_OUT_W - 2 * BASKET_WALL
    lx = BASKET_IN_L + 2 * BASKET_WALL
    cx = BASKET_X0 + lx / 2
    zf = BASKET_Z0 + BASKET_FLOOR_T
    b = rounded_rect(lx, w, BASKET_CORNER_R, zf + BASKET_WALL_H - BASKET_Z0, cx, 0, BASKET_Z0)
    cuts = [rounded_rect(BASKET_IN_L, wi, BASKET_CORNER_R - BASKET_WALL, 100, cx, 0, zf)]
    # Floor lightening (2 x 2)
    xin = BASKET_X0 + BASKET_WALL
    [0.25, 0.75].product([1, -1]).each do |fx, sy|
      cuts << rounded_rect(BASKET_IN_L / 2 - 9, wi / 2 - 10, 4.0, BASKET_FLOOR_T + 2,
                           xin + fx * BASKET_IN_L, sy * wi / 4, BASKET_Z0 - 1)
    end
    # Rear wall raised to the clip height, and arms to the clips
    px, py = MID_POSTS[0]
    h = CLIP_Z1 - CLIP_Z0
    adds = [box(BASKET_WALL, 2 * py + CLIP_ARM_W + 6, CLIP_Z1 - BASKET_Z0,
                BASKET_X0 + BASKET_WALL / 2, 0, BASKET_Z0)]
    [1, -1].each do |sy|
      ring, c = clip_shape(px, sy * py, CLIP_Z0, h)
      adds << ring << box(BASKET_X0 + BASKET_WALL - px, CLIP_ARM_W, h,
                          (px + BASKET_X0 + BASKET_WALL) / 2, sy * py, CLIP_Z0)
      cuts.concat(c)
    end
    b.fuse(adds).cut(cuts).remove_splitter
  end

  def d_bore(clr, h, z0)
    # Bore for a D-cut shaft (3 dia, flat 2.5). clr is added to both the diameter and the flat. Flat on +Y
    br = (SHAFT_D + clr) / 2
    flat = SHAFT_FLAT + clr
    cyl(br, h, 0, 0, z0).common(box(10, 10, h, 0, -5 + (flat - br), z0))
  end

  # ============================================================== Wheel (with integrated hub, replaces the FS90R-W wheel)
  def make_wheel
    # Built at the origin (Z+ is outward). Z=0..HUB_L is the hub, the wheel is outside it
    z0 = HUB_L
    h = cyl(HUB_D / 2, HUB_L)
    w = cyl(WHEEL_RIM_D / 2, WHEEL_W, 0, 0, z0)
        .fuse(cyl(WHEEL_BEAD_D / 2, WHEEL_BEAD_W, 0, 0, z0 + (WHEEL_W - WHEEL_BEAD_W) / 2))
    win = cyl(WHEEL_RIM_IN_D / 2, WHEEL_W + 2, 0, 0, z0 - 1)
          .cut(cyl(WHEEL_BOSS_D / 2, WHEEL_W + 4, 0, 0, z0 - 2))
    (WHEEL_SPOKES / 2).times do |k|
      bar = box(WHEEL_RIM_D, WHEEL_SPOKE_W, WHEEL_W + 4, 0, 0, z0 - 2)
            .rotate([0, 0, 0], [0, 0, 1], 30 + k * 360.0 / WHEEL_SPOKES)
      win = win.cut(bar)
    end
    w = h.fuse(w.cut(win))
    # D-cut bore through the full length
    w = w.cut(d_bore(BORE_CLR, 20, -1))
    # Relief for the gearbox bearing boss (0.5 clearance at its tip)
    w = w.cut(cyl(GB_BOSS_D / 2 + 0.5, GB_BOSS_L - WHEEL_GAP + 0.5 + 1, 0, 0, -1))
    w.remove_splitter
  end

  def place_wheel(wheel, s)
    wheel.rotate([0, 0, 0], [1, 0, 0], -90 * s)   # Z+ -> outward (s*Y)
         .translate([0, s * (GB_FRONT + WHEEL_GAP), AXLE_Z])
  end

  # ============================================================== Reference parts (placeholder shapes)
  def ref_parts
    refs = {}
    [[1, "L"], [-1, "R"]].each do |s, n|
      gb = box(GB_W, GB_L, GB_H, 0, s * (GB_FRONT - GB_L / 2), AXLE_Z - GB_H / 2)
      can = cyl(CAN_D / 2, CAN_L, 0, s * (GB_FRONT - GB_L), AXLE_Z, [0, -s, 0]).common(
        box(CAN_D, 2 * CAN_L, CAN_H, 0, s * (GB_FRONT - GB_L), AXLE_Z - CAN_H / 2)
      )
      sha = cyl(SHAFT_D / 2, SHAFT_L + 0.7, 0, s * GB_FRONT, AXLE_Z, [0, s, 0])
      refs["Motor_#{n}"] = gb.fuse(can, sha)
    end
    pcb_z = MID_Z + PLATE_T + PCB_STANDOFF
    refs["PCB"] = box(PCB_SIZE, PCB_SIZE, PCB_T, 0, 0, pcb_z)
    bcx = BAT_X_FRONT - BAT_W / 2
    bat = box(BAT_W, BAT_L, BAT_H, bcx, BAT_Y0 + BAT_L / 2, BASE_Z + PLATE_T)
    snap = box(20, BAT_SNAP, 8, bcx, BAT_Y0 + BAT_L + BAT_SNAP / 2, BASE_Z + PLATE_T + 6)
    refs["Battery_AAx6"] = bat.fuse(snap)
    # LiDAR (rough shape from FIG1/FIG2): 3 legs / base plate / rotating head / bottom motor
    lz = TOP_Z + PLATE_T + LIDAR_PAD_H          # leg bottom
    legs = LIDAR_HOLES.map { |x, y| cyl(2.5, 17, x, y, lz) }
    plate = cyl(LIDAR_HEAD_D / 2, 2, 0, 0, lz + 17)
            .fuse(box(50, 46, 2, 25, 0, lz + 17), cyl(5, 2, -35.3, 0, lz + 17))
    head = cyl(LIDAR_HEAD_D / 2, LIDAR_H - 19, 0, 0, lz + 19)
    lmotor = cyl(7, 17 - LIDAR_MOTOR_GAP, 44, 0, lz + LIDAR_MOTOR_GAP)
    refs["LiDAR_X2"] = head.fuse(legs, plate, lmotor)
    [CASTER_X, -CASTER_X].each do |x|
      refs[format("Ball_%d", x)] = P.sphere(BALL_D / 2, at: [x, 0, BALL_Z])
    end
    refs
  end

  # ============================================================== Generation
  def main
    printed = {
      "Base_Plate" => make_base,
      "Mid_Deck" => make_mid,
      "Top_Deck" => make_top,
      "Basket" => make_basket,
    }
    wheel = make_wheel
    printed_assy = printed.merge(
      "Wheel_L" => place_wheel(wheel, 1),
      "Wheel_R" => place_wheel(wheel, -1),
      "Caster_F" => make_caster(CASTER_X),
      "Caster_B" => make_caster(-CASTER_X)
    )
    stand = make_stand
    refs = ref_parts

    doc = FreeCAD::Document.new("RoverFrame")
    grp_p = doc.add_group("Printed")
    grp_r = doc.add_group("Reference")
    grp_t = doc.add_group("Tools")
    doc.add_shape("Stand", stand, group: grp_t)
    printed_assy.each { |name, shp| doc.add_shape(name, shp, group: grp_p) }
    refs.each { |name, shp| doc.add_shape("Ref_#{name}", shp, group: grp_r) }
    doc.save(File.join(OUT_DIR, "frame.FCStd"))

    # STL (print orientation: flat face down)
    stl_dir = File.join(OUT_DIR, "stl")
    printed.each { |name, shp| shp.on_floor.export_stl(File.join(stl_dir, "#{name}.stl"), tolerance: 0.05, angle: ANGLE) }
    # Wheel: outer face down
    wheel.rotate([0, 0, 0], [1, 0, 0], 180).on_floor
         .export_stl(File.join(stl_dir, "Wheel_x2.stl"), tolerance: 0.02, angle: ANGLE)
    # Caster holder: bottom (the side the ball sticks out of) down
    make_caster(0).on_floor.export_stl(File.join(stl_dir, "Caster_x2.stl"), tolerance: 0.02, angle: ANGLE)
    # Stand: floor down
    stand.on_floor.export_stl(File.join(stl_dir, "Stand.stl"), tolerance: 0.05, angle: ANGLE)

    # Report
    printed_assy.each do |name, shp|
      bb = shp.bound_box
      puts format("%-12s valid=%s solids=%d  vol=%.0fmm3  bbox X[%.1f,%.1f] Y[%.1f,%.1f] Z[%.1f,%.1f]",
                  name, shp.valid?, shp.solids.size, shp.volume,
                  bb.x_min, bb.x_max, bb.y_min, bb.y_max, bb.z_min, bb.z_max)
    end
    # Interference check (printed parts vs reference parts)
    allp = printed_assy.merge("Stand" => stand)
    allp.each do |pn, ps|
      refs.each do |rn, rs|
        v = ps.common(rs).volume
        puts format("INTERFERENCE %s x %s : %.1f mm3", pn, rn, v) if v > 0.5
      end
    end
    allp.keys.combination(2) do |pn, qn|
      v = allp[pn].common(allp[qn]).volume
      puts format("INTERFERENCE %s x %s : %.1f mm3", pn, qn, v) if v > 0.5
    end
    leg_z = TOP_Z + PLATE_T + LIDAR_PAD_H
    puts format("TOP_Z=%.1f  laser_z=%.1f  total height=%.1f", TOP_Z, leg_z + LIDAR_LASER_Z, leg_z + LIDAR_H)
    load_h = leg_z + LIDAR_LASER_Z - LOAD_LASER_CLR - (BASKET_Z0 + BASKET_FLOOR_T)
    puts format("BASKET load: up to %.0f x %.0f x %.0f mm (L x W x H), %d g, front overhang to X=%.1f",
                BASKET_IN_L, BASKET_OUT_W - 2 * BASKET_WALL, load_h, LOAD_MASS_MAX,
                BASKET_X0 + BASKET_IN_L + 2 * BASKET_WALL)
  end
end

RoverFrame.main if $PROGRAM_NAME == __FILE__

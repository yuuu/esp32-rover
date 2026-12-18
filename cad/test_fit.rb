# frozen_string_literal: true

# Test-fit pieces (cut directly out of the frame.rb shapes)
#
# Run:     ruby cad/test_fit.rb
# Output:  cad/stl/test/*.stl
require_relative "frame"

module TestFit
  include RoverFrame   # the dimension constants

  OUT_DIR = File.join(RoverFrame::OUT_DIR, "stl", "test")
  BORE_TEST_CLRS = [0.35, 0.4, 0.45, 0.5].freeze   # TestFit_Bore clearances (diameter and flat)
  CLIP_TEST_OPENS = [6.6, 7.0, 7.4].freeze         # TestFit_Clip mouth widths

  module_function

  def crop(shape, lx, ly, cx, cy, z0, z1)
    shape.common(RoverFrame.box(lx, ly, z1 - z0, cx, cy, z0)).remove_splitter
  end

  def main
    rf = RoverFrame
    base = rf.make_base
    top = rf.make_top
    z_base = BASE_Z

    # 1) Motor mount (left side only): pocket + saddle + base plate
    y0 = GB_FRONT - GB_L - CAN_L - 2
    y1 = GB_FRONT + 1
    motor = crop(base, 24, y1 - y0, 0, (y0 + y1) / 2, z_base, AXLE_Z + 10)

    # 2) LiDAR seat: frame containing the 3 leg pads and holes (center removed to save time)
    xs = LIDAR_HOLES.map(&:first)
    ys = LIDAR_HOLES.map(&:last)
    m = LIDAR_PAD_D / 2 + 2
    x0 = xs.min - m
    x1 = xs.max + m
    y0 = ys.min - m
    y1 = ys.max + m
    lidar = crop(top, x1 - x0, y1 - y0, (x0 + x1) / 2, 0, TOP_Z, TOP_Z + PLATE_T + LIDAR_PAD_H)
    lidar = lidar.cut(rf.box(2 * 29, 2 * 18, 20, 0, 0, TOP_Z - 5)).remove_splitter

    # 3) D-cut bores: bosses with different clearances side by side. Printed like the wheel (bore vertical).
    #    The number of dots in front of a boss = its index in BORE_TEST_CLRS (1 dot = 0.35)
    pitch = 14.0
    boss_h = HUB_L + WHEEL_W
    base_t = 1.5
    n = BORE_TEST_CLRS.size
    bore = rf.box(pitch * n, pitch, base_t, pitch * (n - 1) / 2, 0, 0)
    BORE_TEST_CLRS.each_with_index do |clr, i|
      x = i * pitch
      bore = bore.fuse(rf.cyl(HUB_D / 2, boss_h, x, 0, 0))
      (i + 1).times { |k| bore = bore.fuse(rf.cyl(0.6, 0.6, x - 1.5 * i + 3 * k, -5.5, base_t)) }
      bore = bore.cut(rf.d_bore(clr, boss_h + 2, -1).translate([x, 0, 0]))
    end
    bore = bore.remove_splitter

    # 4) Caster: ball seat in the base + countersunk screw holes (use Caster_x2.stl as the holder)
    caster = crop(base, 2 * CASTER_R + 4, 2 * CASTER_R + 4, CASTER_X, 0, z_base, z_base + PLATE_T)

    # 5) Basket clips: short clips with different mouth widths, each with a tab. Slide one between
    #    the decks onto a front post. The number of dots on the tab = its index in CLIP_TEST_OPENS
    #    (1 dot = 6.6). Put the one that holds firmly but still goes on by hand into CLIP_OPEN
    clip_h = 8.0
    tab_l = 15.0
    clip = nil
    CLIP_TEST_OPENS.each_with_index do |ow, i|
      y = i * 20.0
      ring, c = rf.clip_shape(0, y, 0, clip_h, ow)
      sh = ring.fuse(rf.box(tab_l, CLIP_ARM_W + 2, clip_h, tab_l / 2, y, 0)).cut(c)
      (i + 1).times { |k| sh = sh.fuse(rf.cyl(0.6, 0.6, 8 + 2.5 * k, y, clip_h)) }
      clip = clip.nil? ? sh : clip.fuse(sh)
    end
    clip = clip.remove_splitter

    { "TestFit_Motor" => motor,
      "TestFit_LiDAR" => lidar,
      "TestFit_Bore" => bore,
      "TestFit_Caster" => caster,
      "TestFit_Clip" => clip }.each do |name, shp|
      bb = shp.bound_box
      s = shp.translate([-(bb.x_min + bb.x_max) / 2, -(bb.y_min + bb.y_max) / 2, -bb.z_min])
      s.export_stl(File.join(OUT_DIR, "#{name}.stl"), tolerance: 0.05, angle: ANGLE)
      bb = s.bound_box
      puts format("%-16s valid=%s solids=%d  size %.1f x %.1f x %.1f mm  vol=%.1f cm3",
                  name, s.valid?, s.solids.size, bb.x_length, bb.y_length, bb.z_length, s.volume / 1000)
    end
  end
end

TestFit.main if $PROGRAM_NAME == __FILE__

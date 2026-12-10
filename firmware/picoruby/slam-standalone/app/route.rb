require "slam_core"

# The route taught from the host, kept in NVS (SlamCore.nvs_*, namespace
# "rover") so it outlives a reset, a power cut and a reflash of the app or of
# R2P2's file system: where the goal is seen from the start point, as
# "x_mm,y_mm,theta_mrad". The rover runs it after being put back on the start
# point, facing the way it faced there.
module Route
  KEY = "route"

  # [x, y, theta] in metres and radians, or nil when none was taught
  def self.load
    s = SlamCore.nvs_get(KEY)
    return nil if s.nil?

    v = s.split(",")
    return nil if v.size != 3

    [v[0].to_i / 1000.0, v[1].to_i / 1000.0, v[2].to_i / 1000.0]
  end

  def self.save(x, y, theta)
    SlamCore.nvs_set(KEY, "#{(x * 1000).round},#{(y * 1000).round},#{(theta * 1000).round}") or
      puts "The route could not be stored"
  end

  def self.clear
    SlamCore.nvs_erase(KEY)
  end

  def self.describe(r)
    format("goal at (%.3f, %.3f) m, %.0f deg from the start", r[0], r[1], r[2] * 180 / Math::PI)
  end
end

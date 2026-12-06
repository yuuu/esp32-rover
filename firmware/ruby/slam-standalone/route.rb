# frozen_string_literal: true

require "preferences"

# The route taught from the host, kept in the flash (espinel's preferences package)
# so it outlives a reset and a power cut: where the goal is seen from the
# start point, as "x_mm,y_mm,theta_mrad". The rover runs it after being
# put back on the start point, facing the way it faced there.
module Route
  NAMESPACE = "rover"
  KEY = "route"

  # [x, y, theta] in metres and radians, or nil when none was taught
  def self.load
    s = Preferences.new(NAMESPACE)[KEY]
    return nil if s.nil?

    v = s.split(",")
    return nil if v.size != 3

    [v[0].to_i / 1000.0, v[1].to_i / 1000.0, v[2].to_i / 1000.0]
  end

  def self.save(x, y, theta)
    Preferences.new(NAMESPACE)[KEY] = "#{(x * 1000).round},#{(y * 1000).round},#{(theta * 1000).round}"
  end

  def self.clear
    Preferences.new(NAMESPACE).delete(KEY)
  end

  def self.describe(r)
    format("goal at (%.3f, %.3f) m, %.0f deg from the start", r[0], r[1], r[2] * 180 / Math::PI)
  end
end

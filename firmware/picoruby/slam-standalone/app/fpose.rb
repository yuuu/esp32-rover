# A pose in metres and radians, as IntSlam::FPose: the navigator's (its
# Floats are per update, not per point)
class FPose
  attr_reader :x, :y, :theta

  def initialize(x, y, theta)
    @x = x
    @y = y
    @theta = theta
  end

  def self.wrap(a)
    Math.atan2(Math.sin(a), Math.cos(a))
  end

  def distance(other)
    Math.hypot(other.x - @x, other.y - @y)
  end

  def to_s
    format("(%.3f, %.3f, %.1f deg)", @x, @y, FPose.wrap(@theta) * 180 / Math::PI)
  end
end

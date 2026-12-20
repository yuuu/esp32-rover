# frozen_string_literal: true

require "preferences"

# How the wheels behave on the floor the rover runs on, as Calibrator
# measured it there and CalibratedDrive uses it, kept in the flash
# (espinel's preferences package) next to the route.
#
# An Array of Floats, with a value for each wheel and direction (lf = the
# left wheel turning forward, lb = backward, rf, rb):
#
#   TURN       lf lb rf rb  the duty that keeps the wheel turning (kinetic friction) when
#                           the rover turns on the spot, beyond speed / WHEEL_SPEED_AT_FULL_DUTY
#   STRAIGHT   lf lb rf rb  the same when it drives straight: far less (no tyre scrubs
#                           sideways, the caster does not swing)
#   BREAKAWAY  lf lb rf rb  the duty that starts it from still, turning on the spot (static friction)
#   LINEAR, ROTATION        how far the rover really moved and turned, per what the
#                           encoders count (1.0: as WHEEL_DIAMETER_M and TRACK_WIDTH_M say)
#
# The defaults are what the rover package's Drive assumes: no friction, and
# the encoders taken at their word. An older calibration (another size) is
# not loaded.
module Calibration
  NAMESPACE = "rover"
  KEY = "calibration"

  TURN = 0
  STRAIGHT = 4
  BREAKAWAY = 8
  LINEAR = 12
  ROTATION = 13
  SIZE = 14

  # Index of wheel i's (0 left, 1 right) value for turning forward (or backward)
  def self.index(i, forward) = i * 2 + (forward ? 0 : 1)

  #: () -> Array[Float]
  def self.defaults
    c = Array.new(SIZE, 0.0)
    c[LINEAR] = 1.0
    c[ROTATION] = 1.0
    c
  end

  # The stored calibration, or nil when none was made. Stored as
  # thousandths, comma-separated
  #: () -> Array[Float]?
  def self.load
    s = Preferences.new(NAMESPACE)[KEY]
    return nil if s.nil?

    v = s.split(",")
    return nil if v.size != SIZE

    c = Array.new(SIZE, 0.0)
    SIZE.times { |k| c[k] = v[k].to_i / 1000.0 }
    c
  end

  #: (Array[Float]) -> void
  def self.save(c)
    s = +""
    c.each_with_index { |x, k| s << (k == 0 ? "" : ",") << (x * 1000).round.to_s }
    Preferences.new(NAMESPACE)[KEY] = s
  end

  def self.clear
    Preferences.new(NAMESPACE).delete(KEY)
  end

  #: (Array[Float]) -> String
  def self.describe(c)
    format("friction turning L %.2f/%.2f R %.2f/%.2f (breakaway L %.2f/%.2f R %.2f/%.2f), " \
           "straight L %.2f/%.2f R %.2f/%.2f, distance x%.3f, turn x%.3f",
           c[TURN], c[TURN + 1], c[TURN + 2], c[TURN + 3],
           c[BREAKAWAY], c[BREAKAWAY + 1], c[BREAKAWAY + 2], c[BREAKAWAY + 3],
           c[STRAIGHT], c[STRAIGHT + 1], c[STRAIGHT + 2], c[STRAIGHT + 3], c[LINEAR], c[ROTATION])
  end
end

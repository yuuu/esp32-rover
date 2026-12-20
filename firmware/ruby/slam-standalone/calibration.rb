# frozen_string_literal: true

require "preferences"

# How the wheels behave on the floor the rover runs on, as Calibrator
# measured it there and CalibratedDrive uses it, kept in the flash
# (espinel's preferences package) next to the route.
#
# An Array of Floats, with a value for each wheel and direction (lf = the
# left wheel turning forward, lb = backward, rf, rb):
#
#   FRICTION   lf lb rf rb  the duty that keeps the wheel turning (kinetic friction)
#   BREAKAWAY  lf lb rf rb  the duty that starts it from still (static friction)
#   SPEED      lf lb rf rb  [m/s] per duty above the friction: duty = friction + speed / SPEED
#   LINEAR, ROTATION        how far the rover really moved and turned, per what the
#                           encoders count (1.0: as WHEEL_DIAMETER_M and TRACK_WIDTH_M say)
#
# The defaults are what the rover package's Drive assumes: no friction,
# WHEEL_SPEED_AT_FULL_DUTY, and the encoders taken at their word.
module Calibration
  NAMESPACE = "rover"
  KEY = "calibration"

  FRICTION = 0
  BREAKAWAY = 4
  SPEED = 8
  LINEAR = 12
  ROTATION = 13
  SIZE = 14

  # Index of wheel i's (0 left, 1 right) value for turning forward (or backward)
  def self.index(i, forward) = i * 2 + (forward ? 0 : 1)

  #: () -> Array[Float]
  def self.defaults
    c = Array.new(SIZE, 0.0)
    4.times { |k| c[SPEED + k] = WHEEL_SPEED_AT_FULL_DUTY }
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
    format("friction L %.2f/%.2f R %.2f/%.2f (breakaway L %.2f/%.2f R %.2f/%.2f), " \
           "speed per duty L %.2f/%.2f R %.2f/%.2f m/s, distance x%.3f, turn x%.3f",
           c[FRICTION], c[FRICTION + 1], c[FRICTION + 2], c[FRICTION + 3],
           c[BREAKAWAY], c[BREAKAWAY + 1], c[BREAKAWAY + 2], c[BREAKAWAY + 3],
           c[SPEED], c[SPEED + 1], c[SPEED + 2], c[SPEED + 3], c[LINEAR], c[ROTATION])
  end
end

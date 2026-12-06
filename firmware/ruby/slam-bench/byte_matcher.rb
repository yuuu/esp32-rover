# frozen_string_literal: true

require_relative "scan_matcher"

module RoverSlam
  # ScanMatcher with the coarse search on a copy of the likelihood field in
  # bytes (0 to 255, one byte a cell, in a String): the inner loop adds
  # Integers only, never a Float, and the field takes an eighth of the
  # memory of an Array of Floats. The refinement is ScanMatcher's.
  class ByteMatcher < ScanMatcher
    attr_reader :bytes

    def initialize(map, **opts)
      super(**opts)
      n = map.size * map.size
      @bytes = "\0".b * n
      lik = map.likelihood
      n.times { |k| @bytes.setbyte(k, (lik[k] * 255).round) }
    end

    private

    def coarse(map, pts, guess)
      res = map.resolution
      n = (@window_m / res).ceil
      size = map.size
      lik = @bytes
      best_score = -1
      best = guess
      steps = (@window / @step).round
      (-steps..steps).each do |k|
        th = guess.theta + k * @step
        c = Math.cos(th)
        s = Math.sin(th)
        cells = pts.map { |x, y| map.cell(guess.x + c * x - s * y, guess.y + s * x + c * y) }
        (-n..n).each do |dj|
          (-n..n).each do |di|
            total = 0
            cells.each do |i, j|
              ii = i + di
              jj = j + dj
              total += lik.getbyte(jj * size + ii) if ii >= 0 && jj >= 0 && ii < size && jj < size
            end
            next unless total > best_score

            best_score = total
            best = Pose.new(guess.x + di * res, guess.y + dj * res, th)
          end
        end
      end
      best
    end
  end
end

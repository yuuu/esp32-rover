# frozen_string_literal: true

require_relative "config"

module RoverSlam
  # Plans a path on the SLAM map with A* over its cells.
  #
  # The walls are inflated by the rover's size: a cell whose centre is
  # closer than the rover's radius to a wall cannot be entered at all, one
  # within the radius plus a margin costs a lot (so a start or goal there can
  # still be left or reached), and a band beyond that costs a little more
  # than open floor, which keeps paths off the walls. Cells the LiDAR has not
  # seen yet are allowed but cost a bit more than seen floor.
  class Planner
    NEAR_COST = 20.0    # within the margin: allowed, but only when there is no other way
    BAND_COST = 3.0     # at most this much extra in the band beyond the margin
    UNKNOWN_COST = 1.0  # extra for unseen cells
    INF = Float::INFINITY
    DIAG = Math.sqrt(2)

    # radius_m: the rover; margin_m: extra space kept from walls; band_m: the band beyond it;
    # near_m: how far past the start and the goal the search goes first; pad_m: how far past
    # the seen part of the map, the start and the goal it goes when that finds no way
    def initialize(radius_m: Config::ROBOT_RADIUS_M + 0.01, margin_m: 0.06, band_m: 0.15, near_m: 1.0,
                   pad_m: 0.5)
      @radius = radius_m
      @margin = margin_m
      @band = band_m
      @near = near_m
      @pad = pad_m
    end

    # A path from start to goal ([x, y] in the world) as [[x, y], ...], or nil.
    # obstacles: more world points to keep away from, such as the latest scan,
    # which the map has not taken in yet while the rover stands still.
    #
    # The search keeps to the start and the goal and near_m around them first: the
    # whole map the LiDAR has seen is several metres across, and the rover's own
    # planner (firmware/ruby/slam-standalone) cannot search it every few seconds.
    # Only when there is no way there does it search the whole map.
    def plan(map, start, goal, obstacles: [])
      near = window(map, start, goal, @near, false)
      path = plan_in(map, near, start, goal, obstacles)
      return path if path

      wide = window(map, start, goal, @pad, true)
      return nil if wide == near

      plan_in(map, wide, start, goal, obstacles)
    end

    # The clearance [m] from a world point to the nearest wall in the map,
    # INF when there is none near (for tests and diagnostics)
    def clearance(map, point, obstacles: [])
      grid = window(map, point, point, @pad, true)
      dist = distance_field(map, grid, obstacles)
      k = grid_index(grid, *map.cell(*point))
      k && dist[k] * map.resolution
    end

    private

    def plan_in(map, grid, start, goal, obstacles)
      dist = distance_field(map, grid, obstacles)
      cost = costs(map, grid, dist)
      s = grid_index(grid, *map.cell(*start))
      g = grid_index(grid, *map.cell(*goal))
      return nil if s.nil? || g.nil? || cost[g].nil?

      cells = astar(grid, cost, s, g)
      return nil if cells.nil?

      pts = cells.map { |k| map.center(grid[:i0] + k % grid[:w], grid[:j0] + k / grid[:w]) }
      pts[0] = start.dup
      pts[-1] = goal.dup
      pts
    end

    # The cells around the start and the goal, pad_m past them (and past the seen part of
    # the map when seen)
    def window(map, start, goal, pad_m, seen)
      pad = (pad_m / map.resolution).ceil
      cells = [map.cell(*start), map.cell(*goal)]
      b = seen && map.known_bounds
      cells += [[b[0], b[1]], [b[2], b[3]]] if b
      i0 = (cells.map(&:first).min - pad).clamp(0, map.size - 1)
      j0 = (cells.map(&:last).min - pad).clamp(0, map.size - 1)
      i1 = (cells.map(&:first).max + pad).clamp(0, map.size - 1)
      j1 = (cells.map(&:last).max + pad).clamp(0, map.size - 1)
      { i0: i0, j0: j0, w: i1 - i0 + 1, h: j1 - j0 + 1 }
    end

    def grid_index(grid, i, j)
      x = i - grid[:i0]
      y = j - grid[:j0]
      return nil unless x >= 0 && y >= 0 && x < grid[:w] && y < grid[:h]

      y * grid[:w] + x
    end

    # Distance in cells from each cell of the window to the nearest wall cell
    # (two-pass chamfer transform, steps of 1 and sqrt 2)
    def distance_field(map, grid, obstacles)
      w = grid[:w]
      h = grid[:h]
      d = Array.new(w * h, INF)
      h.times do |y|
        w.times do |x|
          d[y * w + x] = 0.0 if map.occupied?(grid[:i0] + x, grid[:j0] + y)
        end
      end
      obstacles.each do |px, py|
        k = grid_index(grid, *map.cell(px, py))
        d[k] = 0.0 if k
      end
      h.times do |y|
        w.times do |x|
          k = y * w + x
          v = d[k]
          v = d[k - 1] + 1 if x.positive? && d[k - 1] + 1 < v
          if y.positive?
            v = d[k - w] + 1 if d[k - w] + 1 < v
            v = d[k - w - 1] + DIAG if x.positive? && d[k - w - 1] + DIAG < v
            v = d[k - w + 1] + DIAG if x < w - 1 && d[k - w + 1] + DIAG < v
          end
          d[k] = v
        end
      end
      (h - 1).downto(0) do |y|
        (w - 1).downto(0) do |x|
          k = y * w + x
          v = d[k]
          v = d[k + 1] + 1 if x < w - 1 && d[k + 1] + 1 < v
          if y < h - 1
            v = d[k + w] + 1 if d[k + w] + 1 < v
            v = d[k + w + 1] + DIAG if x < w - 1 && d[k + w + 1] + DIAG < v
            v = d[k + w - 1] + DIAG if x.positive? && d[k + w - 1] + DIAG < v
          end
          d[k] = v
        end
      end
      d
    end

    # The cost of entering each cell, nil where the rover does not fit
    def costs(map, grid, dist)
      res = map.resolution
      w = grid[:w]
      near = @radius + @margin
      dist.each_with_index.map do |c, k|
        m = c * res
        next nil if m < @radius

        cost = if m < near
                 NEAR_COST
               elsif m < near + @band
                 1.0 + BAND_COST * (1.0 - (m - near) / @band)
               else
                 1.0
               end
        cost += UNKNOWN_COST if map.log_odds[map.index(grid[:i0] + k % w, grid[:j0] + k / w)].zero?
        cost
      end
    end

    NEIGHBOURS = [[1, 0, 1.0], [-1, 0, 1.0], [0, 1, 1.0], [0, -1, 1.0],
                  [1, 1, DIAG], [1, -1, DIAG], [-1, 1, DIAG], [-1, -1, DIAG]].freeze

    def astar(grid, cost, s, g)
      w = grid[:w]
      h = grid[:h]
      gx = g % w
      gy = g / w
      heuristic = lambda do |k|
        dx = (k % w - gx).abs
        dy = (k / w - gy).abs
        dx > dy ? dx + (DIAG - 1) * dy : dy + (DIAG - 1) * dx
      end
      best = Array.new(w * h, INF)
      from = Array.new(w * h, -1)
      done = Array.new(w * h, false)
      best[s] = 0.0
      heap = Heap.new
      heap.push(heuristic.call(s), s)
      until heap.empty?
        k = heap.pop
        next if done[k]
        return trace(from, s, g) if k == g

        done[k] = true
        x = k % w
        y = k / w
        NEIGHBOURS.each do |dx, dy, step|
          nx = x + dx
          ny = y + dy
          next unless nx >= 0 && ny >= 0 && nx < w && ny < h

          n = ny * w + nx
          next if done[n] || cost[n].nil?
          # no cutting a corner past a cell the rover does not fit in
          next if dx != 0 && dy != 0 && (cost[y * w + nx].nil? || cost[ny * w + x].nil?)

          c = best[k] + step * cost[n]
          next unless c < best[n]

          best[n] = c
          from[n] = k
          heap.push(c + heuristic.call(n), n)
        end
      end
      nil
    end

    def trace(from, s, g)
      cells = [g]
      cells << from[cells.last] until cells.last == s
      cells.reverse
    end

    # A binary min-heap of [priority, value]
    class Heap
      def initialize
        @a = []
      end

      def empty? = @a.empty?

      def push(priority, value)
        @a << [priority, value]
        i = @a.size - 1
        while i.positive?
          p = (i - 1) / 2
          break if @a[p][0] <= @a[i][0]

          @a[p], @a[i] = @a[i], @a[p]
          i = p
        end
      end

      def pop
        top = @a[0]
        last = @a.pop
        unless @a.empty?
          @a[0] = last
          i = 0
          loop do
            l = 2 * i + 1
            r = l + 1
            m = i
            m = l if l < @a.size && @a[l][0] < @a[m][0]
            m = r if r < @a.size && @a[r][0] < @a[m][0]
            break if m == i

            @a[m], @a[i] = @a[i], @a[m]
            i = m
          end
        end
        top[1]
      end
    end
  end
end

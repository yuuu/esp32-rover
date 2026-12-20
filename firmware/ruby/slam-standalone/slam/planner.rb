# frozen_string_literal: true

require_relative "int_slam"

# host/slam's Planner in Integers: A* over the map's cells, with the
# walls inflated by the rover's size.
#
# A cell whose centre is closer than the rover's radius to a wall cannot be
# entered at all, except within the radius of the start or the goal; one
# within the radius plus a margin costs a lot (so a start or goal there can
# still be left or reached); a band beyond that
# costs a little more than open floor, which keeps paths off the walls.
# Cells the LiDAR has not seen yet are allowed but cost a bit more.
#
# Distances are in tenths of a cell (a straight step 10, a diagonal 14) and
# costs in tenths (open floor 10), so the search adds Integers only.
class Planner
  STEP = 10
  DIAG = 14
  INF = 1 << 28
  NEAR_COST = 200   # within the margin
  BAND_COST = 30    # at most this much extra in the band
  UNKNOWN_COST = 10 # extra for unseen cells
  BLOCKED = -1

  attr_reader :path_x, :path_y #: Array[Float]
  # the last plan's search, for /api/log: the cells of its window and whether
  # it went on to the whole seen map
  attr_reader :cells #: Integer
  attr_reader :full #: bool

  # radius_mm: the rover's; margin_mm: extra space kept from walls; band_mm:
  # the band beyond it; near_mm: how far past the start and the goal the
  # search goes first; pad_mm: how far past the seen part of the map, the
  # start and the goal it goes when that finds no way
  #: (?radius_mm: Integer, ?margin_mm: Integer, ?band_mm: Integer, ?near_mm: Integer, ?pad_mm: Integer) -> void
  def initialize(radius_mm: 75, margin_mm: 60, band_mm: 150, near_mm: 1000, pad_mm: 500)
    @radius = radius_mm
    @margin = margin_mm
    @band = band_mm
    @near = near_mm
    @pad = pad_mm
    @path_x = [0.0]
    @path_y = [0.0]
    @path_x.clear
    @path_y.clear
    @ox = [0]
    @oy = [0]
    @cells = 0
    @full = false
    @cost = [0]
    @cost.clear
  end

  # A path from start to goal (world metres), kept in path_x / path_y.
  # Answers whether there is one. obstacles_i / _j: more cells to keep away
  # from, such as the latest scan's, which the map has not taken in yet.
  #
  # The search keeps to the start and the goal and near_mm around them
  # first: the seen map is several metres across (the X2 sees 6 m), and
  # searching all of it took up to half a second, long enough for main.rb
  # to stop the wheels for want of a command. Only when there is no way
  # there does it search the whole map.
  #: (IntSlam::Map, Float, Float, Float, Float, Array[Integer], Array[Integer]) -> bool
  def plan(map, sx, sy, gx, gy, obstacles_i, obstacles_j)
    si = map.cell(map.m_to_u(sx))
    sj = map.cell(map.m_to_u(sy))
    gi = map.cell(map.m_to_u(gx))
    gj = map.cell(map.m_to_u(gy))
    @cost.clear
    @full = false
    window(map, si, sj, gi, gj, @near, false)
    @cells = @w * @h
    return true if plan_in(map, sx, sy, gx, gy, si, sj, gi, gj, obstacles_i, obstacles_j)

    near = [@i0, @j0, @w, @h]
    window(map, si, sj, gi, gj, @pad, true)
    return false if near == [@i0, @j0, @w, @h]

    @full = true
    @cells += @w * @h
    plan_in(map, sx, sy, gx, gy, si, sj, gi, gj, obstacles_i, obstacles_j)
  end

  private

  # plan in the window set
  #: (IntSlam::Map, Float, Float, Float, Float, Integer, Integer, Integer, Integer, Array[Integer], Array[Integer]) -> bool
  def plan_in(map, sx, sy, gx, gy, si, sj, gi, gj, obstacles_i, obstacles_j)
    @path_x = []
    @path_y = []
    s = index(si, sj)
    g = index(gi, gj)
    return false if s < 0 || g < 0

    dist = distance_field(map, obstacles_i, obstacles_j)
    cost = costs(map, dist)
    free_around(map, cost, s)
    free_around(map, cost, g)
    return false if cost[g] == BLOCKED

    cells = astar(cost, s, g)
    return false if cells.empty?

    @cost = cost
    corners = shortcut(cost, cells)
    k = 0
    while k < corners.size - 1
      a = corners[k]
      b = corners[k + 1]
      ax = @i0 + a % @w
      ay = @j0 + a / @w
      dx = @i0 + b % @w - ax
      dy = @j0 + b / @w - ay
      n = dx.abs > dy.abs ? dx.abs : dy.abs
      m = 0
      while m < n
        @path_x << map.center_m(ax) + (dx * m * map.res_mm) / (n * 1000.0)
        @path_y << map.center_m(ay) + (dy * m * map.res_mm) / (n * 1000.0)
        m += 1
      end
      k += 1
    end
    @path_x << gx
    @path_y << gy
    @path_x[0] = sx
    @path_y[0] = sy
    true
  end

  public

  # What the path xs / ys [m] (from the rover on) costs on the last plan's
  # map, in tenths of a cell at the cost of open floor; INF when it leaves
  # the window or goes where the rover does not fit
  #: (IntSlam::Map, Array[Float], Array[Float]) -> Integer
  def path_cost(map, xs, ys)
    return INF if @cost.empty? || xs.empty?

    total = 0
    pi = map.cell(map.m_to_u(xs[0])) - @i0
    pj = map.cell(map.m_to_u(ys[0])) - @j0
    return INF unless inside?(pi, pj)

    k = 1
    while k < xs.size
      i = map.cell(map.m_to_u(xs[k])) - @i0
      j = map.cell(map.m_to_u(ys[k])) - @j0
      return INF unless inside?(i, j)

      c = line_cost(@cost, pj * @w + pi, j * @w + i)
      return INF if c >= INF

      total += c
      pi = i
      pj = j
      k += 1
    end
    total
  end

  # Put back a path kept from before (the navigator's, when the new one is
  # no better)
  #: (Array[Float], Array[Float]) -> void
  def keep(xs, ys)
    @path_x = xs
    @path_y = ys
  end

  private

  #: (Integer, Integer) -> bool
  def inside?(x, y) = x >= 0 && y >= 0 && x < @w && y < @h

  # Let the rover leave the start and reach the goal even where the map (or
  # the latest scan, noisy at a few metres) puts a wall within its radius:
  # it stands there, or stood there when it was taught. The cells within
  # its radius of k cost as much as the margin instead of being BLOCKED.
  #: (IntSlam::Map, Array[Integer], Integer) -> void
  def free_around(map, cost, k)
    r = (@radius + map.res_mm - 1) / map.res_mm
    cx = k % @w
    cy = k / @w
    y = cy - r
    while y <= cy + r
      x = cx - r
      while x <= cx + r
        if inside?(x, y) && (x - cx) * (x - cx) + (y - cy) * (y - cy) <= r * r
          c = y * @w + x
          cost[c] = NEAR_COST if cost[c] == BLOCKED
        end
        x += 1
      end
      y += 1
    end
  end

  # The A* path's corners left after straightening it: from each corner, on
  # to the farthest cell of the path that a straight line reaches at no more
  # cost than the path's own way there (so the line keeps as far off the
  # walls as the path did, without the grid's zigzags). cells: from g back
  # to s; the corners are from s to g.
  #: (Array[Integer], Array[Integer]) -> Array[Integer]
  def shortcut(cost, cells)
    n = cells.size
    # the path's cost from s to each of its cells
    along = Array.new(n, 0)
    k = 1
    while k < n
      a = cells[n - k]
      b = cells[n - k - 1]
      step = (a % @w != b % @w) && (a / @w != b / @w) ? DIAG : STEP
      along[k] = along[k - 1] + step * cost[b] / 10
      k += 1
    end
    corners = [cells[n - 1]]
    from = 0
    while from < n - 1
      to = from + 1
      j = from + 2
      while j < n
        c = line_cost(cost, cells[n - 1 - from], cells[n - 1 - j])
        break if c > along[j] - along[from]

        to = j
        j += 1
      end
      corners << cells[n - 1 - to]
      from = to
    end
    corners
  end

  # The cost of a straight line between two cells of the window (as A*
  # counts it, entering each cell after the first), INF through a cell the
  # rover does not fit in or past one at a diagonal step
  #: (Array[Integer], Integer, Integer) -> Integer
  def line_cost(cost, a, b)
    ax = a % @w
    ay = a / @w
    dx = b % @w - ax
    dy = b / @w - ay
    n = dx.abs > dy.abs ? dx.abs : dy.abs
    return 0 if n == 0

    len = (Math.sqrt(dx * dx + dy * dy) * STEP).round # tenths of a cell
    total = 0
    px = ax
    py = ay
    m = 1
    while m <= n
      x = ax + (2 * dx * m + n) / (2 * n) # rounded
      y = ay + (2 * dy * m + n) / (2 * n)
      c = cost[y * @w + x]
      return INF if c == BLOCKED
      return INF if x != px && y != py && (cost[py * @w + x] == BLOCKED || cost[y * @w + px] == BLOCKED)

      total += c
      px = x
      py = y
      m += 1
    end
    total * len / (n * 10)
  end

  # The cells around the start and the goal, pad_mm past them (and past the
  # seen part of the map when seen)
  #: (IntSlam::Map, Integer, Integer, Integer, Integer, Integer, bool) -> void
  def window(map, si, sj, gi, gj, pad_mm, seen)
    pad = (pad_mm + map.res_mm - 1) / map.res_mm
    i0 = si < gi ? si : gi
    i1 = si > gi ? si : gi
    j0 = sj < gj ? sj : gj
    j1 = sj > gj ? sj : gj
    if seen && !map.empty?
      i0 = map.i0 if map.i0 < i0
      i1 = map.i1 if map.i1 > i1
      j0 = map.j0 if map.j0 < j0
      j1 = map.j1 if map.j1 > j1
    end
    @i0 = clamp(i0 - pad, 0, map.size - 1)
    @j0 = clamp(j0 - pad, 0, map.size - 1)
    @w = clamp(i1 + pad, 0, map.size - 1) - @i0 + 1
    @h = clamp(j1 + pad, 0, map.size - 1) - @j0 + 1
  end

  #: (Integer, Integer, Integer) -> Integer
  def clamp(v, lo, hi)
    return lo if v < lo
    return hi if v > hi

    v
  end

  # The window's index of map cell (i, j), -1 outside
  #: (Integer, Integer) -> Integer
  def index(i, j)
    x = i - @i0
    y = j - @j0
    return -1 unless x >= 0 && y >= 0 && x < @w && y < @h

    y * @w + x
  end

  # Distance in tenths of a cell from each cell of the window to the nearest
  # wall (two-pass chamfer transform)
  #: (IntSlam::Map, Array[Integer], Array[Integer]) -> Array[Integer]
  def distance_field(map, obstacles_i, obstacles_j)
    w = @w
    h = @h
    d = Array.new(w * h, INF)
    y = 0
    while y < h
      x = 0
      while x < w
        d[y * w + x] = 0 if map.occupied?(@i0 + x, @j0 + y)
        x += 1
      end
      y += 1
    end
    m = 0
    while m < obstacles_i.size
      k = index(obstacles_i[m], obstacles_j[m])
      d[k] = 0 if k >= 0
      m += 1
    end
    y = 0
    while y < h
      x = 0
      while x < w
        k = y * w + x
        v = d[k]
        v = d[k - 1] + STEP if x > 0 && d[k - 1] + STEP < v
        if y > 0
          v = d[k - w] + STEP if d[k - w] + STEP < v
          v = d[k - w - 1] + DIAG if x > 0 && d[k - w - 1] + DIAG < v
          v = d[k - w + 1] + DIAG if x < w - 1 && d[k - w + 1] + DIAG < v
        end
        d[k] = v
        x += 1
      end
      y += 1
    end
    y = h - 1
    while y >= 0
      x = w - 1
      while x >= 0
        k = y * w + x
        v = d[k]
        v = d[k + 1] + STEP if x < w - 1 && d[k + 1] + STEP < v
        if y < h - 1
          v = d[k + w] + STEP if d[k + w] + STEP < v
          v = d[k + w + 1] + DIAG if x < w - 1 && d[k + w + 1] + DIAG < v
          v = d[k + w - 1] + DIAG if x > 0 && d[k + w - 1] + DIAG < v
        end
        d[k] = v
        x -= 1
      end
      y -= 1
    end
    d
  end

  # The cost of entering each cell (tenths), BLOCKED where the rover does not fit
  #: (IntSlam::Map, Array[Integer]) -> Array[Integer]
  def costs(map, dist)
    res = map.res_mm
    near = @radius + @margin
    n = @w * @h
    cost = Array.new(n, 0)
    k = 0
    while k < n
      dd = dist[k]
      mm = dd >= INF ? INF : dd * res / STEP
      c = if mm < @radius
            BLOCKED
          elsif mm < near
            NEAR_COST
          elsif mm < near + @band
            10 + BAND_COST * (near + @band - mm) / @band
          else
            10
          end
      c += UNKNOWN_COST if c != BLOCKED && map.unknown?(@i0 + k % @w, @j0 + k / @w)
      cost[k] = c
      k += 1
    end
    cost
  end

  NX = [1, -1, 0, 0, 1, 1, -1, -1].freeze
  NY = [0, 0, 1, -1, 1, -1, 1, -1].freeze
  NSTEP = [10, 10, 10, 10, 14, 14, 14, 14].freeze

  # The cells from g back to s, or [] when there is no way
  #: (Array[Integer], Integer, Integer) -> Array[Integer]
  def astar(cost, s, g)
    w = @w
    h = @h
    n = w * h
    gx = g % w
    gy = g / w
    best = Array.new(n, INF)
    from = Array.new(n, -1)
    done = Array.new(n, 0)
    heap = Heap.new
    best[s] = 0
    heap.push(heuristic(s, w, gx, gy), s)
    found = false
    until heap.empty?
      k = heap.pop
      next if done[k] == 1
      if k == g
        found = true
        break
      end

      done[k] = 1
      x = k % w
      y = k / w
      m = 0
      while m < 8
        dx = NX[m]
        dy = NY[m]
        nx = x + dx
        ny = y + dy
        m += 1
        next unless nx >= 0 && ny >= 0 && nx < w && ny < h

        nb = ny * w + nx
        next if done[nb] == 1 || cost[nb] == BLOCKED
        # no cutting a corner past a cell the rover does not fit in
        next if dx != 0 && dy != 0 && (cost[y * w + nx] == BLOCKED || cost[ny * w + x] == BLOCKED)

        c = best[k] + NSTEP[m - 1] * cost[nb] / 10
        next unless c < best[nb]

        best[nb] = c
        from[nb] = k
        heap.push(c + heuristic(nb, w, gx, gy), nb)
      end
    end
    cells = [0]
    cells.clear
    return cells unless found

    k = g
    cells << k
    while k != s
      k = from[k]
      cells << k
    end
    cells
  end

  # Octile distance to the goal at the cost of open floor
  #: (Integer, Integer, Integer, Integer) -> Integer
  def heuristic(k, w, gx, gy)
    dx = (k % w - gx).abs
    dy = (k / w - gy).abs
    dx > dy ? STEP * dx + (DIAG - STEP) * dy : STEP * dy + (DIAG - STEP) * dx
  end

  # A binary min-heap of Integer values by Integer priority
  class Heap
    #: () -> void
    def initialize
      @pri = [0]
      @val = [0]
      @pri.clear
      @val.clear
    end

    def empty? = @pri.empty?

    #: (Integer, Integer) -> void
    def push(priority, value)
      @pri << priority
      @val << value
      i = @pri.size - 1
      while i > 0
        up = (i - 1) / 2
        break if @pri[up] <= @pri[i]

        swap(up, i)
        i = up
      end
    end

    #: () -> Integer
    def pop
      top = @val[0]
      last_p = @pri.pop
      last_v = @val.pop
      unless @pri.empty?
        @pri[0] = last_p
        @val[0] = last_v
        i = 0
        n = @pri.size
        loop do
          l = 2 * i + 1
          r = l + 1
          m = i
          m = l if l < n && @pri[l] < @pri[m]
          m = r if r < n && @pri[r] < @pri[m]
          break if m == i

          swap(m, i)
          i = m
        end
      end
      top
    end

    private

    #: (Integer, Integer) -> void
    def swap(a, b)
      t = @pri[a]
      @pri[a] = @pri[b]
      @pri[b] = t
      t = @val[a]
      @val[a] = @val[b]
      @val[b] = t
    end
  end
end

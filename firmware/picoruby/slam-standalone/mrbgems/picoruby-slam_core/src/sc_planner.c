/*
 * Planner (firmware/ruby/slam-standalone/slam/planner.rb): A* over the map's
 * cells, with the walls inflated by the rover's size.
 *
 * A cell whose centre is closer than the rover's radius to a wall cannot be
 * entered at all; one within the radius plus a margin costs a lot (so a start
 * or goal there can still be left or reached); a band beyond that costs a
 * little more than open floor, which keeps paths off the walls. Cells the
 * LiDAR has not seen yet are allowed but cost a bit more.
 *
 * Distances are in tenths of a cell (a straight step 10, a diagonal 14) and
 * costs in tenths (open floor 10). The heap is the Ruby one, push for push,
 * so ties break the same way and the paths are the same.
 *
 * The search keeps to the start and the goal and near_mm around them first:
 * the seen map is several metres across, and searching all of it takes long.
 * Only when there is no way there does it search the seen map, pad_mm past
 * it. The work buffers grow to the largest window met and stay (PSRAM).
 */
#include <string.h>

#include "../include/slam_core.h"

void
sc_planner_init(sc_planner *pl, int32_t radius_mm, int32_t margin_mm, int32_t band_mm, int32_t near_mm,
                int32_t pad_mm)
{
  memset(pl, 0, sizeof(*pl));
  pl->radius = radius_mm;
  pl->margin = margin_mm;
  pl->band = band_mm;
  pl->near_mm = near_mm;
  pl->pad = pad_mm;
}

static void
free_work(sc_planner *pl)
{
  sc_port_free(pl->dist);
  sc_port_free(pl->best);
  sc_port_free(pl->from);
  sc_port_free(pl->cost);
  sc_port_free(pl->done);
  pl->dist = pl->best = pl->from = NULL;
  pl->cost = NULL;
  pl->done = NULL;
  pl->cap = 0;
}

void
sc_planner_free(sc_planner *pl)
{
  free_work(pl);
  sc_port_free(pl->heap_p);
  sc_port_free(pl->heap_v);
  sc_port_free(pl->cells);
  sc_port_free(pl->path_x);
  sc_port_free(pl->path_y);
  memset(pl, 0, sizeof(*pl));
}

static bool
reserve_work(sc_planner *pl, int32_t n)
{
  if (n <= pl->cap) return true;
  free_work(pl);
  pl->dist = sc_port_alloc(sizeof(int32_t) * n);
  pl->best = sc_port_alloc(sizeof(int32_t) * n);
  pl->from = sc_port_alloc(sizeof(int32_t) * n);
  pl->cost = sc_port_alloc(sizeof(int16_t) * n);
  pl->done = sc_port_alloc(n);
  if (!pl->dist || !pl->best || !pl->from || !pl->cost || !pl->done) {
    free_work(pl);
    pl->out_of_memory = true;
    return false;
  }
  pl->cap = n;
  return true;
}

/* Grows an int32 array to hold at least want; false when out of memory */
static bool
grow(int32_t **a, int32_t *cap, int32_t want, int32_t **b)
{
  if (want <= *cap) return true;
  int32_t n = *cap < 1024 ? 1024 : *cap;
  while (n < want) n *= 2;
  int32_t *na = sc_port_alloc(sizeof(int32_t) * n);
  int32_t *nb = b ? sc_port_alloc(sizeof(int32_t) * n) : NULL;
  if (!na || (b && !nb)) {
    sc_port_free(na);
    sc_port_free(nb);
    return false;
  }
  if (*a) memcpy(na, *a, sizeof(int32_t) * (*cap));
  sc_port_free(*a);
  *a = na;
  if (b) {
    if (*b) memcpy(nb, *b, sizeof(int32_t) * (*cap));
    sc_port_free(*b);
    *b = nb;
  }
  *cap = n;
  return true;
}

static inline int32_t
clamp(int32_t v, int32_t lo, int32_t hi)
{
  if (v < lo) return lo;
  if (v > hi) return hi;
  return v;
}

/* The cells around the start and the goal, pad_mm past them (and past the
 * seen part of the map when seen) */
static void
window(sc_planner *pl, const sc_map *m, int32_t si, int32_t sj, int32_t gi, int32_t gj, int32_t pad_mm, bool seen)
{
  int32_t pad = (pad_mm + m->res_mm - 1) / m->res_mm;
  int32_t i0 = si < gi ? si : gi;
  int32_t i1 = si > gi ? si : gi;
  int32_t j0 = sj < gj ? sj : gj;
  int32_t j1 = sj > gj ? sj : gj;
  if (seen && !sc_map_empty(m)) {
    int32_t mi0 = m->i0, mi1 = m->i1, mj0 = m->j0, mj1 = m->j1;
    if (mi0 < i0) i0 = mi0;
    if (mi1 > i1) i1 = mi1;
    if (mj0 < j0) j0 = mj0;
    if (mj1 > j1) j1 = mj1;
  }
  pl->i0 = clamp(i0 - pad, 0, m->size - 1);
  pl->j0 = clamp(j0 - pad, 0, m->size - 1);
  pl->w = clamp(i1 + pad, 0, m->size - 1) - pl->i0 + 1;
  pl->h = clamp(j1 + pad, 0, m->size - 1) - pl->j0 + 1;
}

/* The window's index of map cell (i, j), -1 outside */
static inline int32_t
index_of(const sc_planner *pl, int32_t i, int32_t j)
{
  int32_t x = i - pl->i0;
  int32_t y = j - pl->j0;
  if (!(x >= 0 && y >= 0 && x < pl->w && y < pl->h)) return -1;
  return y * pl->w + x;
}

/* Distance in tenths of a cell from each cell of the window to the nearest
 * wall (two-pass chamfer transform) */
static void
distance_field(sc_planner *pl, const sc_map *m, const int32_t *oi, const int32_t *oj, int32_t on)
{
  int32_t w = pl->w;
  int32_t h = pl->h;
  int32_t *d = pl->dist;
  for (int32_t y = 0; y < h; y++) {
    for (int32_t x = 0; x < w; x++) {
      d[y * w + x] = sc_map_occupied(m, pl->i0 + x, pl->j0 + y) ? 0 : SC_PLAN_INF;
    }
  }
  for (int32_t q = 0; q < on; q++) {
    int32_t k = index_of(pl, oi[q], oj[q]);
    if (k >= 0) d[k] = 0;
  }
  for (int32_t y = 0; y < h; y++) {
    for (int32_t x = 0; x < w; x++) {
      int32_t k = y * w + x;
      int32_t v = d[k];
      if (x > 0 && d[k - 1] + SC_PLAN_STEP < v) v = d[k - 1] + SC_PLAN_STEP;
      if (y > 0) {
        if (d[k - w] + SC_PLAN_STEP < v) v = d[k - w] + SC_PLAN_STEP;
        if (x > 0 && d[k - w - 1] + SC_PLAN_DIAG < v) v = d[k - w - 1] + SC_PLAN_DIAG;
        if (x < w - 1 && d[k - w + 1] + SC_PLAN_DIAG < v) v = d[k - w + 1] + SC_PLAN_DIAG;
      }
      d[k] = v;
    }
  }
  for (int32_t y = h - 1; y >= 0; y--) {
    for (int32_t x = w - 1; x >= 0; x--) {
      int32_t k = y * w + x;
      int32_t v = d[k];
      if (x < w - 1 && d[k + 1] + SC_PLAN_STEP < v) v = d[k + 1] + SC_PLAN_STEP;
      if (y < h - 1) {
        if (d[k + w] + SC_PLAN_STEP < v) v = d[k + w] + SC_PLAN_STEP;
        if (x < w - 1 && d[k + w + 1] + SC_PLAN_DIAG < v) v = d[k + w + 1] + SC_PLAN_DIAG;
        if (x > 0 && d[k + w - 1] + SC_PLAN_DIAG < v) v = d[k + w - 1] + SC_PLAN_DIAG;
      }
      d[k] = v;
    }
  }
}

/* The cost of entering each cell (tenths), BLOCKED where the rover does not
 * fit */
static void
costs(sc_planner *pl, const sc_map *m)
{
  int32_t res = m->res_mm;
  int32_t near = pl->radius + pl->margin;
  int32_t n = pl->w * pl->h;
  for (int32_t k = 0; k < n; k++) {
    int32_t dd = pl->dist[k];
    int32_t mm = dd >= SC_PLAN_INF ? SC_PLAN_INF : dd * res / SC_PLAN_STEP;
    int32_t c;
    if (mm < pl->radius) {
      c = SC_PLAN_BLOCKED;
    } else if (mm < near) {
      c = SC_PLAN_NEAR_COST;
    } else if (mm < near + pl->band) {
      c = 10 + SC_PLAN_BAND_COST * (near + pl->band - mm) / pl->band;
    } else {
      c = 10;
    }
    if (c != SC_PLAN_BLOCKED && sc_map_unknown(m, pl->i0 + k % pl->w, pl->j0 + k / pl->w)) c += SC_PLAN_UNKNOWN_COST;
    pl->cost[k] = (int16_t)c;
  }
}

/* ------------------------------------------------ the heap (Planner::Heap) */

static inline void
heap_swap(sc_planner *pl, int32_t a, int32_t b)
{
  int32_t t = pl->heap_p[a];
  pl->heap_p[a] = pl->heap_p[b];
  pl->heap_p[b] = t;
  t = pl->heap_v[a];
  pl->heap_v[a] = pl->heap_v[b];
  pl->heap_v[b] = t;
}

static bool
heap_push(sc_planner *pl, int32_t priority, int32_t value)
{
  if (pl->heap_n >= pl->heap_cap && !grow(&pl->heap_p, &pl->heap_cap, pl->heap_n + 1, &pl->heap_v)) {
    pl->out_of_memory = true;
    return false;
  }
  int32_t i = pl->heap_n++;
  pl->heap_p[i] = priority;
  pl->heap_v[i] = value;
  while (i > 0) {
    int32_t up = (i - 1) / 2;
    if (pl->heap_p[up] <= pl->heap_p[i]) break;
    heap_swap(pl, up, i);
    i = up;
  }
  return true;
}

static int32_t
heap_pop(sc_planner *pl)
{
  int32_t top = pl->heap_v[0];
  pl->heap_n--;
  int32_t last_p = pl->heap_p[pl->heap_n];
  int32_t last_v = pl->heap_v[pl->heap_n];
  if (pl->heap_n > 0) {
    pl->heap_p[0] = last_p;
    pl->heap_v[0] = last_v;
    int32_t i = 0;
    int32_t n = pl->heap_n;
    for (;;) {
      int32_t l = 2 * i + 1;
      int32_t r = l + 1;
      int32_t m = i;
      if (l < n && pl->heap_p[l] < pl->heap_p[m]) m = l;
      if (r < n && pl->heap_p[r] < pl->heap_p[m]) m = r;
      if (m == i) break;
      heap_swap(pl, m, i);
      i = m;
    }
  }
  return top;
}

/* ------------------------------------------------------------------ A* */

static const int32_t NX[8] = {1, -1, 0, 0, 1, 1, -1, -1};
static const int32_t NY[8] = {0, 0, 1, -1, 1, -1, 1, -1};
static const int32_t NSTEP[8] = {10, 10, 10, 10, 14, 14, 14, 14};

/* Octile distance to the goal at the cost of open floor */
static inline int32_t
heuristic(int32_t k, int32_t w, int32_t gx, int32_t gy)
{
  int32_t dx = k % w - gx;
  int32_t dy = k / w - gy;
  if (dx < 0) dx = -dx;
  if (dy < 0) dy = -dy;
  return dx > dy ? SC_PLAN_STEP * dx + (SC_PLAN_DIAG - SC_PLAN_STEP) * dy
                 : SC_PLAN_STEP * dy + (SC_PLAN_DIAG - SC_PLAN_STEP) * dx;
}

/* The cells from g back to s in pl->cells; false when there is no way */
static bool
astar(sc_planner *pl, int32_t s, int32_t g)
{
  int32_t w = pl->w;
  int32_t h = pl->h;
  int32_t n = w * h;
  int32_t gx = g % w;
  int32_t gy = g / w;
  int32_t *best = pl->best;
  int32_t *from = pl->from;
  uint8_t *done = pl->done;
  const int16_t *cost = pl->cost;
  for (int32_t k = 0; k < n; k++) {
    best[k] = SC_PLAN_INF;
    from[k] = -1;
    done[k] = 0;
  }
  pl->heap_n = 0;
  pl->cells_n = 0;
  best[s] = 0;
  if (!heap_push(pl, heuristic(s, w, gx, gy), s)) return false;
  bool found = false;
  while (pl->heap_n > 0) {
    int32_t k = heap_pop(pl);
    if (done[k] == 1) continue;
    if (k == g) {
      found = true;
      break;
    }

    done[k] = 1;
    int32_t x = k % w;
    int32_t y = k / w;
    for (int q = 0; q < 8; q++) {
      int32_t dx = NX[q];
      int32_t dy = NY[q];
      int32_t nx = x + dx;
      int32_t ny = y + dy;
      if (!(nx >= 0 && ny >= 0 && nx < w && ny < h)) continue;

      int32_t nb = ny * w + nx;
      if (done[nb] == 1 || cost[nb] == SC_PLAN_BLOCKED) continue;
      /* no cutting a corner past a cell the rover does not fit in */
      if (dx != 0 && dy != 0 && (cost[y * w + nx] == SC_PLAN_BLOCKED || cost[ny * w + x] == SC_PLAN_BLOCKED)) continue;

      int32_t c = best[k] + NSTEP[q] * cost[nb] / 10;
      if (!(c < best[nb])) continue;

      best[nb] = c;
      from[nb] = k;
      if (!heap_push(pl, c + heuristic(nb, w, gx, gy), nb)) return false;
    }
  }
  if (!found) return false;

  int32_t k = g;
  for (;;) {
    if (!grow(&pl->cells, &pl->cells_cap, pl->cells_n + 1, NULL)) {
      pl->out_of_memory = true;
      return false;
    }
    pl->cells[pl->cells_n++] = k;
    if (k == s) break;
    k = from[k];
  }
  return true;
}

/* plan in the window set */
static bool
plan_in(sc_planner *pl, const sc_map *m, double sx, double sy, double gx, double gy, int32_t si, int32_t sj,
        int32_t gi, int32_t gj, const int32_t *oi, const int32_t *oj, int32_t on)
{
  pl->path_n = 0;
  int32_t s = index_of(pl, si, sj);
  int32_t g = index_of(pl, gi, gj);
  if (s < 0 || g < 0) return false;
  if (!reserve_work(pl, pl->w * pl->h)) return false;

  distance_field(pl, m, oi, oj, on);
  costs(pl, m);
  if (pl->cost[g] == SC_PLAN_BLOCKED) return false;
  if (!astar(pl, s, g)) return false;

  int32_t n = pl->cells_n;
  if (n > pl->path_cap) {
    double *px = sc_port_alloc(sizeof(double) * n);
    double *py = sc_port_alloc(sizeof(double) * n);
    if (!px || !py) {
      sc_port_free(px);
      sc_port_free(py);
      pl->out_of_memory = true;
      return false;
    }
    sc_port_free(pl->path_x);
    sc_port_free(pl->path_y);
    pl->path_x = px;
    pl->path_y = py;
    pl->path_cap = n;
  }
  for (int32_t k = n - 1, q = 0; k >= 0; k--, q++) {
    int32_t c = pl->cells[k];
    pl->path_x[q] = sc_map_center_m(m, pl->i0 + c % pl->w);
    pl->path_y[q] = sc_map_center_m(m, pl->j0 + c / pl->w);
  }
  pl->path_x[0] = sx;
  pl->path_y[0] = sy;
  pl->path_x[n - 1] = gx;
  pl->path_y[n - 1] = gy;
  pl->path_n = n;
  return true;
}

/* A path from start to goal (world metres), kept in path_x / path_y.
 * Answers whether there is one. oi / oj: more cells to keep away from, such
 * as the latest scan's, which the map has not taken in yet. */
bool
sc_planner_plan(sc_planner *pl, const sc_map *m, double sx, double sy, double gx, double gy, const int32_t *oi,
                const int32_t *oj, int32_t on)
{
  pl->out_of_memory = false;
  int32_t si = sc_map_cell(m, sc_map_m_to_u(m, sx));
  int32_t sj = sc_map_cell(m, sc_map_m_to_u(m, sy));
  int32_t gi = sc_map_cell(m, sc_map_m_to_u(m, gx));
  int32_t gj = sc_map_cell(m, sc_map_m_to_u(m, gy));
  window(pl, m, si, sj, gi, gj, pl->near_mm, false);
  if (plan_in(pl, m, sx, sy, gx, gy, si, sj, gi, gj, oi, oj, on)) return true;

  int32_t near[4] = {pl->i0, pl->j0, pl->w, pl->h};
  window(pl, m, si, sj, gi, gj, pl->pad, true);
  if (near[0] == pl->i0 && near[1] == pl->j0 && near[2] == pl->w && near[3] == pl->h) return false;

  return plan_in(pl, m, sx, sy, gx, gy, si, sj, gi, gj, oi, oj, on);
}

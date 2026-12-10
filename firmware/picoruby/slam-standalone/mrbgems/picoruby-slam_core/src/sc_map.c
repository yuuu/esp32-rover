/*
 * IntSlam::Map (firmware/ruby/slam-standalone/slam/int_slam.rb), and the
 * pose helpers (IntSlam.qcos / qsin, IntSlam::FPose).
 *
 * A point in U is within 8 m of the pose (the X2's reach, 68266 U at 3 cm),
 * and cos and sin are at most 2**14, so c * x - s * y stays under 2**31.
 */
#include <math.h>
#include <string.h>

#include "../include/slam_core.h"

int32_t
sc_qcos(double a)
{
  return (int32_t)round(cos(a) * (1 << SC_Q));
}

int32_t
sc_qsin(double a)
{
  return (int32_t)round(sin(a) * (1 << SC_Q));
}

double
sc_wrap(double a)
{
  return atan2(sin(a), cos(a));
}

sc_fpose
sc_compose(sc_fpose a, sc_fpose d)
{
  double c = cos(a.theta);
  double s = sin(a.theta);
  sc_fpose r = {a.x + c * d.x - s * d.y, a.y + s * d.x + c * d.y, a.theta + d.theta};
  return r;
}

sc_fpose
sc_relative(sc_fpose a, sc_fpose o)
{
  double dx = o.x - a.x;
  double dy = o.y - a.y;
  double c = cos(a.theta);
  double s = sin(a.theta);
  sc_fpose r = {c * dx + s * dy, -s * dx + c * dy, o.theta - a.theta};
  return r;
}

double
sc_distance(sc_fpose a, sc_fpose b)
{
  return hypot(b.x - a.x, b.y - a.y);
}

bool
sc_map_init(sc_map *m, int32_t res_mm, double size_m)
{
  memset(m, 0, sizeof(*m));
  m->res_mm = res_mm;
  m->size = (int32_t)ceil(size_m * 1000 / res_mm);
  m->half = m->size / 2;
  size_t n = (size_t)m->size * (size_t)m->size;
  m->log_odds = sc_port_alloc(n);
  m->likelihood = sc_port_alloc(n);
  m->stamped = sc_port_alloc(n);
  double res = res_mm / 1000.0;
  int32_t r = (int32_t)ceil(3 * SC_MAP_SIGMA_M / res);
  size_t nk = (size_t)(2 * r + 1) * (size_t)(2 * r + 1);
  m->kdx = sc_port_alloc(nk * sizeof(int16_t));
  m->kdy = sc_port_alloc(nk * sizeof(int16_t));
  m->kw = sc_port_alloc(nk);
  if (!m->log_odds || !m->likelihood || !m->stamped || !m->kdx || !m->kdy || !m->kw) {
    sc_map_free(m);
    return false;
  }
  memset(m->log_odds, 0x80, n);
  memset(m->likelihood, 0, n);
  memset(m->stamped, 0, n);
  m->i0 = m->size;
  m->j0 = m->size;
  m->i1 = -1;
  m->j1 = -1;
  m->nk = 0;
  for (int32_t dy = -r; dy <= r; dy++) {
    for (int32_t dx = -r; dx <= r; dx++) {
      if (dx * dx + dy * dy > r * r) continue;
      double d2 = (dx * dx + dy * dy) * res * res;
      m->kdx[m->nk] = (int16_t)dx;
      m->kdy[m->nk] = (int16_t)dy;
      m->kw[m->nk] = (uint8_t)round(255 * exp(-d2 / (2 * SC_MAP_SIGMA_M * SC_MAP_SIGMA_M)));
      m->nk++;
    }
  }
  return true;
}

void
sc_map_free(sc_map *m)
{
  sc_port_free(m->log_odds);
  sc_port_free(m->likelihood);
  sc_port_free(m->stamped);
  sc_port_free(m->kdx);
  sc_port_free(m->kdy);
  sc_port_free(m->kw);
  memset(m, 0, sizeof(*m));
}

int32_t
sc_map_to_u(const sc_map *m, int32_t mm)
{
  return sc_fdiv(mm * SC_SUB, m->res_mm);
}

int32_t
sc_map_m_to_u(const sc_map *m, double metres)
{
  return (int32_t)round(metres * 1000 * SC_SUB / m->res_mm);
}

double
sc_map_u_to_m(const sc_map *m, int32_t u)
{
  return u * m->res_mm / (1000.0 * SC_SUB);
}

int32_t
sc_map_cell(const sc_map *m, int32_t u)
{
  return (u >> SC_SHIFT) + m->half;
}

double
sc_map_center_m(const sc_map *m, int32_t i)
{
  return (i - m->half + 0.5) * m->res_mm / 1000.0;
}

static inline bool
inside(const sc_map *m, int32_t i, int32_t j)
{
  return i >= 0 && j >= 0 && i < m->size && j < m->size;
}

bool
sc_map_occupied(const sc_map *m, int32_t i, int32_t j)
{
  return inside(m, i, j) && m->log_odds[j * m->size + i] - 128 > SC_MAP_OCCUPIED;
}

bool
sc_map_unknown(const sc_map *m, int32_t i, int32_t j)
{
  return !inside(m, i, j) || m->log_odds[j * m->size + i] == 128;
}

bool
sc_map_empty(const sc_map *m)
{
  return m->i1 < m->i0;
}

static void
stamp(sc_map *m, int32_t i, int32_t j, int32_t k)
{
  m->stamped[k] = 1;
  int32_t size = m->size;
  for (int32_t q = 0; q < m->nk; q++) {
    int32_t x = i + m->kdx[q];
    int32_t y = j + m->kdy[q];
    if (x >= 0 && y >= 0 && x < size && y < size) {
      int32_t kk = y * size + x;
      uint8_t w = m->kw[q];
      if (w > m->likelihood[kk]) m->likelihood[kk] = w;
    }
  }
}

static void
add(sc_map *m, int32_t i, int32_t j, int32_t delta)
{
  if (!inside(m, i, j)) return;

  int32_t k = j * m->size + i;
  if (i < m->i0) m->i0 = i;
  if (i > m->i1) m->i1 = i;
  if (j < m->j0) m->j0 = j;
  if (j > m->j1) m->j1 = j;
  int32_t v = m->log_odds[k] - 128 + delta;
  if (v > SC_MAP_LIMIT) v = SC_MAP_LIMIT;
  if (v < -SC_MAP_LIMIT) v = -SC_MAP_LIMIT;
  m->log_odds[k] = (uint8_t)(v + 128);
  if (v > SC_MAP_OCCUPIED && m->stamped[k] == 0) stamp(m, i, j, k);
}

/* Bresenham, marking every cell before the last as missed */
static void
trace(sc_map *m, int32_t i0, int32_t j0, int32_t i1, int32_t j1)
{
  int32_t dx = i1 > i0 ? i1 - i0 : i0 - i1;
  int32_t dy = -(j1 > j0 ? j1 - j0 : j0 - j1);
  int32_t sx = i0 < i1 ? 1 : -1;
  int32_t sy = j0 < j1 ? 1 : -1;
  int32_t err = dx + dy;
  int32_t i = i0;
  int32_t j = j0;
  while (!(i == i1 && j == j1)) {
    add(m, i, j, SC_MAP_MISS);
    int32_t e2 = 2 * err;
    if (e2 >= dy) {
      err += dy;
      i += sx;
    }
    if (e2 <= dx) {
      err += dx;
      j += sy;
    }
  }
}

void
sc_map_insert(sc_map *m, sc_pose pose, const int32_t *xs, const int32_t *ys, int32_t n)
{
  int32_t c = sc_qcos(pose.theta);
  int32_t s = sc_qsin(pose.theta);
  int32_t oi = (pose.x >> SC_SHIFT) + m->half;
  int32_t oj = (pose.y >> SC_SHIFT) + m->half;
  for (int32_t k = 0; k < n; k++) {
    int32_t x = xs[k];
    int32_t y = ys[k];
    int32_t hi = ((pose.x + ((c * x - s * y) >> SC_Q)) >> SC_SHIFT) + m->half;
    int32_t hj = ((pose.y + ((s * x + c * y) >> SC_Q)) >> SC_SHIFT) + m->half;
    trace(m, oi, oj, hi, hj);
    add(m, hi, hj, SC_MAP_HIT);
  }
}

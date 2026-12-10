/*
 * IntSlam::Matcher (firmware/ruby/slam-standalone/slam/int_slam.rb):
 * correlative scan matching, a brute-force search over whole cells and angle
 * steps, then a hill climb on the interpolated likelihood.
 */
#include <math.h>
#include <string.h>

#include "../include/slam_core.h"

#define PI 3.14159265358979323846

bool
sc_matcher_init(sc_matcher *mt, double window_m, double window_deg, double step_deg, int32_t max_points)
{
  memset(mt, 0, sizeof(*mt));
  mt->window_m = window_m;
  mt->window = window_deg * PI / 180;
  mt->step = step_deg * PI / 180;
  mt->max_points = max_points;
  mt->xs = sc_port_alloc(sizeof(int32_t) * max_points);
  mt->ys = sc_port_alloc(sizeof(int32_t) * max_points);
  mt->bases = sc_port_alloc(sizeof(int32_t) * max_points);
  if (!mt->xs || !mt->ys || !mt->bases) {
    sc_matcher_free(mt);
    return false;
  }
  return true;
}

void
sc_matcher_free(sc_matcher *mt)
{
  sc_port_free(mt->xs);
  sc_port_free(mt->ys);
  sc_port_free(mt->bases);
  memset(mt, 0, sizeof(*mt));
}

/* The interpolated likelihood summed over the thinned points (0 to 255 * 256
 * each) */
int32_t
sc_matcher_score(const sc_matcher *mt, const sc_map *m, sc_pose pose)
{
  int32_t c = sc_qcos(pose.theta);
  int32_t s = sc_qsin(pose.theta);
  const uint8_t *lik = m->likelihood;
  int32_t size = m->size;
  int32_t half = m->half;
  int32_t px = pose.x;
  int32_t py = pose.y;
  const int32_t *xs = mt->xs;
  const int32_t *ys = mt->ys;
  int32_t total = 0;
  int32_t n = mt->n;
  for (int32_t k = 0; k < n; k++) {
    int32_t x = xs[k];
    int32_t y = ys[k];
    /* less half a cell, so (i, j) is the cell centre below and left */
    int32_t u = px + ((c * x - s * y) >> SC_Q) - 128;
    int32_t v = py + ((s * x + c * y) >> SC_Q) - 128;
    int32_t i = (u >> SC_SHIFT) + half;
    int32_t j = (v >> SC_SHIFT) + half;
    if (i >= 0 && j >= 0 && i + 1 < size && j + 1 < size) {
      int32_t ax = u & 255;
      int32_t ay = v & 255;
      int32_t b = j * size + i;
      int32_t top = lik[b] * (256 - ax) + lik[b + 1] * ax;
      int32_t bottom = lik[b + size] * (256 - ax) + lik[b + size + 1] * ax;
      /* >> 8 keeps the sum of 180 points under 2**31 */
      total += (top * (256 - ay) + bottom * ay) >> 8;
    }
  }
  return total;
}

/* Keeps at most max_points of the scan, evenly spread */
static void
thin(sc_matcher *mt, const int32_t *xs, const int32_t *ys, int32_t n)
{
  int32_t m = n < mt->max_points ? n : mt->max_points;
  for (int32_t k = 0; k < m; k++) {
    int32_t i = k * n / m;
    mt->xs[k] = xs[i];
    mt->ys[k] = ys[i];
  }
  mt->n = m;
}

/* Every rotation in the window, and every whole-cell shift for each. For a
 * rotation each point's byte index is found once; a shift adds the same
 * offset to all of them. Points that could leave the map are dropped. */
static sc_pose
coarse(sc_matcher *mt, const sc_map *m, sc_pose guess)
{
  int32_t n = (int32_t)ceil(mt->window_m * 1000 / m->res_mm);
  int32_t size = m->size;
  int32_t half = m->half;
  const uint8_t *lik = m->likelihood;
  const int32_t *xs = mt->xs;
  const int32_t *ys = mt->ys;
  int32_t *bases = mt->bases;
  int32_t count = mt->n;
  int32_t best_score = -1;
  sc_pose best = guess;
  int32_t steps = (int32_t)round(mt->window / mt->step);
  for (int32_t k = -steps; k <= steps; k++) {
    double th = guess.theta + k * mt->step;
    int32_t c = sc_qcos(th);
    int32_t s = sc_qsin(th);
    int32_t nb = 0;
    for (int32_t q = 0; q < count; q++) {
      int32_t x = xs[q];
      int32_t y = ys[q];
      int32_t i = ((guess.x + ((c * x - s * y) >> SC_Q)) >> SC_SHIFT) + half;
      int32_t j = ((guess.y + ((s * x + c * y) >> SC_Q)) >> SC_SHIFT) + half;
      if (i >= n && j >= n && i < size - n && j < size - n) bases[nb++] = j * size + i;
    }
    for (int32_t dj = -n; dj <= n; dj++) {
      for (int32_t di = -n; di <= n; di++) {
        int32_t off = dj * size + di;
        int32_t total = 0;
        for (int32_t q = 0; q < nb; q++) total += lik[bases[q] + off];
        if (total > best_score) {
          best_score = total;
          best.x = guess.x + di * SC_SUB;
          best.y = guess.y + dj * SC_SUB;
          best.theta = th;
        }
      }
    }
  }
  return best;
}

static const int32_t DX[6] = {1, -1, 0, 0, 0, 0};
static const int32_t DY[6] = {0, 0, 1, -1, 0, 0};
static const double DTH[6] = {0.0, 0.0, 0.0, 0.0, 1.0, -1.0};

/* A hill climb, halving the step six times; at most MAX_MOVES moves a step
 * (a poor match could otherwise wander for hundreds) */
static sc_pose
refine(sc_matcher *mt, const sc_map *m, sc_pose pose)
{
  int32_t best = sc_matcher_score(mt, m, pose);
  int32_t dl = SC_SUB / 2;
  double da = mt->step / 2;
  for (int r = 0; r < 6; r++) {
    int32_t moves = 0;
    bool improved = true;
    while (improved) {
      improved = false;
      for (int q = 0; q < 6 && moves < SC_MATCH_MAX_MOVES; q++) {
        sc_pose cand = {pose.x + DX[q] * dl, pose.y + DY[q] * dl, pose.theta + DTH[q] * da};
        int32_t sc = sc_matcher_score(mt, m, cand);
        if (sc > best) {
          best = sc;
          pose = cand;
          improved = true;
          moves++;
        }
      }
    }
    dl /= 2;
    da /= 2;
  }
  mt->last_score = best / (255.0 * 256 * mt->n);
  return pose;
}

sc_pose
sc_matcher_match(sc_matcher *mt, const sc_map *m, const int32_t *xs, const int32_t *ys, int32_t n, sc_pose guess)
{
  thin(mt, xs, ys, n);
  sc_pose best = coarse(mt, m, guess);
  return refine(mt, m, best);
}

/*
 * The SLAM service: what firmware/ruby/slam-standalone's Brain does with the
 * X2's bytes and the odometry (parse them into rotations, run SLAM on each
 * with the odometry interpolated to the middle of the rotation), and the
 * planner, shared by three callers:
 *
 *   the Ruby VM      sc_odometry, sc_current, sc_blocked, sc_plan_request,
 *                    sc_plan_state, sc_path, sc_take_stats
 *   the X2 task      sc_feed (a SLAM step: tens of ms)
 *   the planner task sc_plan_run (up to a few hundred ms)
 *
 * The port's lock guards what they share: the odometry history, the last
 * scan and pose (copied after each step, so the VM never waits for one), the
 * plan request and its result, and the counters. The SLAM state itself is
 * the X2 task's alone. The planner reads the map while the X2 task writes it:
 * single bytes and cell bounds, so a plan sees the map at worst one scan
 * older in places, which does it no harm.
 *
 * On a PC (ports/posix) the same calls run one after the other on one thread.
 */
#include <math.h>
#include <string.h>

#include "../include/slam_core.h"

#define HISTORY 128 /* odometry samples kept (1.28 s at 10 ms) */
#define MAX_SCAN SC_X2_MAX_POINTS

static bool started;
static sc_map map;
static sc_matcher matcher;
static sc_slam slam;
static sc_x2 *x2;
static sc_planner planner;

/* the odometry history: a ring, oldest at h_first (guarded) */
static int32_t h_t[HISTORY];
static double h_x[HISTORY], h_y[HISTORY], h_th[HISTORY];
static int32_t h_first, h_n;
static sc_fpose h_last;

/* what the X2 task hands over after each step (guarded) */
static bool snap_started;
static sc_fpose snap_pose, snap_odom;
static int32_t snap_scan_ms = -1;
static int32_t *snap_x, *snap_y;
static int32_t snap_n;
static sc_stats stats;

/* the plan request and its result (guarded) */
static int32_t plan_state = SC_PLAN_IDLE;
static double req_sx, req_sy, req_gx, req_gy;
static int32_t *req_oi, *req_oj;
static int32_t req_n;

/* the time of the bytes sc_feed is parsing (the X2 task's) */
static int32_t feed_t_ms;
static int32_t feed_rotations;

bool
sc_start(int32_t res_mm, double size_m, double offset_deg, int32_t min_mm, int32_t max_mm)
{
  if (started) return true;
  x2 = sc_port_alloc(sizeof(sc_x2));
  snap_x = sc_port_alloc(sizeof(int32_t) * MAX_SCAN);
  snap_y = sc_port_alloc(sizeof(int32_t) * MAX_SCAN);
  req_oi = sc_port_alloc(sizeof(int32_t) * MAX_SCAN);
  req_oj = sc_port_alloc(sizeof(int32_t) * MAX_SCAN);
  if (!x2 || !snap_x || !snap_y || !req_oi || !req_oj || !sc_map_init(&map, res_mm, size_m)) goto fail;
  if (!sc_matcher_init(&matcher, 0.15, 8.0, 1.0, 180)) {
    sc_map_free(&map);
    goto fail;
  }
  sc_x2_init(x2, res_mm, offset_deg, min_mm, max_mm);
  sc_slam_init(&slam, &map, &matcher);
  sc_planner_init(&planner, 75, 60, 150, 1000, 500);
  started = true;
  return true;

fail:
  sc_port_free(x2);
  sc_port_free(snap_x);
  sc_port_free(snap_y);
  sc_port_free(req_oi);
  sc_port_free(req_oj);
  x2 = NULL;
  snap_x = snap_y = req_oi = req_oj = NULL;
  return false;
}

bool
sc_started_service(void)
{
  return started;
}

void
sc_odometry(int32_t t_ms, double x, double y, double theta)
{
  sc_port_lock();
  int32_t k;
  if (h_n < HISTORY) {
    k = (h_first + h_n) % HISTORY;
    h_n++;
  } else {
    k = h_first;
    h_first = (h_first + 1) % HISTORY;
  }
  h_t[k] = t_ms;
  h_x[k] = x;
  h_y[k] = y;
  h_th[k] = theta;
  h_last.x = x;
  h_last.y = y;
  h_last.theta = theta;
  sc_port_unlock();
}

/* The odometry at t_ms, interpolated (the nearest end outside the history) */
static sc_fpose
odom_at(int32_t t_ms)
{
  sc_fpose p;
  sc_port_lock();
  int32_t n = h_n;
  if (n == 0) {
    p = h_last;
  } else {
#define AT(i) ((h_first + (i)) % HISTORY)
    int32_t a = AT(0);
    int32_t z = AT(n - 1);
    if (t_ms <= h_t[a]) {
      p.x = h_x[a];
      p.y = h_y[a];
      p.theta = h_th[a];
    } else if (t_ms >= h_t[z]) {
      p.x = h_x[z];
      p.y = h_y[z];
      p.theta = h_th[z];
    } else {
      int32_t k = 1;
      while (h_t[AT(k)] < t_ms) k++;
      int32_t ia = AT(k - 1);
      int32_t ib = AT(k);
      int32_t ta = h_t[ia];
      int32_t tb = h_t[ib];
      double f = tb == ta ? 0.0 : (double)(t_ms - ta) / (tb - ta);
      p.x = h_x[ia] + (h_x[ib] - h_x[ia]) * f;
      p.y = h_y[ia] + (h_y[ib] - h_y[ia]) * f;
      p.theta = h_th[ia] + (h_th[ib] - h_th[ia]) * f;
    }
#undef AT
  }
  sc_port_unlock();
  return p;
}

/* A rotation the X2's bytes completed: a SLAM step, then the hand-over */
static void
on_rotation(void *ctx, const int32_t *xs, const int32_t *ys, int32_t n, int32_t freq10)
{
  (void)ctx;
  int32_t mid = feed_t_ms - sc_x2_period_ms(freq10) / 2;
  sc_fpose odom = odom_at(mid);
  int64_t t0 = sc_port_now_us();
  sc_slam_process(&slam, xs, ys, n, odom);
  int32_t us = (int32_t)(sc_port_now_us() - t0);
  feed_rotations++;

  sc_port_lock();
  snap_started = slam.started;
  snap_pose = slam.pose;
  snap_odom = slam.odom;
  snap_scan_ms = feed_t_ms;
  snap_n = n < MAX_SCAN ? n : MAX_SCAN;
  memcpy(snap_x, xs, sizeof(int32_t) * snap_n);
  memcpy(snap_y, ys, sizeof(int32_t) * snap_n);
  stats.scans = slam.scans;
  stats.rejected = slam.rejected;
  stats.score = slam.score;
  stats.matched = slam.matched;
  stats.last_step_us = us;
  if (us > stats.max_step_us) stats.max_step_us = us;
  sc_port_unlock();
}

int32_t
sc_feed(const uint8_t *bytes, int32_t n, int32_t t_ms)
{
  if (!started) return 0;
  feed_t_ms = t_ms;
  feed_rotations = 0;
  sc_x2_feed(x2, bytes, n, on_rotation, NULL);
  sc_port_lock();
  stats.packets = x2->packets;
  stats.errors = x2->errors;
  stats.dropped = x2->dropped;
  sc_port_unlock();
  return feed_rotations;
}

bool
sc_slam_started(void)
{
  sc_port_lock();
  bool s = snap_started;
  sc_port_unlock();
  return s;
}

sc_fpose
sc_current(sc_fpose odom_now)
{
  sc_port_lock();
  sc_fpose p = snap_started ? sc_compose(snap_pose, sc_relative(snap_odom, odom_now)) : odom_now;
  sc_port_unlock();
  return p;
}

int32_t
sc_last_scan_ms(void)
{
  sc_port_lock();
  int32_t t = snap_scan_ms;
  sc_port_unlock();
  return t;
}

bool
sc_blocked(double ahead_m, double half_m)
{
  if (!started) return false;
  int32_t lim = sc_map_m_to_u(&map, ahead_m);
  int32_t half = sc_map_m_to_u(&map, half_m);
  bool hit = false;
  sc_port_lock();
  for (int32_t k = 0; k < snap_n; k++) {
    int32_t x = snap_x[k];
    int32_t y = snap_y[k];
    if (x > 0 && x < lim && y < half && y > -half) {
      hit = true;
      break;
    }
  }
  sc_port_unlock();
  return hit;
}

bool
sc_plan_request(double px, double py, double ptheta, double gx, double gy)
{
  if (!started) return false;
  sc_port_lock();
  if (plan_state == SC_PLAN_BUSY) {
    sc_port_unlock();
    return false;
  }
  /* the last scan's points as cells, to keep away from */
  int32_t c = sc_qcos(ptheta);
  int32_t s = sc_qsin(ptheta);
  int32_t ux = sc_map_m_to_u(&map, px);
  int32_t uy = sc_map_m_to_u(&map, py);
  for (int32_t k = 0; k < snap_n; k++) {
    int32_t x = snap_x[k];
    int32_t y = snap_y[k];
    req_oi[k] = sc_map_cell(&map, ux + ((c * x - s * y) >> SC_Q));
    req_oj[k] = sc_map_cell(&map, uy + ((s * x + c * y) >> SC_Q));
  }
  req_n = snap_n;
  req_sx = px;
  req_sy = py;
  req_gx = gx;
  req_gy = gy;
  plan_state = SC_PLAN_BUSY;
  sc_port_unlock();
  sc_port_plan_requested();
  return true;
}

void
sc_plan_run(void)
{
  sc_port_lock();
  bool busy = plan_state == SC_PLAN_BUSY;
  sc_port_unlock();
  if (!busy) return;

  /* req_* stay as they are while BUSY: no one else writes them */
  int64_t t0 = sc_port_now_us();
  bool found = sc_planner_plan(&planner, &map, req_sx, req_sy, req_gx, req_gy, req_oi, req_oj, req_n);
  int32_t us = (int32_t)(sc_port_now_us() - t0);

  sc_port_lock();
  plan_state = found ? SC_PLAN_FOUND : SC_PLAN_NONE;
  stats.plans++;
  stats.last_plan_us = us;
  if (us > stats.max_plan_us) stats.max_plan_us = us;
  sc_port_unlock();
}

int32_t
sc_plan_state(void)
{
  sc_port_lock();
  int32_t s = plan_state;
  sc_port_unlock();
  return s;
}

int32_t
sc_path(double *xs, double *ys, int32_t max)
{
  sc_port_lock();
  int32_t n = plan_state == SC_PLAN_FOUND ? planner.path_n : 0;
  int32_t m = n < max ? n : max;
  if (m > 0) {
    memcpy(xs, planner.path_x, sizeof(double) * m);
    memcpy(ys, planner.path_y, sizeof(double) * m);
  }
  sc_port_unlock();
  return n;
}

sc_stats
sc_take_stats(void)
{
  sc_port_lock();
  sc_stats s = stats;
  stats.max_step_us = 0;
  stats.max_plan_us = 0;
  stats.max_backlog = 0;
  sc_port_unlock();
  return s;
}

void
sc_count_lidar_bytes(uint32_t n, int32_t backlog)
{
  sc_port_lock();
  stats.lidar_bytes += n;
  if (backlog > stats.max_backlog) stats.max_backlog = backlog;
  sc_port_unlock();
}

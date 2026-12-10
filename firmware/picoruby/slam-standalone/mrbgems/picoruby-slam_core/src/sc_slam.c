/*
 * IntSlam::Slam (firmware/ruby/slam-standalone/slam/int_slam.rb): each scan
 * is matched against the map from where odometry says the rover went since
 * the last one, and the map grows from the corrected pose. No loop closure.
 */
#include <math.h>

#include "../include/slam_core.h"

void
sc_slam_init(sc_slam *s, sc_map *map, sc_matcher *matcher)
{
  sc_fpose zero = {0.0, 0.0, 0.0};
  s->map = map;
  s->matcher = matcher;
  s->pose = zero;
  s->odom = zero;
  s->inserted = zero;
  s->started = false;
  s->matched = false;
  s->scans = 0;
  s->rejected = 0;
  s->score = 0.0;
}

static void
insert(sc_slam *s, const int32_t *xs, const int32_t *ys, int32_t n)
{
  sc_pose p = {sc_map_m_to_u(s->map, s->pose.x), sc_map_m_to_u(s->map, s->pose.y), s->pose.theta};
  sc_map_insert(s->map, p, xs, ys, n);
  s->inserted = s->pose;
}

/* One turn of the LiDAR (robot frame, U), taken at odometry odom */
void
sc_slam_process(sc_slam *s, const int32_t *xs, const int32_t *ys, int32_t n, sc_fpose odom)
{
  s->scans++;
  if (!s->started) {
    s->started = true;
    s->pose = odom;
    s->odom = odom;
    insert(s, xs, ys, n);
    s->score = 1.0;
    s->matched = true;
    return;
  }

  sc_fpose guess = sc_compose(s->pose, sc_relative(s->odom, odom));
  s->odom = odom;
  s->matched = false;
  s->score = 0.0;
  sc_fpose found = guess;
  if (n >= SC_SLAM_MIN_POINTS && !sc_map_empty(s->map)) {
    sc_pose g = {sc_map_m_to_u(s->map, guess.x), sc_map_m_to_u(s->map, guess.y), guess.theta};
    sc_pose at = sc_matcher_match(s->matcher, s->map, xs, ys, n, g);
    s->score = s->matcher->last_score;
    s->matched = s->score >= SC_SLAM_MIN_SCORE;
    found.x = sc_map_u_to_m(s->map, at.x);
    found.y = sc_map_u_to_m(s->map, at.y);
    found.theta = at.theta;
  }
  if (!s->matched) s->rejected++;
  s->pose = s->matched ? found : guess;
  if (!s->matched) return;

  bool moved = sc_distance(s->inserted, s->pose) > SC_SLAM_INSERT_DISTANCE_M ||
               fabs(sc_wrap(s->pose.theta - s->inserted.theta)) > SC_SLAM_INSERT_ANGLE;
  if (moved) insert(s, xs, ys, n);
}

/* Where the rover is now, given the odometry now */
sc_fpose
sc_slam_current(const sc_slam *s, sc_fpose odom_now)
{
  return sc_compose(s->pose, sc_relative(s->odom, odom_now));
}

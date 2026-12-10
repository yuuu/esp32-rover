/*
 * slam_core: firmware/ruby/slam-standalone's SLAM, X2 parser and planner in C,
 * for PicoRuby (whose VM is far too slow for their per-point loops), with the
 * rover's other time-critical parts: the X2's UART read on a FreeRTOS task of
 * its own, the planner on another, 20 kHz motor PWM and a Wi-Fi access point.
 *
 * The algorithms (sc_map, sc_matcher, sc_slam, sc_x2, sc_planner) are
 * slam/int_slam.rb, slam/x2_parser.rb and slam/planner.rb of
 * firmware/ruby/slam-standalone step by step, Integer for Integer: given the
 * same bytes and odometry they give the same poses, maps and paths
 * (test/compare.rb checks it). Ruby's Integer division and modulo round
 * toward minus infinity, C's toward zero: sc_fdiv / sc_fmod stand in where a
 * value can be negative.
 *
 * Lengths are in U, 1/256 of a cell; angles of a pose in radians; the cos and
 * sin of an angle are scaled by 2**SC_Q.
 *
 * sc_service.c holds them together as one SLAM service that three callers
 * share: the Ruby VM (odometry, the pose, plan requests), the X2 task (bytes)
 * and the planner task (plans). The port (ports/esp32 on the rover,
 * ports/posix on a PC) supplies the lock, the clock, the memory and the tasks.
 */
#ifndef SLAM_CORE_H_
#define SLAM_CORE_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define SC_SUB 256
#define SC_SHIFT 8
#define SC_Q 14

/* Ruby's Integer#/ and #% (toward minus infinity) */
static inline int32_t
sc_fdiv(int32_t a, int32_t b)
{
  int32_t q = a / b;
  if ((a % b != 0) && ((a < 0) != (b < 0))) q--;
  return q;
}

static inline int32_t
sc_fmod(int32_t a, int32_t b)
{
  int32_t r = a % b;
  if (r != 0 && ((r < 0) != (b < 0))) r += b;
  return r;
}

int32_t sc_qcos(double a);
int32_t sc_qsin(double a);

/* A pose in U and radians (IntSlam::Pose) */
typedef struct {
  int32_t x, y;
  double theta;
} sc_pose;

/* A pose in metres and radians (IntSlam::FPose) */
typedef struct {
  double x, y, theta;
} sc_fpose;

double sc_wrap(double a);
sc_fpose sc_compose(sc_fpose a, sc_fpose delta);
sc_fpose sc_relative(sc_fpose a, sc_fpose other);
double sc_distance(sc_fpose a, sc_fpose b);

/* ------------------------------------------------------------------ map */

#define SC_MAP_HIT 9
#define SC_MAP_MISS (-4)
#define SC_MAP_LIMIT 50
#define SC_MAP_OCCUPIED 15
#define SC_MAP_SIGMA_M 0.05

/* The occupancy grid (IntSlam::Map): log-odds times 10 in bytes, offset by
 * 128, and the likelihood field in bytes */
typedef struct {
  int32_t size, half, res_mm;
  uint8_t *log_odds, *likelihood, *stamped;
  /* the cells seen so far: i0..i1, j0..j1 (i1 < i0 while none) */
  volatile int32_t i0, j0, i1, j1;
  int32_t nk;
  int16_t *kdx, *kdy;
  uint8_t *kw;
} sc_map;

bool sc_map_init(sc_map *m, int32_t res_mm, double size_m);
void sc_map_free(sc_map *m);
int32_t sc_map_to_u(const sc_map *m, int32_t mm);
int32_t sc_map_m_to_u(const sc_map *m, double metres);
double sc_map_u_to_m(const sc_map *m, int32_t u);
int32_t sc_map_cell(const sc_map *m, int32_t u);
double sc_map_center_m(const sc_map *m, int32_t i);
bool sc_map_occupied(const sc_map *m, int32_t i, int32_t j);
bool sc_map_unknown(const sc_map *m, int32_t i, int32_t j);
bool sc_map_empty(const sc_map *m);
void sc_map_insert(sc_map *m, sc_pose pose, const int32_t *xs, const int32_t *ys, int32_t n);

/* -------------------------------------------------------------- matcher */

#define SC_MATCH_MAX_MOVES 10

/* Correlative scan matching (IntSlam::Matcher) */
typedef struct {
  double window_m, window, step;
  int32_t max_points;
  double last_score;
  int32_t *xs, *ys, *bases;
  int32_t n;
} sc_matcher;

bool sc_matcher_init(sc_matcher *mt, double window_m, double window_deg, double step_deg, int32_t max_points);
void sc_matcher_free(sc_matcher *mt);
sc_pose sc_matcher_match(sc_matcher *mt, const sc_map *m, const int32_t *xs, const int32_t *ys, int32_t n,
                         sc_pose guess);
int32_t sc_matcher_score(const sc_matcher *mt, const sc_map *m, sc_pose pose);

/* ----------------------------------------------------------------- slam */

#define SC_SLAM_MIN_SCORE 0.25
#define SC_SLAM_MIN_POINTS 60
#define SC_SLAM_INSERT_DISTANCE_M 0.05
#define SC_SLAM_INSERT_ANGLE (5.0 * 3.14159265358979323846 / 180)

/* Scan-to-map SLAM (IntSlam::Slam) */
typedef struct {
  sc_map *map;
  sc_matcher *matcher;
  sc_fpose pose, odom, inserted;
  bool started, matched;
  int32_t scans, rejected;
  double score;
} sc_slam;

void sc_slam_init(sc_slam *s, sc_map *map, sc_matcher *matcher);
void sc_slam_process(sc_slam *s, const int32_t *xs, const int32_t *ys, int32_t n, sc_fpose odom);
sc_fpose sc_slam_current(const sc_slam *s, sc_fpose odom_now);

/* ------------------------------------------------------------------- X2 */

#define SC_X2_FULL (360 * 64)
#define SC_X2_TABLE_STEP 4
#define SC_X2_TABLE (SC_X2_FULL / SC_X2_TABLE_STEP)
#define SC_X2_MAX_TABLE_MM 8000
#define SC_X2_BUF 2048
#define SC_X2_MAX_POINTS 2048

/* Called with each rotation the bytes completed: robot-frame points in U and
 * the scan frequency in 0.1 Hz */
typedef void (*sc_x2_rotation_fn)(void *ctx, const int32_t *xs, const int32_t *ys, int32_t n, int32_t freq10);

/* The X2's byte stream into rotations (X2Parser) */
typedef struct {
  int32_t offset, min_mm, max_mm, res_mm;
  int16_t cos_t[SC_X2_TABLE], sin_t[SC_X2_TABLE];
  int16_t corr[SC_X2_MAX_TABLE_MM + 1];
  uint8_t buf[SC_X2_BUF];
  int32_t len;
  int32_t xs[SC_X2_MAX_POINTS], ys[SC_X2_MAX_POINTS];
  int32_t n, freq10, errors, packets, dropped;
  bool started;
} sc_x2;

void sc_x2_init(sc_x2 *p, int32_t res_mm, double offset_deg, int32_t min_mm, int32_t max_mm);
void sc_x2_feed(sc_x2 *p, const uint8_t *bytes, int32_t n, sc_x2_rotation_fn fn, void *ctx);
int32_t sc_x2_period_ms(int32_t freq10);

/* -------------------------------------------------------------- planner */

#define SC_PLAN_STEP 10
#define SC_PLAN_DIAG 14
#define SC_PLAN_INF (1 << 28)
#define SC_PLAN_NEAR_COST 200
#define SC_PLAN_BAND_COST 30
#define SC_PLAN_UNKNOWN_COST 10
#define SC_PLAN_BLOCKED (-1)

/* A* over the map with the walls inflated (Planner) */
typedef struct {
  int32_t radius, margin, band, near_mm, pad;
  int32_t i0, j0, w, h;
  double *path_x, *path_y;
  int32_t path_n, path_cap;
  /* work buffers for a window of cap cells */
  int32_t cap;
  int32_t *dist, *best, *from;
  int16_t *cost;
  uint8_t *done;
  int32_t *heap_p, *heap_v;
  int32_t heap_n, heap_cap;
  int32_t *cells;
  int32_t cells_n, cells_cap;
  bool out_of_memory;
} sc_planner;

void sc_planner_init(sc_planner *pl, int32_t radius_mm, int32_t margin_mm, int32_t band_mm, int32_t near_mm,
                     int32_t pad_mm);
void sc_planner_free(sc_planner *pl);
bool sc_planner_plan(sc_planner *pl, const sc_map *m, double sx, double sy, double gx, double gy,
                     const int32_t *oi, const int32_t *oj, int32_t on);

/* -------------------------------------------------------------- service */

enum { SC_PLAN_IDLE = 0, SC_PLAN_BUSY = 1, SC_PLAN_FOUND = 2, SC_PLAN_NONE = 3 };

typedef struct {
  int32_t scans, rejected, packets, errors, dropped, plans;
  double score;
  bool matched;
  int32_t last_step_us, max_step_us, max_plan_us, last_plan_us;
  /* the X2's bytes waiting in the UART after a read, at most */
  int32_t max_backlog;
  uint32_t lidar_bytes;
} sc_stats;

/* Allocates the map and the rest. false when out of memory */
bool sc_start(int32_t res_mm, double size_m, double offset_deg, int32_t min_mm, int32_t max_mm);
bool sc_started_service(void);
/* The wheel odometry at t_ms: the X2's rotations are placed by it */
void sc_odometry(int32_t t_ms, double x, double y, double theta);
/* The X2's bytes that came at t_ms: runs SLAM on each rotation they complete;
 * answers how many */
int32_t sc_feed(const uint8_t *bytes, int32_t n, int32_t t_ms);
/* Whether a scan has been taken in (the map has started) */
bool sc_slam_started(void);
/* Where the rover is, given the odometry now: the last scan's pose moved on
 * by the odometry since (the odometry itself before the first scan) */
sc_fpose sc_current(sc_fpose odom_now);
/* The time of the last scan (-1 before the first) */
int32_t sc_last_scan_ms(void);
/* Whether a point of the last scan is ahead (x in 0..ahead_m) within half_m
 * either side */
bool sc_blocked(double ahead_m, double half_m);
/* Asks for a path from (px, py) to (gx, gy), keeping away from the last scan
 * placed at pose (px, py, ptheta) too. false while one is being planned */
bool sc_plan_request(double px, double py, double ptheta, double gx, double gy);
/* Plans what was asked (the planner task, or the caller on a PC) */
void sc_plan_run(void);
int32_t sc_plan_state(void);
/* The path found: copies at most max points, answers how many there are */
int32_t sc_path(double *xs, double *ys, int32_t max);
/* The counters, and the longest times since the last call */
sc_stats sc_take_stats(void);
/* The port read n of the X2's bytes, and backlog more were waiting */
void sc_count_lidar_bytes(uint32_t n, int32_t backlog);

/* ----------------------------------------------------------------- port */

/* Called once, when the VM starts (the gem's init) */
void sc_port_init(void);
void sc_port_lock(void);
void sc_port_unlock(void);
int64_t sc_port_now_us(void);
/* Large blocks (PSRAM on the rover) */
void *sc_port_alloc(size_t size);
void sc_port_free(void *p);
/* A plan was asked for: run sc_plan_run (now, or on the planner task) */
void sc_port_plan_requested(void);

/* The X2's UART, read on a task of its own. Before slam_core_lidar_slam the
 * bytes are kept for slam_core_lidar_read (teaching sends them to the host);
 * after it they go to sc_feed. */
bool sc_port_lidar_start(int uart, int rx_pin, int baud);
int32_t sc_port_lidar_read(uint8_t *buf, int32_t max);
void sc_port_lidar_slam(void);
/* Starts the planner's task, if the port has one */
bool sc_port_planner_start(void);

/* 20 kHz PWM (the motor driver's inputs): answers a channel, -1 on failure */
int sc_port_pwm_init(int pin, int freq_hz);
/* permille: 0 (low) to 1000 (high all the time) */
void sc_port_pwm_set(int channel, int permille);

/* A string in NVS (namespace "rover"), which a reflash keeps: get answers
 * its length (-1: none) and copies at most len - 1 bytes, NUL-terminated */
int sc_port_nvs_get(const char *key, char *buf, size_t len);
bool sc_port_nvs_set(const char *key, const char *value);
bool sc_port_nvs_erase(const char *key);

/* internal RAM free, at least free since boot, its largest block; PSRAM free */
void sc_port_memory(int32_t out[5]);

/* The rover's own access point: answers its address in buf, false on failure */
bool sc_port_wifi_ap(const char *ssid, const char *password, int channel, int max_conn, char *buf, size_t len);

#ifdef __cplusplus
}
#endif

#endif /* SLAM_CORE_H_ */

/*
 * SlamCore for PicoRuby (the mruby VM). One module, as the hardware is one:
 *
 *   SlamCore.now_ms                          the clock the X2 task stamps with
 *   SlamCore.lidar_start(uart, rx_pin, baud) start reading the X2
 *   SlamCore.lidar_read(max)                 its bytes, before start (teaching)
 *   SlamCore.start(res_mm, size_m, offset_deg, min_mm, max_mm)
 *                                            the map, SLAM on the X2's rotations, the planner
 *   SlamCore.odometry(t_ms, x, y, theta)     the wheel odometry (every control period)
 *   SlamCore.started?                        whether a scan has been taken in
 *   SlamCore.current(x, y, theta)            [x, y, theta]: where the rover is, given the odometry now
 *   SlamCore.last_scan_ms                    when the last scan was taken (-1: none yet)
 *   SlamCore.blocked?(ahead_m, half_m)       whether the last scan has a point ahead
 *   SlamCore.plan(x, y, theta, gx, gy)       ask for a path (false while one is being planned)
 *   SlamCore.plan_state                      PLAN_IDLE, PLAN_BUSY, PLAN_FOUND or PLAN_NONE
 *   SlamCore.path                            [xs, ys] of the path found
 *   SlamCore.stats                           the counters and the longest times since the last call
 *   SlamCore.feed(bytes, t_ms)               X2 bytes from Ruby (a PC: the rover reads its own)
 *   SlamCore.pwm_init(pin, freq_hz)          a PWM channel, high (100 %) from the start
 *   SlamCore.pwm_set(channel, permille)
 *   SlamCore.nvs_get(key) / nvs_set(key, value) / nvs_erase(key)
 *                                            a short string in NVS (namespace "rover"), kept over a reflash
 *   SlamCore.memory                          [internal free, internal at least, its largest block, PSRAM free,
 *                                            the VM task's stack never used yet] (bytes)
 *   SlamCore.wifi_ap(ssid, password, channel, max_conn)  the access point's address, or nil
 */
#include <mruby.h>
#include <mruby/array.h>
#include <mruby/string.h>
#include <mruby/variable.h>

#include <stdlib.h>

static mrb_value
f_now_ms(mrb_state *mrb, mrb_value self)
{
  return mrb_int_value(mrb, (mrb_int)(int32_t)(sc_port_now_us() / 1000));
}

static mrb_value
f_lidar_start(mrb_state *mrb, mrb_value self)
{
  mrb_int uart, pin, baud;
  mrb_get_args(mrb, "iii", &uart, &pin, &baud);
  return mrb_bool_value(sc_port_lidar_start((int)uart, (int)pin, (int)baud));
}

static mrb_value
f_lidar_read(mrb_state *mrb, mrb_value self)
{
  mrb_int max;
  mrb_get_args(mrb, "i", &max);
  if (max <= 0) return mrb_str_new(mrb, NULL, 0);
  mrb_value s = mrb_str_new(mrb, NULL, max);
  int32_t n = sc_port_lidar_read((uint8_t *)RSTRING_PTR(s), (int32_t)max);
  mrb_str_resize(mrb, s, n);
  return s;
}

static mrb_value
f_start(mrb_state *mrb, mrb_value self)
{
  mrb_int res_mm, min_mm, max_mm;
  mrb_float size_m, offset_deg;
  mrb_get_args(mrb, "iffii", &res_mm, &size_m, &offset_deg, &min_mm, &max_mm);
  if (!sc_start((int32_t)res_mm, size_m, offset_deg, (int32_t)min_mm, (int32_t)max_mm)) {
    mrb_raise(mrb, E_RUNTIME_ERROR, "SlamCore: no memory for the map");
  }
  if (!sc_port_planner_start()) mrb_raise(mrb, E_RUNTIME_ERROR, "SlamCore: no memory for the planner task");
  sc_port_lidar_slam();
  return mrb_true_value();
}

static mrb_value
f_feed(mrb_state *mrb, mrb_value self)
{
  mrb_value bytes;
  mrb_int t_ms;
  mrb_get_args(mrb, "Si", &bytes, &t_ms);
  return mrb_int_value(mrb, sc_feed((const uint8_t *)RSTRING_PTR(bytes), (int32_t)RSTRING_LEN(bytes), (int32_t)t_ms));
}

static mrb_value
f_odometry(mrb_state *mrb, mrb_value self)
{
  mrb_int t_ms;
  mrb_float x, y, th;
  mrb_get_args(mrb, "ifff", &t_ms, &x, &y, &th);
  sc_odometry((int32_t)t_ms, x, y, th);
  return mrb_nil_value();
}

static mrb_value
f_started_p(mrb_state *mrb, mrb_value self)
{
  return mrb_bool_value(sc_slam_started());
}

static mrb_value
f_current(mrb_state *mrb, mrb_value self)
{
  mrb_float x, y, th;
  mrb_get_args(mrb, "fff", &x, &y, &th);
  sc_fpose o = {x, y, th};
  sc_fpose p = sc_current(o);
  mrb_value a = mrb_ary_new_capa(mrb, 3);
  mrb_ary_push(mrb, a, mrb_float_value(mrb, p.x));
  mrb_ary_push(mrb, a, mrb_float_value(mrb, p.y));
  mrb_ary_push(mrb, a, mrb_float_value(mrb, p.theta));
  return a;
}

static mrb_value
f_last_scan_ms(mrb_state *mrb, mrb_value self)
{
  return mrb_int_value(mrb, sc_last_scan_ms());
}

static mrb_value
f_blocked_p(mrb_state *mrb, mrb_value self)
{
  mrb_float ahead, half;
  mrb_get_args(mrb, "ff", &ahead, &half);
  return mrb_bool_value(sc_blocked(ahead, half));
}

static mrb_value
f_plan(mrb_state *mrb, mrb_value self)
{
  mrb_float x, y, th, gx, gy;
  mrb_get_args(mrb, "fffff", &x, &y, &th, &gx, &gy);
  return mrb_bool_value(sc_plan_request(x, y, th, gx, gy));
}

static mrb_value
f_plan_state(mrb_state *mrb, mrb_value self)
{
  return mrb_int_value(mrb, sc_plan_state());
}

static mrb_value
f_path(mrb_state *mrb, mrb_value self)
{
  int32_t n = sc_path(NULL, NULL, 0);
  mrb_value ax = mrb_ary_new_capa(mrb, n);
  mrb_value ay = mrb_ary_new_capa(mrb, n);
  if (n > 0) {
    double *xs = mrb_malloc(mrb, sizeof(double) * 2 * n);
    double *ys = xs + n;
    n = sc_path(xs, ys, n);
    int ai = mrb_gc_arena_save(mrb);
    for (int32_t k = 0; k < n; k++) {
      mrb_ary_push(mrb, ax, mrb_float_value(mrb, xs[k]));
      mrb_ary_push(mrb, ay, mrb_float_value(mrb, ys[k]));
      mrb_gc_arena_restore(mrb, ai);
    }
    mrb_free(mrb, xs);
  }
  mrb_value a = mrb_ary_new_capa(mrb, 2);
  mrb_ary_push(mrb, a, ax);
  mrb_ary_push(mrb, a, ay);
  return a;
}

static mrb_value
f_stats(mrb_state *mrb, mrb_value self)
{
  sc_stats s = sc_take_stats();
  mrb_value a = mrb_ary_new_capa(mrb, 14);
  mrb_ary_push(mrb, a, mrb_int_value(mrb, s.scans));
  mrb_ary_push(mrb, a, mrb_int_value(mrb, s.rejected));
  mrb_ary_push(mrb, a, mrb_float_value(mrb, s.score));
  mrb_ary_push(mrb, a, mrb_bool_value(s.matched));
  mrb_ary_push(mrb, a, mrb_int_value(mrb, s.packets));
  mrb_ary_push(mrb, a, mrb_int_value(mrb, s.errors));
  mrb_ary_push(mrb, a, mrb_int_value(mrb, s.last_step_us));
  mrb_ary_push(mrb, a, mrb_int_value(mrb, s.max_step_us));
  mrb_ary_push(mrb, a, mrb_int_value(mrb, s.plans));
  mrb_ary_push(mrb, a, mrb_int_value(mrb, s.last_plan_us));
  mrb_ary_push(mrb, a, mrb_int_value(mrb, s.max_plan_us));
  mrb_ary_push(mrb, a, mrb_int_value(mrb, (mrb_int)s.lidar_bytes));
  mrb_ary_push(mrb, a, mrb_int_value(mrb, s.max_backlog));
  mrb_ary_push(mrb, a, mrb_int_value(mrb, s.dropped));
  return a;
}

static mrb_value
f_pwm_init(mrb_state *mrb, mrb_value self)
{
  mrb_int pin, freq;
  mrb_get_args(mrb, "ii", &pin, &freq);
  int ch = sc_port_pwm_init((int)pin, (int)freq);
  if (ch < 0) mrb_raisef(mrb, E_RUNTIME_ERROR, "SlamCore: no PWM on GPIO%d", (int)pin);
  return mrb_int_value(mrb, ch);
}

static mrb_value
f_pwm_set(mrb_state *mrb, mrb_value self)
{
  mrb_int ch, permille;
  mrb_get_args(mrb, "ii", &ch, &permille);
  sc_port_pwm_set((int)ch, (int)permille);
  return mrb_nil_value();
}

static mrb_value
f_nvs_get(mrb_state *mrb, mrb_value self)
{
  char *key;
  mrb_get_args(mrb, "z", &key);
  char buf[64];
  int n = sc_port_nvs_get(key, buf, sizeof(buf));
  return n < 0 ? mrb_nil_value() : mrb_str_new(mrb, buf, n);
}

static mrb_value
f_nvs_set(mrb_state *mrb, mrb_value self)
{
  char *key, *value;
  mrb_get_args(mrb, "zz", &key, &value);
  return mrb_bool_value(sc_port_nvs_set(key, value));
}

static mrb_value
f_nvs_erase(mrb_state *mrb, mrb_value self)
{
  char *key;
  mrb_get_args(mrb, "z", &key);
  return mrb_bool_value(sc_port_nvs_erase(key));
}

static mrb_value
f_memory(mrb_state *mrb, mrb_value self)
{
  int32_t m[5];
  sc_port_memory(m);
  mrb_value a = mrb_ary_new_capa(mrb, 5);
  for (int k = 0; k < 5; k++) mrb_ary_push(mrb, a, mrb_int_value(mrb, m[k]));
  return a;
}

static mrb_value
f_wifi_ap(mrb_state *mrb, mrb_value self)
{
  char *ssid, *password;
  mrb_int channel, max_conn;
  mrb_get_args(mrb, "zzii", &ssid, &password, &channel, &max_conn);
  char addr[20];
  if (!sc_port_wifi_ap(ssid, password, (int)channel, (int)max_conn, addr, sizeof(addr))) return mrb_nil_value();
  return mrb_str_new_cstr(mrb, addr);
}

void
mrb_picoruby_slam_core_gem_init(mrb_state *mrb)
{
  sc_port_init();
  struct RClass *m = mrb_define_module(mrb, "SlamCore");
  mrb_define_const(mrb, m, "PLAN_IDLE", mrb_fixnum_value(SC_PLAN_IDLE));
  mrb_define_const(mrb, m, "PLAN_BUSY", mrb_fixnum_value(SC_PLAN_BUSY));
  mrb_define_const(mrb, m, "PLAN_FOUND", mrb_fixnum_value(SC_PLAN_FOUND));
  mrb_define_const(mrb, m, "PLAN_NONE", mrb_fixnum_value(SC_PLAN_NONE));
  mrb_define_module_function(mrb, m, "now_ms", f_now_ms, MRB_ARGS_NONE());
  mrb_define_module_function(mrb, m, "lidar_start", f_lidar_start, MRB_ARGS_REQ(3));
  mrb_define_module_function(mrb, m, "lidar_read", f_lidar_read, MRB_ARGS_REQ(1));
  mrb_define_module_function(mrb, m, "start", f_start, MRB_ARGS_REQ(5));
  mrb_define_module_function(mrb, m, "feed", f_feed, MRB_ARGS_REQ(2));
  mrb_define_module_function(mrb, m, "odometry", f_odometry, MRB_ARGS_REQ(4));
  mrb_define_module_function(mrb, m, "started?", f_started_p, MRB_ARGS_NONE());
  mrb_define_module_function(mrb, m, "current", f_current, MRB_ARGS_REQ(3));
  mrb_define_module_function(mrb, m, "last_scan_ms", f_last_scan_ms, MRB_ARGS_NONE());
  mrb_define_module_function(mrb, m, "blocked?", f_blocked_p, MRB_ARGS_REQ(2));
  mrb_define_module_function(mrb, m, "plan", f_plan, MRB_ARGS_REQ(5));
  mrb_define_module_function(mrb, m, "plan_state", f_plan_state, MRB_ARGS_NONE());
  mrb_define_module_function(mrb, m, "path", f_path, MRB_ARGS_NONE());
  mrb_define_module_function(mrb, m, "stats", f_stats, MRB_ARGS_NONE());
  mrb_define_module_function(mrb, m, "pwm_init", f_pwm_init, MRB_ARGS_REQ(2));
  mrb_define_module_function(mrb, m, "pwm_set", f_pwm_set, MRB_ARGS_REQ(2));
  mrb_define_module_function(mrb, m, "nvs_get", f_nvs_get, MRB_ARGS_REQ(1));
  mrb_define_module_function(mrb, m, "nvs_set", f_nvs_set, MRB_ARGS_REQ(2));
  mrb_define_module_function(mrb, m, "nvs_erase", f_nvs_erase, MRB_ARGS_REQ(1));
  mrb_define_module_function(mrb, m, "memory", f_memory, MRB_ARGS_NONE());
  mrb_define_module_function(mrb, m, "wifi_ap", f_wifi_ap, MRB_ARGS_REQ(4));
}

void
mrb_picoruby_slam_core_gem_final(mrb_state *mrb)
{
}

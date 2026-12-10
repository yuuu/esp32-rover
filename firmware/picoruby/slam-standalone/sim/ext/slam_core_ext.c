/*
 * SlamCore for CRuby: the same module the mrbgem gives PicoRuby
 * (mrbgems/picoruby-slam_core/src/mruby/slam_core.c), on the posix port, with
 * a few methods more for sim/run.rb and test/compare.rb (_defer_plans,
 * _run_plan, _slam_pose, _map_bytes).
 */
#include <ruby.h>

#include "../../mrbgems/picoruby-slam_core/src/sc_map.c"
#include "../../mrbgems/picoruby-slam_core/src/sc_matcher.c"
#include "../../mrbgems/picoruby-slam_core/src/sc_planner.c"
#include "../../mrbgems/picoruby-slam_core/src/sc_service.c"
#include "../../mrbgems/picoruby-slam_core/src/sc_slam.c"
#include "../../mrbgems/picoruby-slam_core/src/sc_x2.c"
#include "../../mrbgems/picoruby-slam_core/ports/posix/slam_core_port.c"

static VALUE
f_start(VALUE self, VALUE res_mm, VALUE size_m, VALUE offset_deg, VALUE min_mm, VALUE max_mm)
{
  if (!sc_start(NUM2INT(res_mm), NUM2DBL(size_m), NUM2DBL(offset_deg), NUM2INT(min_mm), NUM2INT(max_mm))) {
    rb_raise(rb_eNoMemError, "SlamCore: out of memory for the map");
  }
  return Qtrue;
}

static VALUE
f_feed(VALUE self, VALUE bytes, VALUE t_ms)
{
  StringValue(bytes);
  return INT2NUM(sc_feed((const uint8_t *)RSTRING_PTR(bytes), (int32_t)RSTRING_LEN(bytes), NUM2INT(t_ms)));
}

static VALUE
f_odometry(VALUE self, VALUE t_ms, VALUE x, VALUE y, VALUE th)
{
  sc_odometry(NUM2INT(t_ms), NUM2DBL(x), NUM2DBL(y), NUM2DBL(th));
  return Qnil;
}

static VALUE
f_started_p(VALUE self)
{
  return sc_slam_started() ? Qtrue : Qfalse;
}

static VALUE
pose_ary(sc_fpose p)
{
  return rb_ary_new_from_args(3, DBL2NUM(p.x), DBL2NUM(p.y), DBL2NUM(p.theta));
}

static VALUE
f_current(VALUE self, VALUE x, VALUE y, VALUE th)
{
  sc_fpose o = {NUM2DBL(x), NUM2DBL(y), NUM2DBL(th)};
  return pose_ary(sc_current(o));
}

static VALUE
f_last_scan_ms(VALUE self)
{
  return INT2NUM(sc_last_scan_ms());
}

static VALUE
f_blocked_p(VALUE self, VALUE ahead, VALUE half)
{
  return sc_blocked(NUM2DBL(ahead), NUM2DBL(half)) ? Qtrue : Qfalse;
}

static VALUE
f_plan(VALUE self, VALUE px, VALUE py, VALUE pth, VALUE gx, VALUE gy)
{
  return sc_plan_request(NUM2DBL(px), NUM2DBL(py), NUM2DBL(pth), NUM2DBL(gx), NUM2DBL(gy)) ? Qtrue : Qfalse;
}

static VALUE
f_plan_state(VALUE self)
{
  return INT2NUM(sc_plan_state());
}

static VALUE
f_path(VALUE self)
{
  int32_t n = sc_path(NULL, NULL, 0);
  double *xs = ALLOC_N(double, n > 0 ? n : 1);
  double *ys = ALLOC_N(double, n > 0 ? n : 1);
  n = sc_path(xs, ys, n);
  VALUE ax = rb_ary_new_capa(n);
  VALUE ay = rb_ary_new_capa(n);
  for (int32_t k = 0; k < n; k++) {
    rb_ary_push(ax, DBL2NUM(xs[k]));
    rb_ary_push(ay, DBL2NUM(ys[k]));
  }
  xfree(xs);
  xfree(ys);
  return rb_ary_new_from_args(2, ax, ay);
}

static VALUE
f_stats(VALUE self)
{
  sc_stats s = sc_take_stats();
  VALUE a = rb_ary_new_capa(14);
  rb_ary_push(a, INT2NUM(s.scans));
  rb_ary_push(a, INT2NUM(s.rejected));
  rb_ary_push(a, DBL2NUM(s.score));
  rb_ary_push(a, s.matched ? Qtrue : Qfalse);
  rb_ary_push(a, INT2NUM(s.packets));
  rb_ary_push(a, INT2NUM(s.errors));
  rb_ary_push(a, INT2NUM(s.last_step_us));
  rb_ary_push(a, INT2NUM(s.max_step_us));
  rb_ary_push(a, INT2NUM(s.plans));
  rb_ary_push(a, INT2NUM(s.last_plan_us));
  rb_ary_push(a, INT2NUM(s.max_plan_us));
  rb_ary_push(a, UINT2NUM(s.lidar_bytes));
  rb_ary_push(a, INT2NUM(s.max_backlog));
  rb_ary_push(a, INT2NUM(s.dropped));
  return a;
}

static VALUE
f_now_ms(VALUE self)
{
  return INT2NUM((int32_t)(sc_port_now_us() / 1000));
}

static VALUE
f_memory(VALUE self)
{
  return rb_ary_new_from_args(4, INT2NUM(0), INT2NUM(0), INT2NUM(0), INT2NUM(0));
}

/* sim/run.rb --plan-ms: plans wait for _run_plan, as on the rover's task */
static VALUE
f_defer_plans(VALUE self, VALUE on)
{
  sc_posix_defer_plans = RTEST(on);
  return on;
}

static VALUE
f_run_plan(VALUE self)
{
  sc_plan_run();
  return Qnil;
}

/* test/compare.rb: the last scan's pose, and the map's bytes */
static VALUE
f_slam_pose(VALUE self)
{
  return pose_ary(slam.pose);
}

static VALUE
f_map_bytes(VALUE self)
{
  if (!started) return Qnil;
  long n = (long)map.size * map.size;
  return rb_ary_new_from_args(2, rb_str_new((const char *)map.log_odds, n), rb_str_new((const char *)map.likelihood, n));
}

void
Init_slam_core(void)
{
  VALUE m = rb_define_module("SlamCore");
  rb_define_const(m, "PLAN_IDLE", INT2NUM(SC_PLAN_IDLE));
  rb_define_const(m, "PLAN_BUSY", INT2NUM(SC_PLAN_BUSY));
  rb_define_const(m, "PLAN_FOUND", INT2NUM(SC_PLAN_FOUND));
  rb_define_const(m, "PLAN_NONE", INT2NUM(SC_PLAN_NONE));
  rb_define_module_function(m, "start", f_start, 5);
  rb_define_module_function(m, "feed", f_feed, 2);
  rb_define_module_function(m, "odometry", f_odometry, 4);
  rb_define_module_function(m, "started?", f_started_p, 0);
  rb_define_module_function(m, "current", f_current, 3);
  rb_define_module_function(m, "last_scan_ms", f_last_scan_ms, 0);
  rb_define_module_function(m, "blocked?", f_blocked_p, 2);
  rb_define_module_function(m, "plan", f_plan, 5);
  rb_define_module_function(m, "plan_state", f_plan_state, 0);
  rb_define_module_function(m, "path", f_path, 0);
  rb_define_module_function(m, "stats", f_stats, 0);
  rb_define_module_function(m, "now_ms", f_now_ms, 0);
  rb_define_module_function(m, "memory", f_memory, 0);
  rb_define_module_function(m, "_defer_plans", f_defer_plans, 1);
  rb_define_module_function(m, "_run_plan", f_run_plan, 0);
  rb_define_module_function(m, "_slam_pose", f_slam_pose, 0);
  rb_define_module_function(m, "_map_bytes", f_map_bytes, 0);
}

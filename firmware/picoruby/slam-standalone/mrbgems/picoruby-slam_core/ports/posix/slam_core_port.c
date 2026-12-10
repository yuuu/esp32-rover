/*
 * slam_core on a PC: one thread, no hardware. A plan runs as soon as it is
 * asked for, or, with sc_posix_defer_plans set, when the caller runs it
 * (sim/run.rb --plan-ms, to see the navigator wait for it as on the rover);
 * the X2's bytes come from the caller (SlamCore.feed, from a simulated
 * rover); PWM and Wi-Fi do nothing.
 */
#include <stdlib.h>
#include <string.h>
#include <stdio.h>
#include <time.h>

#include "../../include/slam_core.h"

void sc_port_init(void) {}
void sc_port_lock(void) {}
void sc_port_unlock(void) {}

int64_t
sc_port_now_us(void)
{
  struct timespec ts;
  clock_gettime(CLOCK_MONOTONIC, &ts);
  return (int64_t)ts.tv_sec * 1000000 + ts.tv_nsec / 1000;
}

void *
sc_port_alloc(size_t size)
{
  return malloc(size);
}

void
sc_port_free(void *p)
{
  free(p);
}

bool sc_posix_defer_plans;

void
sc_port_plan_requested(void)
{
  if (!sc_posix_defer_plans) sc_plan_run();
}

bool
sc_port_lidar_start(int uart, int rx_pin, int baud)
{
  (void)uart;
  (void)rx_pin;
  (void)baud;
  return true;
}

int32_t
sc_port_lidar_read(uint8_t *buf, int32_t max)
{
  (void)buf;
  (void)max;
  return 0;
}

void sc_port_lidar_slam(void) {}

bool
sc_port_planner_start(void)
{
  return true;
}

int
sc_port_pwm_init(int pin, int freq_hz)
{
  (void)freq_hz;
  return pin;
}

void
sc_port_pwm_set(int channel, int permille)
{
  (void)channel;
  (void)permille;
}

/* one key is all the rover keeps */
static char nvs_key[16], nvs_value[64];
static bool nvs_set;

int
sc_port_nvs_get(const char *key, char *buf, size_t len)
{
  if (!nvs_set || strcmp(key, nvs_key) != 0) return -1;
  snprintf(buf, len, "%s", nvs_value);
  return (int)strlen(nvs_value);
}

bool
sc_port_nvs_set(const char *key, const char *value)
{
  snprintf(nvs_key, sizeof(nvs_key), "%s", key);
  snprintf(nvs_value, sizeof(nvs_value), "%s", value);
  nvs_set = true;
  return true;
}

bool
sc_port_nvs_erase(const char *key)
{
  if (nvs_set && strcmp(key, nvs_key) == 0) nvs_set = false;
  return true;
}

void
sc_port_memory(int32_t out[5])
{
  out[0] = out[1] = out[2] = out[3] = out[4] = 0;
}

bool
sc_port_wifi_ap(const char *ssid, const char *password, int channel, int max_conn, char *buf, size_t len)
{
  (void)ssid;
  (void)password;
  (void)channel;
  (void)max_conn;
  (void)buf;
  (void)len;
  return false;
}

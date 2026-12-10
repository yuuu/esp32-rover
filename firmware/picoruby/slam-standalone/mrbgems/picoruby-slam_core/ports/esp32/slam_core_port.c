/*
 * slam_core on the rover (ESP-IDF, built into R2P2-ESP32's picoruby-esp32
 * component).
 *
 * The Ruby VM runs on core 0 (R2P2's picoruby_task, priority 1) with Wi-Fi.
 * Core 1 is slam_core's:
 *
 *   slam_x2   (priority 6) reads the X2's UART; before SlamCore.start the
 *             bytes wait in a ring for SlamCore.lidar_read (teaching sends
 *             them to the host), after it each read goes to sc_feed, which
 *             runs a SLAM step on every rotation completed (tens of ms)
 *   slam_plan (priority 3) runs a plan when one is asked for (up to a few
 *             hundred ms); the X2 task preempts it
 *
 * So neither the X2 nor the planner ever holds up the VM's 10 ms wheel loop,
 * and a long plan never holds up SLAM. The UART driver's buffer (8 KB, more
 * than a second of the X2) carries the bytes over a long step.
 *
 * Large blocks (the map, the planner's buffers) go to PSRAM.
 */
#include <string.h>

#include "driver/ledc.h"
#include "driver/uart.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "nvs.h"

#if defined(USE_WIFI)
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_wifi.h"
#endif

#include "../../include/slam_core.h"

static const char *TAG = "slam_core";

#define SLAM_CORE_ID 1
#define X2_TASK_PRIO 6
#define PLAN_TASK_PRIO 3
#define X2_TASK_STACK 8192
#define PLAN_TASK_STACK 6144
#define UART_RX_BUF 8192
#define READ_CHUNK 1024
#define READ_WAIT_MS 20
#define RAW_RING 8192
/* what the X2 sends at its default speed (the bytes waiting in the UART
 * after a read came this long before it) */
#define X2_BYTES_PER_S 6850

static SemaphoreHandle_t lock;
static StaticSemaphore_t lock_buf;

void
sc_port_init(void)
{
  if (!lock) lock = xSemaphoreCreateMutexStatic(&lock_buf);
}

void
sc_port_lock(void)
{
  xSemaphoreTake(lock, portMAX_DELAY);
}

void
sc_port_unlock(void)
{
  xSemaphoreGive(lock);
}

int64_t
sc_port_now_us(void)
{
  return esp_timer_get_time();
}

void *
sc_port_alloc(size_t size)
{
  void *p = heap_caps_malloc(size, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  if (!p) p = heap_caps_malloc(size, MALLOC_CAP_8BIT);
  return p;
}

void
sc_port_free(void *p)
{
  heap_caps_free(p);
}

/* ---------------------------------------------------------------- the X2 */

static int x2_uart = -1;
static TaskHandle_t x2_task;
static volatile bool slam_mode;
static uint8_t *ring;
static int32_t ring_head, ring_len; /* guarded by lock */

static void
ring_put(const uint8_t *b, int32_t n)
{
  sc_port_lock();
  for (int32_t k = 0; k < n; k++) {
    int32_t at = (ring_head + ring_len) % RAW_RING;
    ring[at] = b[k];
    if (ring_len < RAW_RING) {
      ring_len++;
    } else {
      ring_head = (ring_head + 1) % RAW_RING; /* full: the oldest go */
    }
  }
  sc_port_unlock();
}

int32_t
sc_port_lidar_read(uint8_t *buf, int32_t max)
{
  if (!ring) return 0;
  sc_port_lock();
  int32_t n = ring_len < max ? ring_len : max;
  for (int32_t k = 0; k < n; k++) buf[k] = ring[(ring_head + k) % RAW_RING];
  ring_head = (ring_head + n) % RAW_RING;
  ring_len -= n;
  sc_port_unlock();
  return n;
}

static void
x2_loop(void *arg)
{
  (void)arg;
  static uint8_t buf[READ_CHUNK];
  for (;;) {
    int n = uart_read_bytes(x2_uart, buf, READ_CHUNK, pdMS_TO_TICKS(READ_WAIT_MS));
    if (n <= 0) continue;

    size_t left = 0;
    uart_get_buffered_data_len(x2_uart, &left);
    sc_count_lidar_bytes((uint32_t)n, (int32_t)left);
    if (slam_mode) {
      int32_t t_ms = (int32_t)(esp_timer_get_time() / 1000) - (int32_t)(left * 1000 / X2_BYTES_PER_S);
      sc_feed(buf, n, t_ms);
    } else {
      ring_put(buf, n);
    }
  }
}

bool
sc_port_lidar_start(int uart, int rx_pin, int baud)
{
  if (x2_task) return true;
  sc_port_init();
  ring = heap_caps_malloc(RAW_RING, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  if (!ring) ring = heap_caps_malloc(RAW_RING, MALLOC_CAP_8BIT);
  if (!ring) return false;

  uart_config_t cfg = {
    .baud_rate = baud,
    .data_bits = UART_DATA_8_BITS,
    .parity = UART_PARITY_DISABLE,
    .stop_bits = UART_STOP_BITS_1,
    .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
    .source_clk = UART_SCLK_DEFAULT,
  };
  esp_err_t err = uart_driver_install(uart, UART_RX_BUF, 0, 0, NULL, 0);
  if (err == ESP_OK) err = uart_param_config(uart, &cfg);
  if (err == ESP_OK) err = uart_set_pin(uart, UART_PIN_NO_CHANGE, rx_pin, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
  if (err != ESP_OK) {
    ESP_LOGE(TAG, "UART%d on GPIO%d: %s", uart, rx_pin, esp_err_to_name(err));
    return false;
  }
  x2_uart = uart;
  if (xTaskCreatePinnedToCore(x2_loop, "slam_x2", X2_TASK_STACK, NULL, X2_TASK_PRIO, &x2_task, SLAM_CORE_ID) != pdPASS) {
    ESP_LOGE(TAG, "no memory for the X2 task");
    x2_task = NULL;
    return false;
  }
  return true;
}

void
sc_port_lidar_slam(void)
{
  slam_mode = true;
}

/* ----------------------------------------------------------- the planner */

static TaskHandle_t plan_task;

static void
plan_loop(void *arg)
{
  (void)arg;
  for (;;) {
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    sc_plan_run();
  }
}

bool
sc_port_planner_start(void)
{
  if (plan_task) return true;
  sc_port_init();
  if (xTaskCreatePinnedToCore(plan_loop, "slam_plan", PLAN_TASK_STACK, NULL, PLAN_TASK_PRIO, &plan_task,
                              SLAM_CORE_ID) != pdPASS) {
    ESP_LOGE(TAG, "no memory for the planner task");
    plan_task = NULL;
    return false;
  }
  return true;
}

void
sc_port_plan_requested(void)
{
  if (plan_task) {
    xTaskNotifyGive(plan_task);
  } else {
    sc_plan_run(); /* no task: plan here */
  }
}

/* ------------------------------------------------------------------- PWM */

/* LEDC timer 1, and the channels from the top: picoruby-pwm takes timer 0
 * and the channels from 0. 10 bits at 20 kHz (80 MHz / 2**10 = 78 kHz at
 * most). */
#define PWM_TIMER LEDC_TIMER_1
#define PWM_BITS LEDC_TIMER_10_BIT
#define PWM_FULL (1 << 10)

static int next_channel = LEDC_CHANNEL_MAX - 1;
static bool timer_ready;

int
sc_port_pwm_init(int pin, int freq_hz)
{
  if (next_channel < 0) return -1;
  if (!timer_ready) {
    ledc_timer_config_t t = {
      .speed_mode = LEDC_LOW_SPEED_MODE,
      .timer_num = PWM_TIMER,
      .duty_resolution = PWM_BITS,
      .freq_hz = freq_hz,
      .clk_cfg = LEDC_AUTO_CLK,
    };
    esp_err_t err = ledc_timer_config(&t);
    if (err != ESP_OK) {
      ESP_LOGE(TAG, "PWM timer at %d Hz: %s", freq_hz, esp_err_to_name(err));
      return -1;
    }
    timer_ready = true;
  }
  ledc_channel_config_t c = {
    .gpio_num = pin,
    .speed_mode = LEDC_LOW_SPEED_MODE,
    .channel = next_channel,
    .timer_sel = PWM_TIMER,
    .intr_type = LEDC_INTR_DISABLE,
    .duty = PWM_FULL, /* high: the driver brakes */
    .hpoint = 0,
  };
  esp_err_t err = ledc_channel_config(&c);
  if (err != ESP_OK) {
    ESP_LOGE(TAG, "PWM on GPIO%d: %s", pin, esp_err_to_name(err));
    return -1;
  }
  return next_channel--;
}

void
sc_port_pwm_set(int channel, int permille)
{
  if (channel < 0 || channel >= LEDC_CHANNEL_MAX) return;
  if (permille < 0) permille = 0;
  if (permille > 1000) permille = 1000;
  ledc_set_duty(LEDC_LOW_SPEED_MODE, channel, (uint32_t)(permille * PWM_FULL / 1000));
  ledc_update_duty(LEDC_LOW_SPEED_MODE, channel);
}

/* -------------------------------------------------------------------- NVS */

/* R2P2's setup() has nvs_flash_init()ed the default partition */
#define NVS_NAMESPACE "rover"

int
sc_port_nvs_get(const char *key, char *buf, size_t len)
{
  nvs_handle_t h;
  if (nvs_open(NVS_NAMESPACE, NVS_READONLY, &h) != ESP_OK) return -1;
  size_t n = 0;
  int ret = -1;
  if (nvs_get_str(h, key, NULL, &n) == ESP_OK && n > 0 && n <= len) {
    if (nvs_get_str(h, key, buf, &n) == ESP_OK) ret = (int)n - 1;
  }
  nvs_close(h);
  return ret;
}

bool
sc_port_nvs_set(const char *key, const char *value)
{
  nvs_handle_t h;
  if (nvs_open(NVS_NAMESPACE, NVS_READWRITE, &h) != ESP_OK) return false;
  bool ok = nvs_set_str(h, key, value) == ESP_OK && nvs_commit(h) == ESP_OK;
  nvs_close(h);
  return ok;
}

bool
sc_port_nvs_erase(const char *key)
{
  nvs_handle_t h;
  if (nvs_open(NVS_NAMESPACE, NVS_READWRITE, &h) != ESP_OK) return false;
  esp_err_t err = nvs_erase_key(h, key);
  bool ok = (err == ESP_OK || err == ESP_ERR_NVS_NOT_FOUND) && nvs_commit(h) == ESP_OK;
  nvs_close(h);
  return ok;
}

/* ----------------------------------------------------------------- memory */

void
sc_port_memory(int32_t out[5])
{
  out[0] = (int32_t)heap_caps_get_free_size(MALLOC_CAP_INTERNAL);
  out[1] = (int32_t)heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL);
  out[2] = (int32_t)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL);
  out[3] = (int32_t)heap_caps_get_free_size(MALLOC_CAP_SPIRAM);
  /* the calling task's (the VM's) stack never used so far, in bytes */
  out[4] = (int32_t)uxTaskGetStackHighWaterMark(NULL);
}

/* ------------------------------------------------------------------ Wi-Fi */

#if defined(USE_WIFI)

bool
sc_port_wifi_ap(const char *ssid, const char *password, int channel, int max_conn, char *buf, size_t len)
{
  esp_err_t err = esp_netif_init();
  if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) goto fail;
  err = esp_event_loop_create_default();
  if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) goto fail;

  esp_netif_t *ap = esp_netif_create_default_wifi_ap();
  if (!ap) {
    ESP_LOGE(TAG, "the access point's netif");
    return false;
  }
  wifi_mode_t mode;
  bool running = esp_wifi_get_mode(&mode) == ESP_OK; /* ESP32::WiFi has it up already */
  if (!running) {
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    err = esp_wifi_init(&cfg);
    if (err != ESP_OK) goto fail;
    mode = WIFI_MODE_NULL;
  }
  err = esp_wifi_set_mode(mode == WIFI_MODE_STA || mode == WIFI_MODE_APSTA ? WIFI_MODE_APSTA : WIFI_MODE_AP);
  if (err != ESP_OK) goto fail;

  wifi_config_t wc = {0};
  strncpy((char *)wc.ap.ssid, ssid, sizeof(wc.ap.ssid) - 1);
  wc.ap.ssid_len = (uint8_t)strlen((char *)wc.ap.ssid);
  strncpy((char *)wc.ap.password, password, sizeof(wc.ap.password) - 1);
  wc.ap.channel = (uint8_t)channel;
  wc.ap.max_connection = (uint8_t)max_conn;
  wc.ap.authmode = password[0] ? WIFI_AUTH_WPA2_PSK : WIFI_AUTH_OPEN;
  wc.ap.pmf_cfg.required = false;
  err = esp_wifi_set_config(WIFI_IF_AP, &wc);
  if (err != ESP_OK) goto fail;
  err = esp_wifi_start();
  if (err != ESP_OK) goto fail;

  esp_netif_ip_info_t ip;
  if (esp_netif_get_ip_info(ap, &ip) != ESP_OK) return false;
  snprintf(buf, len, IPSTR, IP2STR(&ip.ip));
  return true;

fail:
  ESP_LOGE(TAG, "the access point: %s", esp_err_to_name(err));
  return false;
}

#else

bool
sc_port_wifi_ap(const char *ssid, const char *password, int channel, int max_conn, char *buf, size_t len)
{
  (void)ssid;
  (void)password;
  (void)channel;
  (void)max_conn;
  (void)buf;
  (void)len;
  ESP_LOGE(TAG, "Wi-Fi is not in this build: build R2P2-ESP32 with USE_WIFI=1");
  return false;
}

#endif

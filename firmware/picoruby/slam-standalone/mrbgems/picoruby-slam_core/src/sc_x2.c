/*
 * X2Parser (firmware/ruby/slam-standalone/slam/x2_parser.rb): the YDLIDAR
 * X2's byte stream into rotations of robot-frame points in U.
 *
 * Each packet is
 *
 *   PH (0xAA 0x55)  CT  LSN  FSA (2)  LSA (2)  CS (2)  LSN samples (2 each)
 *
 * little-endian. CT bit 0 marks the packet at the start of a rotation (its
 * upper bits are the scan frequency in 0.1 Hz); FSA and LSA are the angles of
 * the first and last sample (bits 15-1, in 1/64 degree); a sample is the
 * distance in 1/4 mm (0: nothing measured). CS is the XOR of every other
 * 16-bit word. The angles are clockwise seen from above.
 */
#include <math.h>
#include <string.h>

#include "../include/slam_core.h"

#define ANGLE_K 21.8
#define ANGLE_D 155.3
#define PI 3.14159265358979323846

void
sc_x2_init(sc_x2 *p, int32_t res_mm, double offset_deg, int32_t min_mm, int32_t max_mm)
{
  memset(p, 0, sizeof(*p));
  p->res_mm = res_mm;
  p->offset = (int32_t)round(offset_deg * 64);
  p->min_mm = min_mm;
  p->max_mm = max_mm;
  for (int32_t k = 0; k < SC_X2_TABLE; k++) {
    double a = k * SC_X2_TABLE_STEP * PI / (180 * 64);
    p->cos_t[k] = (int16_t)round(cos(a) * (1 << SC_Q));
    p->sin_t[k] = (int16_t)round(sin(a) * (1 << SC_Q));
  }
  /* the angle a sample at d mm is off by, in 1/64 degree */
  p->corr[0] = 0;
  for (int32_t d = 1; d <= SC_X2_MAX_TABLE_MM; d++) {
    p->corr[d] = (int16_t)round(atan(ANGLE_K * (ANGLE_D - d) / (ANGLE_D * d)) * 180 * 64 / PI);
  }
}

/* How long a rotation took [ms] */
int32_t
sc_x2_period_ms(int32_t freq10)
{
  return freq10 > 0 ? 10000 / freq10 : 140;
}

static inline int32_t
word(const uint8_t *buf, int32_t at)
{
  return buf[at] | (buf[at + 1] << 8);
}

static bool
valid(const uint8_t *buf, int32_t pos, int32_t lsn)
{
  int32_t sum = word(buf, pos) ^ word(buf, pos + 2) ^ word(buf, pos + 4) ^ word(buf, pos + 6);
  for (int32_t k = 0; k < lsn; k++) sum ^= word(buf, pos + 10 + 2 * k);
  return sum == word(buf, pos + 8);
}

static void
finish(sc_x2 *p, sc_x2_rotation_fn fn, void *ctx)
{
  if (p->n > 0) fn(ctx, p->xs, p->ys, p->n, p->freq10);
  p->n = 0;
}

static void
take(sc_x2 *p, const uint8_t *buf, int32_t pos, int32_t lsn, sc_x2_rotation_fn fn, void *ctx)
{
  int32_t ct = buf[pos + 2];
  if ((ct & 1) == 1) {
    if (p->started) finish(p, fn, ctx);
    p->started = true;
    p->freq10 = ct >> 1;
    return;
  }
  if (!p->started || lsn <= 0) return;

  int32_t first = word(buf, pos + 4) >> 1;
  int32_t last = word(buf, pos + 6) >> 1;
  int32_t span = last - first;
  if (span < 0) span += SC_X2_FULL;
  for (int32_t k = 0; k < lsn; k++) {
    int32_t raw = word(buf, pos + 10 + 2 * k);
    int32_t dist = raw >> 2;
    if (dist < p->min_mm || dist > p->max_mm) continue;

    int32_t corr = dist <= SC_X2_MAX_TABLE_MM ? p->corr[dist] : p->corr[SC_X2_MAX_TABLE_MM];
    int32_t deg = first + (lsn > 1 ? span * k / (lsn - 1) : 0) + corr;
    /* the X2 turns clockwise: the robot angle is the offset less it */
    int32_t a = sc_fmod(p->offset - deg, SC_X2_FULL);
    int32_t t = (a / SC_X2_TABLE_STEP) % SC_X2_TABLE;
    if (p->n >= SC_X2_MAX_POINTS) {
      p->dropped++;
      continue;
    }
    p->xs[p->n] = sc_fdiv(((dist * p->cos_t[t]) >> SC_Q) * SC_SUB, p->res_mm);
    p->ys[p->n] = sc_fdiv(((dist * p->sin_t[t]) >> SC_Q) * SC_SUB, p->res_mm);
    p->n++;
  }
}

/* Parses what is in the buffer; keeps what is left (less than a packet) */
static void
parse(sc_x2 *p, sc_x2_rotation_fn fn, void *ctx)
{
  const uint8_t *buf = p->buf;
  int32_t len = p->len;
  int32_t pos = 0;
  while (pos + 1 < len) {
    if (buf[pos] != 0xAA || buf[pos + 1] != 0x55) {
      pos++;
      continue;
    }
    if (pos + 10 > len) break;

    int32_t lsn = buf[pos + 3];
    int32_t size = 10 + lsn * 2;
    if (pos + size > len) break;

    if (valid(buf, pos, lsn)) {
      p->packets++;
      take(p, buf, pos, lsn, fn, ctx);
      pos += size;
    } else {
      p->errors++;
      pos += 2;
    }
  }
  memmove(p->buf, p->buf + pos, (size_t)(len - pos));
  p->len = len - pos;
}

/* Takes bytes as they come, in any pieces; calls fn with each rotation they
 * complete */
void
sc_x2_feed(sc_x2 *p, const uint8_t *bytes, int32_t n, sc_x2_rotation_fn fn, void *ctx)
{
  while (n > 0) {
    /* what is left after parse is shorter than a packet (at most 519 bytes) */
    int32_t room = SC_X2_BUF - p->len;
    int32_t c = n < room ? n : room;
    memcpy(p->buf + p->len, bytes, (size_t)c);
    p->len += c;
    bytes += c;
    n -= c;
    parse(p, fn, ctx);
  }
}

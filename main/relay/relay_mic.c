// SPDX-FileCopyrightText: 2026 airplay-esp32 contributors
// SPDX-License-Identifier: GPL-3.0-or-later
//
// Bench microphone on the Relay-EH main module: latency and glitches heard
// at a speaker, against the audio this board sent. See relay_mic.h.
//
// Two rings, both indexed by a running sample number at 44.1 kHz:
//   mic: what the microphone heard, timed by the I2S receive interrupt,
//        fitted to a line so jitter in the interrupt drops out;
//   ref: what was sent, with the time each chunk is due to be heard.
// The analysis task finds the delay between them by cross-correlation
// (GCC-PHAT, coarse at 1/8 rate then fine at full rate), and with that
// delay compares short frames of the two, band by band, for bursts and
// gaps the source does not have.

#include "relay_mic.h"

#include "cJSON.h"
#include "driver/gpio.h"
#include "driver/i2s_std.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "sdkconfig.h"

#include <inttypes.h>
#include <math.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static const char *TAG = "relay_mic";

#define FS         44100
#define BUF_FRAMES 441 // one DMA buffer: 10 ms exactly
#define BUF_US     10000.0
#define RING       (1u << 18) // 5.9 s, both rings
#define RING_MASK  (RING - 1)
#define CHUNKS     4096
#define NFFT       8192
#define DECIM      8
#define WIN_COARSE 1024 // decimated: 8192 samples, 186 ms of microphone
#define WIN_FULL   4096
#define FINE_SPAN  32
#define LAG_MIN_US (-20000.0)
#define LAG_MAX_US 600000.0
// The microphone audio analysed is this old, so that the source it is
// compared with has certainly been sent.
#define BEHIND_US  300000.0
#define FIT_POINTS 120 // one a second
#define LAT_HIST   2048
#define EVENTS     256
#define GF         256 // glitch frame
#define GHOP       128
#define GHIST      24
#define GBANDS     3

typedef struct {
  uint64_t start;
  double play_us;
} chunk_t;

typedef struct {
  float up_s;
  float lat_ms;
  float conf;
  float lat2_ms;
  float rel2;
  float mic_db;
  float ref_db;
} lat_rec_t;

typedef struct {
  double up_s;
  uint8_t type; // 1 click, 2 dropout, 4 tone (flags say which)
  uint8_t counted;
  uint8_t flags; // tone: 1 residual burst, 2 level drop, 4 phase step
  float db;      // click: how far above the recent floor
  float dur_ms;
  float drop_db;   // tone: deepest fall of the tone
  float phase_deg; // tone: largest phase step
} event_t;

// Tone mode: a test tone of exactly TONE_P samples a period (200.45 Hz).
#define TONE_P   220
#define TONE_H   5
#define TONE_HIS 48
#define MINUTES  240
#define SNAPS    8
#define SNAP_LEN 4410 // 100 ms around an event

typedef struct {
  float up_s;
  float tone_db;  // mean level of the tone at the microphone
  float floor_db; // median residual (noise and anything not the tone)
  float max_click_db;
  float max_drop_db;
  float max_phase_deg;
  float drift_min_us, drift_max_us; // tone phase, as time
  uint32_t events;                  // drops and phase steps
  uint32_t burst_blocks; // residual bursts: not events, often the room
  float lat_min_ms, lat_max_ms, lat_mean_ms;
  uint32_t lat_n; // latency estimates this minute
} minute_t;

static struct {
  i2s_chan_handle_t rx;
  float *mic;
  float *ref;
  volatile uint32_t mic_bufs; // complete buffers in the ring
  volatile uint32_t ovf;
  volatile uint32_t isr_n;
  int64_t isr_t[64];
  // Fit of buffer end time: t = a + b * (k - k0).
  double fit_a, fit_b;
  uint32_t fit_k0;
  bool fit_ok;
  float level_db;

  chunk_t *chunks;
  volatile uint32_t chunk_n;
  uint64_t ref_n;
  uint64_t discont_idx;
  double pred_us;
  bool have_pred;
  uint32_t ref_wrong_rate;
  portMUX_TYPE mux;

  // Analysis.
  float *fa, *fb; // NFFT complex each
  float *tw;      // NFFT/2 complex
  bool locked;
  double lat_us; // last good
  float conf;
  double lat2_us;
  float rel2;
  int64_t lat_at_us;
  double lat_min_us, lat_max_us;
  uint32_t est_ok, est_quiet, est_no_ref, est_low_conf;
  lat_rec_t *lat_hist;
  volatile uint32_t lat_n;
  event_t *events;
  volatile uint32_t event_n;
  uint32_t clicks, click_cands, dropouts;
  float click_db, drop_db;
  float conf_min;
  // Tone mode.
  volatile bool tone_on;
  float tone_amp;
  uint32_t tone_n;
  volatile bool tone_local;
  // Blip mode: silence with a 2.27 ms burst about once a second, for an
  // arrival time that can be read straight off the microphone.
  volatile bool blip_on;
  float blip_amp;
  uint32_t blip_wait; // samples until the next burst
  uint32_t blip_j;    // position in the burst, BLIP_LEN when idle
  bool blip_pending;  // a burst began in the chunk just filled
  uint32_t blip_off;  // at this sample of it
  uint32_t blip_seq;
  struct {
    uint32_t seq;
    int64_t play_us, render_us;
  } blips[16];              // the tone on this board's output, not the radio
  volatile int32_t impulse; // added to one sample of the tone, then cleared
  float noise_amp;          // white noise with the tone, for the latency
  uint32_t noise_state;
  float lp1, lp2, hp1, hp2;
  // Latency estimates this minute.
  double lat_sum;
  float lat_lo, lat_hi;
  uint32_t lat_cnt;
  uint32_t impulses;
  float tone_click_db, tone_drop_db, tone_phase_deg;
  uint32_t tone_events;
  minute_t *minutes;
  volatile uint32_t minute_n;
  float *snaps; // SNAPS x SNAP_LEN
  uint32_t snap_event[SNAPS];
  uint64_t snap_center[SNAPS];
  bool snap_pending[SNAPS];
  bool snap_ready[SNAPS];
} s = {.mux = portMUX_INITIALIZER_UNLOCKED,
       .click_db = 10.0f,
       .drop_db = 12.0f,
       .conf_min = 8.0f,
       .tone_amp = 0.1f,
       .blip_amp = 0.25f,
       .blip_wait = 44100,
       .blip_j = 100,
       .noise_amp = 0.0158f,
       .noise_state = 0x9e3779b9u,
       .tone_click_db = 10.0f,
       .tone_drop_db = 6.0f,
       .tone_phase_deg = 20.0f};

static float s_sin[TONE_P];

// ----------------------------------------------------------------------------
// FFT: radix 2, complex, interleaved, in place, n up to NFFT
// ----------------------------------------------------------------------------

static void fft(float *x, int n, bool inverse) {
  for (int i = 1, j = 0; i < n; i++) {
    int bit = n >> 1;
    for (; j & bit; bit >>= 1) {
      j ^= bit;
    }
    j ^= bit;
    if (i < j) {
      float tr = x[2 * i], ti = x[2 * i + 1];
      x[2 * i] = x[2 * j];
      x[2 * i + 1] = x[2 * j + 1];
      x[2 * j] = tr;
      x[2 * j + 1] = ti;
    }
  }
  for (int len = 2; len <= n; len <<= 1) {
    int half = len >> 1;
    int step = NFFT / len;
    for (int i = 0; i < n; i += len) {
      for (int k = 0; k < half; k++) {
        float wr = s.tw[2 * k * step];
        float wi = s.tw[2 * k * step + 1];
        if (inverse) {
          wi = -wi;
        }
        float *a = &x[2 * (i + k)];
        float *b = &x[2 * (i + k + half)];
        float tr = b[0] * wr - b[1] * wi;
        float ti = b[0] * wi + b[1] * wr;
        b[0] = a[0] - tr;
        b[1] = a[1] - ti;
        a[0] += tr;
        a[1] += ti;
      }
    }
  }
}

// ----------------------------------------------------------------------------
// Microphone
// ----------------------------------------------------------------------------

static bool IRAM_ATTR on_recv(i2s_chan_handle_t h, i2s_event_data_t *e,
                              void *ctx) {
  (void)h;
  (void)e;
  (void)ctx;
  uint32_t n = s.isr_n;
  s.isr_t[n & 63] = esp_timer_get_time();
  s.isr_n = n + 1;
  return false;
}

static bool IRAM_ATTR on_ovf(i2s_chan_handle_t h, i2s_event_data_t *e,
                             void *ctx) {
  (void)h;
  (void)e;
  (void)ctx;
  s.ovf++;
  return false;
}

// Time a microphone sample was captured, esp_timer clock. False before the
// fit has enough points.
static bool mic_time(uint64_t n, double *t_us) {
  portENTER_CRITICAL(&s.mux);
  bool ok = s.fit_ok;
  double a = s.fit_a, b = s.fit_b;
  uint32_t k0 = s.fit_k0;
  portEXIT_CRITICAL(&s.mux);
  if (ok) {
    double k = (double)(n + 1) / BUF_FRAMES - 1.0;
    *t_us = a + b * (k - (double)k0);
  }
  return ok;
}

static void mic_task(void *arg) {
  (void)arg;
  int32_t *buf = heap_caps_malloc(BUF_FRAMES * 4, MALLOC_CAP_INTERNAL);
  // Per second: the buffer that arrived soonest against the nominal 10 ms.
  static double pk[FIT_POINTS], pt[FIT_POINTS];
  int np = 0, pi = 0;
  double best = 1e300;
  uint32_t best_k = 0;
  int in_sec = 0;
  float dc = 0;
  double sq = 0;
  uint32_t reads = 0;
  for (;;) {
    size_t got = 0;
    if (i2s_channel_read(s.rx, buf, BUF_FRAMES * 4, &got, portMAX_DELAY) !=
            ESP_OK ||
        got != BUF_FRAMES * 4) {
      continue;
    }
    // The interrupt counts every buffer, including ones the queue dropped.
    uint32_t k = reads++ + s.ovf;
    int64_t t = s.isr_t[k & 63];
    uint64_t n0 = (uint64_t)k * BUF_FRAMES;
    float bsq = 0;
    for (int i = 0; i < BUF_FRAMES; i++) {
      // 24 bits, left-justified in the 32-bit slot.
      float v = (float)(buf[i] >> 8) * (1.0f / 8388608.0f);
      dc += (v - dc) * 0.0005f;
      float x = v - dc;
      s.mic[(n0 + i) & RING_MASK] = x;
      bsq += x * x;
    }
    sq += bsq;
    s.mic_bufs = k + 1;

    double resid = (double)t - (double)k * BUF_US;
    if (resid < best) {
      best = resid;
      best_k = k;
    }
    if (++in_sec < 100) {
      continue;
    }
    s.level_db = (float)(10.0 * log10(sq / (100.0 * BUF_FRAMES) + 1e-20));
    sq = 0;
    in_sec = 0;
    pk[pi] = best_k;
    pt[pi] = best + (double)best_k * BUF_US;
    pi = (pi + 1) % FIT_POINTS;
    if (np < FIT_POINTS) {
      np++;
    }
    best = 1e300;
    if (np < 3) {
      continue;
    }
    // Least squares over the points, relative to the newest.
    double k0 = pk[(pi + FIT_POINTS - 1) % FIT_POINTS];
    double sx = 0, sy = 0, sxx = 0, sxy = 0;
    for (int j = 0; j < np; j++) {
      double x = pk[j] - k0;
      double y = pt[j];
      sx += x;
      sy += y;
      sxx += x * x;
      sxy += x * y;
    }
    double d = np * sxx - sx * sx;
    if (d <= 0) {
      continue;
    }
    double b = (np * sxy - sx * sy) / d;
    double a = (sy - b * sx) / np;
    portENTER_CRITICAL(&s.mux);
    s.fit_a = a;
    s.fit_b = b;
    s.fit_k0 = (uint32_t)k0;
    s.fit_ok = true;
    portEXIT_CRITICAL(&s.mux);
  }
}

// ----------------------------------------------------------------------------
// Source
// ----------------------------------------------------------------------------

void relay_mic_ref(const int16_t *pcm, size_t frames, uint32_t rate_hz,
                   int64_t play_us) {
  if (s.ref == NULL || frames == 0) {
    return;
  }
  if (s.blip_pending) {
    s.blip_pending = false;
    uint32_t q = s.blip_seq++;
    s.blips[q & 15].play_us =
        play_us + (int64_t)s.blip_off * 1000000 / (int64_t)rate_hz;
    s.blips[q & 15].render_us = esp_timer_get_time();
    s.blips[q & 15].seq = q;
  }
  if (rate_hz != FS) {
    s.ref_wrong_rate++;
    s.have_pred = false;
    return;
  }
  uint64_t n = s.ref_n;
  // The play time each chunk is given jitters a little; follow it slowly,
  // and start over when it jumps.
  double p = (double)play_us;
  bool disc = !s.have_pred || fabs(p - s.pred_us) > 3000.0;
  if (!disc) {
    p = s.pred_us + (p - s.pred_us) / 32.0;
  }
  for (size_t i = 0; i < frames; i++) {
    s.ref[(n + i) & RING_MASK] =
        (float)((int32_t)pcm[2 * i] + pcm[2 * i + 1]) * (0.5f / 32768.0f);
  }
  portENTER_CRITICAL(&s.mux);
  chunk_t *c = &s.chunks[s.chunk_n % CHUNKS];
  c->start = n;
  c->play_us = p;
  if (disc) {
    s.discont_idx = n;
  }
  s.chunk_n++;
  s.ref_n = n + frames;
  portEXIT_CRITICAL(&s.mux);
  s.pred_us = p + (double)frames * 1e6 / FS;
  s.have_pred = true;
}

// The source sample (fractional) due to be heard at t_us. False if it is not
// in the ring, or is across a jump in the stream from `after`.
static bool ref_index_at(double t_us, double *idx) {
  bool ok = false;
  portENTER_CRITICAL(&s.mux);
  uint32_t hi = s.chunk_n;
  uint32_t lo = hi > CHUNKS ? hi - CHUNKS : 0;
  // Only chunks since the last jump: their times rise. Starts always rise.
  if (lo < hi && s.chunks[lo % CHUNKS].start < s.discont_idx) {
    uint32_t a = lo, b = hi; // first chunk at or after the jump in (a, b]
    while (b - a > 1) {
      uint32_t m = a + (b - a) / 2;
      if (s.chunks[m % CHUNKS].start < s.discont_idx) {
        a = m;
      } else {
        b = m;
      }
    }
    lo = b;
  }
  if (lo < hi && s.chunks[lo % CHUNKS].play_us <= t_us) {
    uint32_t a = lo, b = hi; // last chunk with play_us <= t_us in [a, b)
    while (b - a > 1) {
      uint32_t m = a + (b - a) / 2;
      if (s.chunks[m % CHUNKS].play_us <= t_us) {
        a = m;
      } else {
        b = m;
      }
    }
    const chunk_t *c = &s.chunks[a % CHUNKS];
    double i = (double)c->start + (t_us - c->play_us) * FS / 1e6;
    uint64_t end = (a + 1 < hi) ? s.chunks[(a + 1) % CHUNKS].start : s.ref_n;
    uint64_t oldest = s.ref_n > RING - 4096 ? s.ref_n - (RING - 4096) : 0;
    if (i < (double)end + 1 && i >= (double)oldest) {
      *idx = i;
      ok = true;
    }
  }
  portEXIT_CRITICAL(&s.mux);
  return ok;
}

// When source sample `idx` is due to be heard.
static bool ref_play_at(double idx, double *t_us) {
  bool ok = false;
  portENTER_CRITICAL(&s.mux);
  uint32_t hi = s.chunk_n;
  uint32_t lo = hi > CHUNKS ? hi - CHUNKS : 0;
  if (lo < hi && (double)s.chunks[lo % CHUNKS].start <= idx) {
    uint32_t a = lo, b = hi;
    while (b - a > 1) {
      uint32_t m = a + (b - a) / 2;
      if ((double)s.chunks[m % CHUNKS].start <= idx) {
        a = m;
      } else {
        b = m;
      }
    }
    const chunk_t *c = &s.chunks[a % CHUNKS];
    *t_us = c->play_us + (idx - (double)c->start) * 1e6 / FS;
    ok = true;
  }
  portEXIT_CRITICAL(&s.mux);
  return ok;
}

static uint64_t ref_count(void) {
  portENTER_CRITICAL(&s.mux);
  uint64_t n = s.ref_n;
  portEXIT_CRITICAL(&s.mux);
  return n;
}

// ----------------------------------------------------------------------------
// Latency: GCC-PHAT
// ----------------------------------------------------------------------------

// conj(A) * B, each bin divided by its magnitude to the 0.8 (PHAT-beta), with
// the bins under min_bin (and their mirrors) left out; then back to lags.
static void phat(float *a, float *b, int n, int min_bin) {
  for (int k = 0; k < n; k++) {
    int f = k <= n / 2 ? k : n - k;
    float ar = a[2 * k], ai = a[2 * k + 1];
    float br = b[2 * k], bi = b[2 * k + 1];
    float pr = ar * br + ai * bi;
    float pi = ar * bi - ai * br;
    float mag = sqrtf(pr * pr + pi * pi);
    if (f < min_bin || mag < 1e-30f) {
      a[2 * k] = a[2 * k + 1] = 0;
      continue;
    }
    float w = 1.0f / powf(mag, 0.8f);
    a[2 * k] = pr * w;
    a[2 * k + 1] = pi * w;
  }
  fft(a, n, true);
}

static void lat_record(const lat_rec_t *r) {
  s.lat_hist[s.lat_n % LAT_HIST] = *r;
  s.lat_n++;
}

static void estimate(void) {
  uint64_t n_end = (uint64_t)s.mic_bufs * BUF_FRAMES;
  uint64_t behind = (uint64_t)(BEHIND_US * FS / 1e6);
  uint64_t span = WIN_COARSE * DECIM;
  if (n_end < behind + span + 2 * FS) {
    return;
  }
  uint64_t n0 = n_end - behind - span;
  double tm0;
  if (!mic_time(n0, &tm0)) {
    return;
  }
  double ia, ib;
  if (!ref_index_at(tm0 - LAG_MAX_US, &ia) ||
      !ref_index_at(tm0 + (double)span * 1e6 / FS - LAG_MIN_US, &ib) ||
      ib + 2 > (double)ref_count()) {
    s.est_no_ref++;
    return;
  }
  uint64_t i_a = (uint64_t)ia;
  int lr = (int)((ib - ia) / DECIM);
  if (lr > NFFT) {
    lr = NFFT;
  }
  lat_rec_t rec = {.up_s = (float)(tm0 / 1e6)};

  // Coarse, at 1/8 rate.
  memset(s.fa, 0, NFFT * 2 * sizeof(float));
  memset(s.fb, 0, NFFT * 2 * sizeof(float));
  double em = 0, er = 0;
  float mean = 0;
  for (uint64_t i = 0; i < span; i++) {
    mean += s.mic[(n0 + i) & RING_MASK];
  }
  mean /= (float)span;
  for (int j = 0; j < WIN_COARSE; j++) {
    float acc = 0, e = 0;
    for (int d = 0; d < DECIM; d++) {
      float v = s.mic[(n0 + (uint64_t)j * DECIM + d) & RING_MASK] - mean;
      acc += v;
      e += v * v;
    }
    em += e;
    s.fa[2 * j] = acc;
  }
  for (int j = 0; j < lr; j++) {
    float acc = 0, e = 0;
    for (int d = 0; d < DECIM; d++) {
      float v = s.ref[(i_a + (uint64_t)j * DECIM + d) & RING_MASK];
      acc += v;
      e += v * v;
    }
    er += e;
    s.fb[2 * j] = acc;
  }
  rec.mic_db = (float)(10.0 * log10(em / span + 1e-20));
  rec.ref_db = (float)(10.0 * log10(er / ((double)lr * DECIM) + 1e-20));
  if (rec.ref_db < -70.0f) {
    s.est_quiet++;
    return;
  }
  fft(s.fa, NFFT, false);
  fft(s.fb, NFFT, false);
  // 100 Hz at 44100/8/8192 Hz a bin.
  phat(s.fa, s.fb, NFFT, (int)(100.0 * NFFT * DECIM / FS));
  int valid = lr - WIN_COARSE;
  if (valid < 16) {
    s.est_no_ref++;
    return;
  }
  int kc = 0;
  float p1 = -1e30f;
  double ss = 0;
  for (int k = 0; k <= valid; k++) {
    float v = s.fa[2 * k];
    ss += (double)v * v;
    if (v > p1) {
      p1 = v;
      kc = k;
    }
  }
  float rms = (float)sqrt(ss / (valid + 1));
  int guard = (int)(0.002 * FS / DECIM) + 1;
  int k2 = -1;
  float p2 = -1e30f;
  for (int k = 0; k <= valid; k++) {
    if (abs(k - kc) > guard && s.fa[2 * k] > p2) {
      p2 = s.fa[2 * k];
      k2 = k;
    }
  }
  rec.conf = rms > 0 ? p1 / rms : 0;

  // Fine, at full rate, around the coarse lag.
  int64_t fs0 = (int64_t)i_a + (int64_t)kc * DECIM - FINE_SPAN;
  memset(s.fa, 0, NFFT * 2 * sizeof(float));
  memset(s.fb, 0, NFFT * 2 * sizeof(float));
  for (int j = 0; j < WIN_FULL; j++) {
    s.fa[2 * j] = s.mic[(n0 + j) & RING_MASK] - mean;
  }
  for (int j = 0; j < WIN_FULL + 2 * FINE_SPAN; j++) {
    s.fb[2 * j] = s.ref[((uint64_t)fs0 + j) & RING_MASK];
  }
  fft(s.fa, NFFT, false);
  fft(s.fb, NFFT, false);
  phat(s.fa, s.fb, NFFT, (int)(100.0 * NFFT / FS));
  int kf = 0;
  float pf = -1e30f;
  for (int k = 0; k <= 2 * FINE_SPAN; k++) {
    if (s.fa[2 * k] > pf) {
      pf = s.fa[2 * k];
      kf = k;
    }
  }
  double delta = 0;
  if (kf > 0 && kf < 2 * FINE_SPAN) {
    double y0 = s.fa[2 * (kf - 1)], y1 = pf, y2 = s.fa[2 * (kf + 1)];
    double den = y0 - 2 * y1 + y2;
    if (den < 0) {
      delta = 0.5 * (y0 - y2) / den;
    }
  }
  double play;
  if (!ref_play_at((double)fs0 + kf + delta, &play)) {
    s.est_no_ref++;
    return;
  }
  double lat = tm0 - play;
  rec.lat_ms = (float)(lat / 1000.0);
  double play2;
  if (k2 >= 0 && ref_play_at((double)i_a + (double)k2 * DECIM, &play2)) {
    rec.lat2_ms = (float)((tm0 - play2) / 1000.0);
    rec.rel2 = p1 > 0 ? p2 / p1 : 0;
  }
  lat_record(&rec);
  if (rec.conf < s.conf_min) {
    s.est_low_conf++;
    return;
  }
  s.est_ok++;
  {
    float ms = (float)(lat / 1000.0);
    if (s.lat_cnt == 0 || ms < s.lat_lo) {
      s.lat_lo = ms;
    }
    if (s.lat_cnt == 0 || ms > s.lat_hi) {
      s.lat_hi = ms;
    }
    s.lat_sum += ms;
    s.lat_cnt++;
  }
  if (!s.locked || fabs(lat - s.lat_us) > 2000.0) {
    ESP_LOGI(TAG, "Latency %.2f ms (conf %.1f)%s", lat / 1000.0, rec.conf,
             s.locked ? ", moved" : "");
  }
  s.lat_us = lat;
  s.conf = rec.conf;
  s.lat2_us = rec.lat2_ms * 1000.0;
  s.rel2 = rec.rel2;
  s.lat_at_us = esp_timer_get_time();
  if (!s.locked || lat < s.lat_min_us) {
    s.lat_min_us = lat;
  }
  if (!s.locked || lat > s.lat_max_us) {
    s.lat_max_us = lat;
  }
  s.locked = true;
}

// ----------------------------------------------------------------------------
// Clicks and dropouts
// ----------------------------------------------------------------------------

static const int BAND_LO[GBANDS] = {2, 12, 47};
static const int BAND_HI[GBANDS] = {11, 46, 116}; // 0.34-2, 2-8, 8-20 kHz

static struct {
  uint64_t g; // next frame's first microphone sample
  bool run;
  int filled;
  int pos;
  float hm[GBANDS + 1][GHIST]; // log energies; [GBANDS] is 0.34-8 kHz
  float hr[GBANDS + 1][GHIST];
  float floor_db;
  double used_lat;
  // An event in progress.
  int click_frames, drop_frames;
  float click_max, drop_max;
  double click_t, drop_t;
  float win[GF];
  float x[2 * GF];
} g;

static float median16(const float *h, int pos) {
  // Frames 20 to 5 back: clear of the current frame and its overlap.
  float v[16];
  for (int i = 0; i < 16; i++) {
    v[i] = h[(pos + GHIST * 2 - 20 + i) % GHIST];
  }
  for (int i = 1; i < 16; i++) {
    float x = v[i];
    int j = i - 1;
    while (j >= 0 && v[j] > x) {
      v[j + 1] = v[j];
      j--;
    }
    v[j + 1] = x;
  }
  return 0.5f * (v[7] + v[8]);
}

static void add_event(uint8_t type, double t_us, float db, float dur_ms,
                      bool counted) {
  event_t *e = &s.events[s.event_n % EVENTS];
  e->up_s = t_us / 1e6;
  e->type = type;
  e->db = db;
  e->dur_ms = dur_ms;
  e->counted = counted;
  s.event_n++;
  if (counted) {
    ESP_LOGW(TAG, "%s at %.3f s: %.1f dB, %.1f ms",
             type == 1 ? "CLICK" : "DROPOUT", t_us / 1e6, db, dur_ms);
  }
}

static void glitch_reset(uint64_t at) {
  g.g = at;
  g.filled = 0;
  g.click_frames = g.drop_frames = 0;
  g.run = true;
}

static void glitch_frames(void) {
  uint64_t n_end = (uint64_t)s.mic_bufs * BUF_FRAMES;
  // Frames that have all their microphone audio, and a little more.
  uint64_t last = n_end > GF + 2 * BUF_FRAMES ? n_end - GF - 2 * BUF_FRAMES : 0;
  bool fresh = s.locked && esp_timer_get_time() - s.lat_at_us < 10000000;
  if (!fresh) {
    g.run = false;
    return;
  }
  if (!g.run || fabs(s.lat_us - g.used_lat) > 2000.0 || g.g + RING / 2 < last) {
    g.used_lat = s.lat_us;
    glitch_reset(last);
    return;
  }
  const float tiny = 1e-20f;
  while (g.g <= last) {
    double t;
    double j;
    if (!mic_time(g.g, &t) || !ref_index_at(t - g.used_lat, &j)) {
      glitch_reset(g.g + GHOP);
      continue;
    }
    uint64_t r = (uint64_t)(j + 0.5);
    for (int i = 0; i < GF; i++) {
      g.x[2 * i] = s.mic[(g.g + i) & RING_MASK] * g.win[i];
      g.x[2 * i + 1] = s.ref[(r + i) & RING_MASK] * g.win[i];
    }
    fft(g.x, GF, false);
    // Two real spectra out of one complex one.
    float em[GBANDS] = {0}, er[GBANDS] = {0};
    for (int b = 0; b < GBANDS; b++) {
      for (int k = BAND_LO[b]; k <= BAND_HI[b]; k++) {
        float xr = g.x[2 * k], xi = g.x[2 * k + 1];
        float yr = g.x[2 * (GF - k)], yi = g.x[2 * (GF - k) + 1];
        float mr = 0.5f * (xr + yr), mi = 0.5f * (xi - yi);
        float rr = 0.5f * (xi + yi), ri = 0.5f * (yr - xr);
        em[b] += mr * mr + mi * mi;
        er[b] += rr * rr + ri * ri;
      }
    }
    int p = g.pos;
    float lm[GBANDS + 1], lr[GBANDS + 1];
    for (int b = 0; b < GBANDS; b++) {
      lm[b] = 10.0f * log10f(em[b] + tiny);
      lr[b] = 10.0f * log10f(er[b] + tiny);
    }
    lm[GBANDS] = 10.0f * log10f(em[0] + em[1] + tiny);
    lr[GBANDS] = 10.0f * log10f(er[0] + er[1] + tiny);
    for (int b = 0; b <= GBANDS; b++) {
      g.hm[b][p] = lm[b];
      g.hr[b][p] = lr[b];
    }
    if (g.filled == 0 || lm[GBANDS] < g.floor_db) {
      g.floor_db = lm[GBANDS];
    } else {
      g.floor_db += 0.001f; // let the floor rise slowly
    }
    g.pos = (p + 1) % GHIST;
    if (g.filled < 21) {
      g.filled++;
      g.g += GHOP;
      continue;
    }
    float dm[GBANDS + 1], dr[GBANDS + 1], med_m_bb = 0;
    for (int b = 0; b <= GBANDS; b++) {
      float mm = median16(g.hm[b], p);
      dm[b] = lm[b] - mm;
      dr[b] = lr[b] - median16(g.hr[b], p);
      if (b == GBANDS) {
        med_m_bb = mm;
      }
    }
    // A click: both upper bands jump, the source's do not.
    float src = fmaxf(0.0f, fmaxf(dr[1], dr[2]));
    float score = fminf(dm[1], dm[2]) - src;
    if (score >= 6.0f) {
      if (g.click_frames == 0) {
        g.click_t = t;
        g.click_max = score;
      }
      g.click_frames++;
      g.click_max = fmaxf(g.click_max, score);
    } else if (g.click_frames > 0) {
      bool counted = g.click_max >= s.click_db;
      s.click_cands++;
      if (counted) {
        s.clicks++;
      }
      add_event(1, g.click_t, g.click_max,
                (float)(g.click_frames * GHOP * 1000.0 / FS), counted);
      g.click_frames = 0;
    }
    // A dropout: the microphone falls well below its recent level, with room
    // above its floor to see it, and the source does not fall.
    bool drop = dm[GBANDS] <= -s.drop_db && dr[GBANDS] >= -3.0f &&
                med_m_bb - g.floor_db >= s.drop_db + 3.0f &&
                lr[GBANDS] > -80.0f;
    if (drop) {
      if (g.drop_frames == 0) {
        g.drop_t = t;
        g.drop_max = -dm[GBANDS];
      }
      g.drop_frames++;
      g.drop_max = fmaxf(g.drop_max, -dm[GBANDS]);
    } else if (g.drop_frames > 0) {
      if (g.drop_frames >= 3) {
        s.dropouts++;
        add_event(2, g.drop_t, g.drop_max,
                  (float)(g.drop_frames * GHOP * 1000.0 / FS), true);
      }
      g.drop_frames = 0;
    }
    g.g += GHOP;
  }
}

// ----------------------------------------------------------------------------
// Tone mode
// ----------------------------------------------------------------------------

bool relay_mic_tone_on(void) {
  return s.tone_on;
}

bool relay_mic_tone_local(void) {
  return s.tone_local;
}

#define BLIP_LEN 100 // five cycles of 2205 Hz under a Hann window

static void blip_fill(int16_t *pcm, size_t frames) {
  for (size_t i = 0; i < frames; i++) {
    if (s.blip_j >= BLIP_LEN && --s.blip_wait == 0) {
      // Uneven spacing, so a reading a whole burst out shows.
      s.blip_wait = (s.blip_seq & 1) ? 44100 : 48510;
      s.blip_j = 0;
      s.blip_pending = true;
      s.blip_off = (uint32_t)i;
    }
    int16_t v = 0;
    if (s.blip_j < BLIP_LEN) {
      float j = (float)s.blip_j++;
      float w = 0.5f - 0.5f * cosf(6.2831853f * j / BLIP_LEN);
      v = (int16_t)lrintf(s.blip_amp * 32767.0f * w *
                          sinf(6.2831853f * j / 20.0f));
    }
    pcm[2 * i] = v;
    pcm[2 * i + 1] = v;
  }
}

void relay_mic_tone_fill(int16_t *pcm, size_t frames) {
  if (s.blip_on) {
    blip_fill(pcm, frames);
    return;
  }
  float a = s.tone_amp * 32767.0f;
  uint32_t n = s.tone_n;
  int32_t imp = s.impulse;
  if (imp != 0) {
    s.impulse = 0;
    s.impulses++;
  }
  for (size_t i = 0; i < frames; i++) {
    // xorshift32, uniform with unit RMS, then two one-pole low-passes at
    // 1.5 kHz: noise above the coarse search's 2.76 kHz Nyquist would fold
    // over differently in the microphone and the source.
    uint32_t r = s.noise_state;
    r ^= r << 13;
    r ^= r >> 17;
    r ^= r << 5;
    s.noise_state = r;
    float u = ((float)r * (1.0f / 2147483648.0f) - 1.0f) * 1.7320508f;
    s.lp1 += 0.19242f * (u - s.lp1);
    s.lp2 += 0.19242f * (s.lp1 - s.lp2);
    // And two one-pole high-passes at 800 Hz, to keep it off the tone:
    // noise near 200 Hz shakes the tone's measured phase.
    s.hp1 += 0.10772f * (s.lp2 - s.hp1);
    float x1 = s.lp2 - s.hp1;
    s.hp2 += 0.10772f * (x1 - s.hp2);
    float noise = (x1 - s.hp2) * 9.1163f * s.noise_amp * 32767.0f;
    int32_t w = lrintf(a * s_sin[n] + noise) + (i == 0 ? imp : 0);
    int16_t v = (int16_t)(w > 32767 ? 32767 : w < -32768 ? -32768 : w);
    pcm[2 * i] = v;
    pcm[2 * i + 1] = v;
    if (++n == TONE_P) {
      n = 0;
    }
  }
  s.tone_n = n;
}

static float median_n(const float *h, int n) {
  float v[TONE_HIS];
  memcpy(v, h, (size_t)n * sizeof(float));
  for (int i = 1; i < n; i++) {
    float x = v[i];
    int j = i - 1;
    while (j >= 0 && v[j] > x) {
      v[j + 1] = v[j];
      j--;
    }
    v[j + 1] = x;
  }
  return n & 1 ? v[n / 2] : 0.5f * (v[n / 2 - 1] + v[n / 2]);
}

static float wrap180(float d) {
  while (d > 180.0f) {
    d -= 360.0f;
  }
  while (d < -180.0f) {
    d += 360.0f;
  }
  return d;
}

static struct {
  bool run;
  uint64_t b; // next block's first sample
  int filled, pos;
  float hr[TONE_HIS], ha[TONE_HIS], hp[TONE_HIS];
  float prev_ph;
  double drift_deg;
  // Event in progress.
  int ev_blocks;
  uint8_t ev_flags;
  float ev_click, ev_drop, ev_phase;
  double ev_t;
  uint64_t ev_b;
  // This minute.
  int64_t min_start;
  double sum_a;
  uint32_t n_a;
  float floor_sum;
  minute_t cur;
} t;

static void tone_minute_reset(int64_t now) {
  memset(&t.cur, 0, sizeof(t.cur));
  t.cur.drift_min_us = 1e30f;
  t.cur.drift_max_us = -1e30f;
  t.min_start = now;
  t.sum_a = 0;
  t.n_a = 0;
  t.floor_sum = 0;
}

static void snap_request(uint32_t ev, uint64_t center) {
  int k = ev % SNAPS;
  s.snap_ready[k] = false;
  s.snap_event[k] = ev;
  s.snap_center[k] = center;
  s.snap_pending[k] = true;
}

static void snap_capture(uint64_t n_end) {
  for (int k = 0; k < SNAPS; k++) {
    if (s.snap_pending[k] && s.snap_center[k] + SNAP_LEN / 2 <= n_end) {
      uint64_t a = s.snap_center[k] - SNAP_LEN / 2;
      for (int i = 0; i < SNAP_LEN; i++) {
        s.snaps[k * SNAP_LEN + i] = s.mic[(a + i) & RING_MASK];
      }
      s.snap_pending[k] = false;
      s.snap_ready[k] = true;
    }
  }
}

static void tone_event_end(void) {
  if (t.ev_blocks == 0) {
    return;
  }
  event_t *e = &s.events[s.event_n % EVENTS];
  e->up_s = t.ev_t / 1e6;
  e->type = 4;
  e->counted = true;
  e->flags = t.ev_flags;
  e->db = t.ev_click;
  e->dur_ms = (float)(t.ev_blocks * TONE_P * 1000.0 / FS);
  e->drop_db = t.ev_drop;
  e->phase_deg = t.ev_phase;
  snap_request(s.event_n, t.ev_b);
  s.event_n++;
  s.tone_events++;
  t.cur.events++;
  ESP_LOGW(TAG,
           "TONE EVENT at %.3f s:%s%s%s residual +%.1f dB, level -%.1f dB, "
           "phase %.1f deg, %.1f ms",
           t.ev_t / 1e6, t.ev_flags & 1 ? " burst" : "",
           t.ev_flags & 2 ? " drop" : "", t.ev_flags & 4 ? " phase" : "",
           t.ev_click, t.ev_drop, t.ev_phase, e->dur_ms);
  t.ev_blocks = 0;
}

static void tone_frames(void) {
  uint64_t n_end = (uint64_t)s.mic_bufs * BUF_FRAMES;
  snap_capture(n_end);
  int64_t now = esp_timer_get_time();
  if (!t.run || t.b + RING / 2 < n_end) {
    t.run = true;
    t.b = n_end > TONE_P ? n_end - TONE_P : 0;
    t.filled = 0;
    t.ev_blocks = 0;
    t.drift_deg = 0;
    tone_minute_reset(now);
    return;
  }
  while (t.b + TONE_P <= n_end) {
    float x[TONE_P];
    float dc = 0;
    for (int i = 0; i < TONE_P; i++) {
      x[i] = s.mic[(t.b + i) & RING_MASK];
      dc += x[i];
    }
    dc /= TONE_P;
    float e = 0, proj = 0, a1 = 0, b1 = 0;
    for (int i = 0; i < TONE_P; i++) {
      x[i] -= dc;
      e += x[i] * x[i];
    }
    for (int h = 1; h <= TONE_H; h++) {
      float a = 0, b = 0;
      for (int i = 0; i < TONE_P; i++) {
        int k = (h * i) % TONE_P;
        a += x[i] * s_sin[(k + TONE_P / 4) % TONE_P];
        b += x[i] * s_sin[k];
      }
      a *= 2.0f / TONE_P;
      b *= 2.0f / TONE_P;
      proj += 0.5f * TONE_P * (a * a + b * b);
      if (h == 1) {
        a1 = a;
        b1 = b;
      }
    }
    float resid = fmaxf(e - proj, 1e-20f) / TONE_P;
    float rdb = 10.0f * log10f(resid);
    float amp = sqrtf(a1 * a1 + b1 * b1);
    float adb = 20.0f * log10f(amp + 1e-12f);
    float ph = atan2f(b1, a1) * (180.0f / (float)M_PI);
    float dph = t.filled > 0 ? wrap180(ph - t.prev_ph) : 0;
    t.prev_ph = ph;
    double tb = 0;
    mic_time(t.b, &tb);

    if (t.filled >= TONE_HIS) {
      float mr = median_n(t.hr, TONE_HIS);
      float ma = median_n(t.ha, TONE_HIS);
      float mp = median_n(t.hp, TONE_HIS);
      float click = rdb - mr;
      float drop = ma - adb;
      float pstep = fabsf(wrap180(dph - mp));
      // Bursts on an intact tone are counted, not logged: in a room they
      // are mostly the room. Drops and phase steps are the chain.
      if (click >= s.tone_click_db) {
        t.cur.burst_blocks++;
      }
      uint8_t flags = (drop >= s.tone_drop_db ? 2 : 0) |
                      (pstep >= s.tone_phase_deg ? 4 : 0);
      t.cur.max_click_db = fmaxf(t.cur.max_click_db, click);
      t.cur.max_drop_db = fmaxf(t.cur.max_drop_db, drop);
      t.cur.max_phase_deg = fmaxf(t.cur.max_phase_deg, pstep);
      t.floor_sum += mr;
      if (flags) {
        if (t.ev_blocks == 0) {
          t.ev_t = tb;
          t.ev_b = t.b;
          t.ev_flags = 0;
          t.ev_click = t.ev_drop = t.ev_phase = 0;
        }
        t.ev_blocks++;
        t.ev_flags |= flags;
        t.ev_click = fmaxf(t.ev_click, click);
        t.ev_drop = fmaxf(t.ev_drop, drop);
        t.ev_phase = fmaxf(t.ev_phase, pstep);
      } else {
        tone_event_end();
        // Baselines only from blocks that were not flagged.
        t.hr[t.pos] = rdb;
        t.ha[t.pos] = adb;
        t.hp[t.pos] = dph;
        t.pos = (t.pos + 1) % TONE_HIS;
      }
      t.drift_deg -= dph; // the phase falling behind: the sound comes later
      float drift_us = (float)(t.drift_deg / 360.0 * TONE_P * 1e6 / FS);
      t.cur.drift_min_us = fminf(t.cur.drift_min_us, drift_us);
      t.cur.drift_max_us = fmaxf(t.cur.drift_max_us, drift_us);
      t.sum_a += adb;
      t.n_a++;
    } else {
      t.hr[t.filled] = rdb;
      t.ha[t.filled] = adb;
      t.hp[t.filled] = dph;
      t.filled++;
      t.pos = t.filled % TONE_HIS;
    }
    t.b += TONE_P;
  }
  if (now - t.min_start >= 60000000) {
    t.cur.up_s = (float)(t.min_start / 1e6);
    t.cur.tone_db = t.n_a ? (float)(t.sum_a / t.n_a) : -200.0f;
    t.cur.floor_db = t.n_a ? t.floor_sum / t.n_a : -200.0f;
    t.cur.lat_n = s.lat_cnt;
    t.cur.lat_min_ms = s.lat_lo;
    t.cur.lat_max_ms = s.lat_hi;
    t.cur.lat_mean_ms = s.lat_cnt ? (float)(s.lat_sum / s.lat_cnt) : 0.0f;
    s.lat_cnt = 0;
    s.lat_sum = 0;
    s.minutes[s.minute_n % MINUTES] = t.cur;
    s.minute_n++;
    tone_minute_reset(now);
  }
}

static void analysis_task(void *arg) {
  (void)arg;
  int64_t next_est = 0;
  for (;;) {
    vTaskDelay(pdMS_TO_TICKS(100));
    int64_t now = esp_timer_get_time();
    if (s.tone_on && s.blip_on) {
      g.run = false;
      t.run = false;
      continue; // read from outside: /api/relay/mic/blip
    }
    if (s.tone_on) {
      g.run = false;
      tone_frames();
      if (now >= next_est) {
        next_est = now + 2000000;
        estimate(); // the noise in the test signal makes the lag unique
      }
      continue;
    }
    t.run = false;
    if (now >= next_est) {
      next_est = now + 2000000;
      estimate();
    }
    glitch_frames();
  }
}

// ----------------------------------------------------------------------------
// Start, status, HTTP
// ----------------------------------------------------------------------------

esp_err_t relay_mic_start(void) {
  s.mic = heap_caps_calloc(RING, sizeof(float), MALLOC_CAP_SPIRAM);
  s.ref = heap_caps_calloc(RING, sizeof(float), MALLOC_CAP_SPIRAM);
  s.chunks = heap_caps_calloc(CHUNKS, sizeof(chunk_t), MALLOC_CAP_SPIRAM);
  s.fa = heap_caps_malloc(NFFT * 2 * sizeof(float), MALLOC_CAP_SPIRAM);
  s.fb = heap_caps_malloc(NFFT * 2 * sizeof(float), MALLOC_CAP_SPIRAM);
  s.tw = heap_caps_malloc(NFFT * sizeof(float), MALLOC_CAP_INTERNAL);
  s.lat_hist = heap_caps_calloc(LAT_HIST, sizeof(lat_rec_t), MALLOC_CAP_SPIRAM);
  s.events = heap_caps_calloc(EVENTS, sizeof(event_t), MALLOC_CAP_SPIRAM);
  s.minutes = heap_caps_calloc(MINUTES, sizeof(minute_t), MALLOC_CAP_SPIRAM);
  s.snaps =
      heap_caps_calloc(SNAPS * SNAP_LEN, sizeof(float), MALLOC_CAP_SPIRAM);
  if (!s.mic || !s.ref || !s.chunks || !s.fa || !s.fb || !s.tw || !s.lat_hist ||
      !s.events || !s.minutes || !s.snaps) {
    ESP_LOGE(TAG, "No memory");
    return ESP_ERR_NO_MEM;
  }
  for (int k = 0; k < NFFT / 2; k++) {
    s.tw[2 * k] = cosf(2.0f * (float)M_PI * k / NFFT);
    s.tw[2 * k + 1] = -sinf(2.0f * (float)M_PI * k / NFFT);
  }
  for (int i = 0; i < TONE_P; i++) {
    s_sin[i] = sinf(2.0f * (float)M_PI * i / TONE_P);
  }
  for (int i = 0; i < GF; i++) {
    g.win[i] = 0.5f - 0.5f * cosf(2.0f * (float)M_PI * i / GF);
  }

  // SELECT low: the microphone answers in the left slot.
  gpio_config_t sel = {.pin_bit_mask = 1ULL << CONFIG_RELAY_MIC_SEL_IO,
                       .mode = GPIO_MODE_OUTPUT};
  gpio_config(&sel);
  gpio_set_level(CONFIG_RELAY_MIC_SEL_IO, 0);

  i2s_chan_config_t chan =
      I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_1, I2S_ROLE_MASTER);
  chan.dma_desc_num = 16;
  chan.dma_frame_num = BUF_FRAMES;
  ESP_ERROR_CHECK(i2s_new_channel(&chan, NULL, &s.rx));
  i2s_std_config_t std = {
      .clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(FS),
      .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_32BIT,
                                                      I2S_SLOT_MODE_MONO),
      .gpio_cfg = {.mclk = I2S_GPIO_UNUSED,
                   .bclk = CONFIG_RELAY_MIC_BCK_IO,
                   .ws = CONFIG_RELAY_MIC_WS_IO,
                   .dout = I2S_GPIO_UNUSED,
                   .din = CONFIG_RELAY_MIC_DIN_IO},
  };
  std.slot_cfg.slot_mask = I2S_STD_SLOT_LEFT;
  ESP_ERROR_CHECK(i2s_channel_init_std_mode(s.rx, &std));
  i2s_event_callbacks_t cbs = {.on_recv = on_recv, .on_recv_q_ovf = on_ovf};
  ESP_ERROR_CHECK(i2s_channel_register_event_callback(s.rx, &cbs, NULL));
  ESP_ERROR_CHECK(i2s_channel_enable(s.rx));
  xTaskCreatePinnedToCore(mic_task, "relay_mic", 3072, NULL, 12, NULL, 1);
  xTaskCreatePinnedToCore(analysis_task, "relay_ana", 4096, NULL, 2, NULL, 0);
  ESP_LOGI(TAG, "Microphone on SEL %d, WS %d, DIN %d, BCK %d",
           CONFIG_RELAY_MIC_SEL_IO, CONFIG_RELAY_MIC_WS_IO,
           CONFIG_RELAY_MIC_DIN_IO, CONFIG_RELAY_MIC_BCK_IO);
  return ESP_OK;
}

static void event_json(cJSON *arr, const event_t *e) {
  cJSON *o = cJSON_CreateObject();
  cJSON_AddNumberToObject(o, "up_s", round(e->up_s * 1000.0) / 1000.0);
  cJSON_AddStringToObject(o, "type",
                          e->type == 1   ? "click"
                          : e->type == 2 ? "dropout"
                                         : "tone");
  cJSON_AddNumberToObject(o, "db", round(e->db * 10.0) / 10.0);
  cJSON_AddNumberToObject(o, "ms", round(e->dur_ms * 10.0) / 10.0);
  cJSON_AddBoolToObject(o, "counted", e->counted);
  if (e->type == 4) {
    cJSON_AddBoolToObject(o, "burst", e->flags & 1);
    cJSON_AddBoolToObject(o, "drop", e->flags & 2);
    cJSON_AddBoolToObject(o, "phase", e->flags & 4);
    cJSON_AddNumberToObject(o, "drop_db", round(e->drop_db * 10.0) / 10.0);
    cJSON_AddNumberToObject(o, "phase_deg", round(e->phase_deg * 10.0) / 10.0);
  }
  cJSON_AddItemToArray(arr, o);
}

void relay_mic_status(cJSON *o) {
  if (s.mic == NULL) {
    cJSON_AddStringToObject(o, "error", "not started");
    return;
  }
  double ppm = 0;
  portENTER_CRITICAL(&s.mux);
  bool fit = s.fit_ok;
  if (fit) {
    ppm = (s.fit_b / BUF_US - 1.0) * 1e6;
  }
  portEXIT_CRITICAL(&s.mux);
  cJSON_AddNumberToObject(o, "up_s", round(esp_timer_get_time() / 1e5) / 10.0);
  cJSON_AddNumberToObject(o, "level_db", round(s.level_db * 10.0) / 10.0);
  cJSON_AddBoolToObject(o, "clock_fit", fit);
  cJSON_AddNumberToObject(o, "clock_ppm", round(ppm * 10.0) / 10.0);
  cJSON_AddNumberToObject(o, "overflows", s.ovf);
  cJSON_AddNumberToObject(o, "src_wrong_rate", s.ref_wrong_rate);
  cJSON_AddBoolToObject(o, "locked", s.locked);
  if (s.locked) {
    cJSON_AddNumberToObject(o, "latency_ms", round(s.lat_us) / 1000.0);
    cJSON_AddNumberToObject(o, "conf", round(s.conf * 10.0) / 10.0);
    cJSON_AddNumberToObject(
        o, "age_s",
        (double)((esp_timer_get_time() - s.lat_at_us) / 100000) / 10.0);
    cJSON_AddNumberToObject(o, "latency_min_ms", round(s.lat_min_us) / 1000.0);
    cJSON_AddNumberToObject(o, "latency_max_ms", round(s.lat_max_us) / 1000.0);
    cJSON_AddNumberToObject(o, "second_ms", round(s.lat2_us) / 1000.0);
    cJSON_AddNumberToObject(o, "second_rel", round(s.rel2 * 100.0) / 100.0);
  }
  cJSON_AddNumberToObject(o, "estimates", s.est_ok);
  cJSON_AddNumberToObject(o, "est_quiet", s.est_quiet);
  cJSON_AddNumberToObject(o, "est_no_src", s.est_no_ref);
  cJSON_AddNumberToObject(o, "est_low_conf", s.est_low_conf);
  cJSON_AddBoolToObject(o, "glitch_watch", g.run);
  cJSON_AddNumberToObject(o, "clicks", s.clicks);
  cJSON_AddNumberToObject(o, "click_candidates", s.click_cands);
  cJSON_AddNumberToObject(o, "dropouts", s.dropouts);
  cJSON_AddNumberToObject(o, "events", s.event_n);
  cJSON_AddNumberToObject(o, "click_db", s.click_db);
  cJSON_AddNumberToObject(o, "drop_db", s.drop_db);
  cJSON *tn = cJSON_AddObjectToObject(o, "tone");
  cJSON_AddBoolToObject(tn, "on", s.tone_on);
  cJSON_AddNumberToObject(tn, "level_dbfs",
                          round(200.0 * log10(s.tone_amp)) / 10.0);
  cJSON_AddNumberToObject(tn, "events", s.tone_events);
  cJSON_AddNumberToObject(tn, "impulses", s.impulses);
  cJSON_AddBoolToObject(tn, "local", s.tone_local);
  cJSON_AddBoolToObject(tn, "blip", s.blip_on);
  cJSON_AddNumberToObject(tn, "blips", s.blip_seq);
  cJSON_AddNumberToObject(
      tn, "noise_dbfs",
      s.noise_amp > 0 ? round(200.0 * log10(s.noise_amp)) / 10.0 : -200.0);
  cJSON_AddNumberToObject(tn, "minutes", s.minute_n);
  cJSON_AddNumberToObject(tn, "click_db", s.tone_click_db);
  cJSON_AddNumberToObject(tn, "drop_db", s.tone_drop_db);
  cJSON_AddNumberToObject(tn, "phase_deg", s.tone_phase_deg);
  if (s.tone_on && t.run) {
    cJSON_AddNumberToObject(tn, "drift_us",
                            round(t.drift_deg / 360.0 * TONE_P * 1e6 / FS));
    cJSON_AddNumberToObject(tn, "minute_max_click_db",
                            round(t.cur.max_click_db * 10.0) / 10.0);
    cJSON_AddNumberToObject(tn, "minute_max_drop_db",
                            round(t.cur.max_drop_db * 10.0) / 10.0);
    cJSON_AddNumberToObject(tn, "minute_max_phase_deg",
                            round(t.cur.max_phase_deg * 10.0) / 10.0);
  }
}

static uint32_t query_u32(httpd_req_t *req, const char *key, uint32_t def) {
  char q[96], v[16];
  if (httpd_req_get_url_query_str(req, q, sizeof(q)) == ESP_OK &&
      httpd_query_key_value(q, key, v, sizeof(v)) == ESP_OK) {
    return (uint32_t)strtoul(v, NULL, 10);
  }
  return def;
}

static float query_f(httpd_req_t *req, const char *key, float def) {
  char q[96], v[16];
  if (httpd_req_get_url_query_str(req, q, sizeof(q)) == ESP_OK &&
      httpd_query_key_value(q, key, v, sizeof(v)) == ESP_OK) {
    return strtof(v, NULL);
  }
  return def;
}

static esp_err_t send_json(httpd_req_t *req, cJSON *root) {
  char *text = cJSON_PrintUnformatted(root);
  cJSON_Delete(root);
  httpd_resp_set_type(req, "application/json");
  esp_err_t err = httpd_resp_sendstr(req, text ? text : "null");
  free(text);
  return err;
}

static esp_err_t wav(httpd_req_t *req) {
  uint32_t secs = query_u32(req, "s", 4);
  if (secs < 1 || secs > 5) {
    secs = 4;
  }
  uint64_t n_end = (uint64_t)s.mic_bufs * BUF_FRAMES;
  uint32_t frames = secs * FS;
  // End half a second back, so the source for it is in.
  uint64_t back = FS / 2;
  if (!s.locked || n_end < frames + back + FS) {
    httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR,
                        "no latency lock yet");
    return ESP_FAIL;
  }
  uint64_t n0 = n_end - back - frames;
  double t0, j0;
  double lat = s.lat_us;
  if (!mic_time(n0, &t0) || !ref_index_at(t0 - lat, &j0)) {
    httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR,
                        "source not in the ring");
    return ESP_FAIL;
  }
  uint64_t r0 = (uint64_t)(j0 + 0.5);
  uint8_t h[44];
  uint32_t data = frames * 8;
  memcpy(h, "RIFF", 4);
  uint32_t v = 36 + data;
  memcpy(h + 4, &v, 4);
  memcpy(h + 8, "WAVEfmt ", 8);
  v = 16;
  memcpy(h + 16, &v, 4);
  uint16_t w = 3; // IEEE float
  memcpy(h + 20, &w, 2);
  w = 2;
  memcpy(h + 22, &w, 2);
  v = FS;
  memcpy(h + 24, &v, 4);
  v = FS * 8;
  memcpy(h + 28, &v, 4);
  w = 8;
  memcpy(h + 32, &w, 2);
  w = 32;
  memcpy(h + 34, &w, 2);
  memcpy(h + 36, "data", 4);
  memcpy(h + 40, &data, 4);
  char hdr[48];
  snprintf(hdr, sizeof(hdr), "%.1f", lat);
  httpd_resp_set_hdr(req, "X-Latency-Us", hdr);
  char hdr2[48];
  snprintf(hdr2, sizeof(hdr2), "%.6f", t0 / 1e6);
  httpd_resp_set_hdr(req, "X-Start-Up-S", hdr2);
  httpd_resp_set_type(req, "audio/wav");
  httpd_resp_send_chunk(req, (const char *)h, sizeof(h));
  float *buf = malloc(512 * 8);
  if (buf == NULL) {
    return httpd_resp_send_chunk(req, NULL, 0);
  }
  for (uint32_t i = 0; i < frames; i += 512) {
    uint32_t n = frames - i < 512 ? frames - i : 512;
    for (uint32_t k = 0; k < n; k++) {
      buf[2 * k] = s.mic[(n0 + i + k) & RING_MASK];
      buf[2 * k + 1] = s.ref[(r0 + i + k) & RING_MASK];
    }
    if (httpd_resp_send_chunk(req, (const char *)buf, n * 8) != ESP_OK) {
      break;
    }
  }
  free(buf);
  return httpd_resp_send_chunk(req, NULL, 0);
}

esp_err_t relay_mic_http_handler(httpd_req_t *req) {
  if (s.mic == NULL) {
    httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR,
                        "microphone not started");
    return ESP_FAIL;
  }
  const char *u = req->uri;
  if (strncmp(u, "/api/relay/mic/wav", 18) == 0) {
    return wav(req);
  }
  if (strncmp(u, "/api/relay/mic/set", 18) == 0) {
    s.click_db = query_f(req, "click_db", s.click_db);
    s.drop_db = query_f(req, "drop_db", s.drop_db);
    s.conf_min = query_f(req, "conf_min", s.conf_min);
    uint32_t bl = query_u32(req, "blip", 2);
    if (bl <= 1) {
      s.blip_on = bl == 1;
    }
    float bdb = query_f(req, "blip_db", 1.0f);
    if (bdb <= 0.0f && bdb >= -60.0f) {
      s.blip_amp = powf(10.0f, bdb / 20.0f);
    }
    uint32_t loc = query_u32(req, "local", 2);
    if (loc <= 1) {
      s.tone_local = loc == 1;
    }
    float ndb = query_f(req, "noise_db", 1.0f);
    if (ndb <= 0.0f && ndb >= -90.0f) {
      s.noise_amp = ndb <= -90.0f ? 0.0f : powf(10.0f, ndb / 20.0f);
    }
    float tdb = query_f(req, "tone_db", 1.0f);
    if (tdb <= 0.0f && tdb >= -60.0f) {
      s.tone_amp = powf(10.0f, tdb / 20.0f);
    }
    s.tone_click_db = query_f(req, "tone_click_db", s.tone_click_db);
    s.tone_drop_db = query_f(req, "tone_drop_db", s.tone_drop_db);
    s.tone_phase_deg = query_f(req, "tone_phase_deg", s.tone_phase_deg);
    float imp = query_f(req, "impulse", 0.0f);
    if (imp != 0.0f && s.tone_on) {
      s.impulse = (int32_t)imp; // one sample, test of what a click sounds like
    }
    uint32_t on = query_u32(req, "tone", 2);
    if (on <= 1) {
      s.tone_on = on == 1;
    }
    cJSON *o = cJSON_CreateObject();
    relay_mic_status(o);
    return send_json(req, o);
  }
  if (strncmp(u, "/api/relay/mic/blip", 19) == 0) {
    // The newest burst with its half second heard: four doubles (number,
    // due time, time it was rendered, time of the first sample here, the
    // last two relative to the due time, in us), then the microphone from
    // 50 ms before it was due, as floats.
    enum { PRE_US = 50000, WIN = FS / 2 };
    int64_t now = esp_timer_get_time();
    uint32_t n_b = s.blip_seq;
    int pick = -1;
    for (uint32_t i = 0; i < 16 && i < n_b; i++) {
      uint32_t q = n_b - 1 - i;
      if (s.blips[q & 15].seq == q && now - s.blips[q & 15].play_us > 700000) {
        pick = (int)(q & 15);
        break;
      }
    }
    portENTER_CRITICAL(&s.mux);
    bool ok = s.fit_ok;
    double fa = s.fit_a, fb = s.fit_b;
    uint32_t k0 = s.fit_k0;
    portEXIT_CRITICAL(&s.mux);
    if (pick < 0 || !ok) {
      httpd_resp_send_err(req, HTTPD_404_NOT_FOUND, "no burst yet");
      return ESP_FAIL;
    }
    double play = (double)s.blips[pick].play_us;
    double nf =
        (((play - PRE_US) - fa) / fb + (double)k0 + 1.0) * BUF_FRAMES - 1.0;
    uint64_t n0 = (uint64_t)ceil(nf);
    double first = 0;
    mic_time(n0, &first);
    uint64_t have = (uint64_t)s.mic_bufs * BUF_FRAMES;
    float *out = heap_caps_malloc(WIN * sizeof(float), MALLOC_CAP_SPIRAM);
    if (out == NULL || n0 + WIN > have || have - n0 > RING_MASK) {
      free(out);
      httpd_resp_send_err(req, HTTPD_404_NOT_FOUND, "not in the ring");
      return ESP_FAIL;
    }
    for (int i = 0; i < WIN; i++) {
      out[i] = s.mic[(n0 + i) & RING_MASK];
    }
    double head[4] = {(double)s.blips[pick].seq, play,
                      (double)s.blips[pick].render_us - play, first - play};
    httpd_resp_set_type(req, "application/octet-stream");
    httpd_resp_send_chunk(req, (const char *)head, sizeof(head));
    httpd_resp_send_chunk(req, (const char *)out, WIN * sizeof(float));
    free(out);
    return httpd_resp_send_chunk(req, NULL, 0);
  }
  if (strncmp(u, "/api/relay/mic/snap", 19) == 0) {
    uint32_t ev = query_u32(req, "i", 0);
    int k = ev % SNAPS;
    if (!s.snap_ready[k] || s.snap_event[k] != ev) {
      httpd_resp_send_err(req, HTTPD_404_NOT_FOUND, "no such snapshot");
      return ESP_FAIL;
    }
    uint8_t h[44];
    uint32_t data = SNAP_LEN * 4, v;
    uint16_t w;
    memcpy(h, "RIFF", 4);
    v = 36 + data;
    memcpy(h + 4, &v, 4);
    memcpy(h + 8, "WAVEfmt ", 8);
    v = 16;
    memcpy(h + 16, &v, 4);
    w = 3;
    memcpy(h + 20, &w, 2);
    w = 1;
    memcpy(h + 22, &w, 2);
    v = FS;
    memcpy(h + 24, &v, 4);
    v = FS * 4;
    memcpy(h + 28, &v, 4);
    w = 4;
    memcpy(h + 32, &w, 2);
    w = 32;
    memcpy(h + 34, &w, 2);
    memcpy(h + 36, "data", 4);
    memcpy(h + 40, &data, 4);
    httpd_resp_set_type(req, "audio/wav");
    httpd_resp_send_chunk(req, (const char *)h, sizeof(h));
    httpd_resp_send_chunk(req, (const char *)&s.snaps[k * SNAP_LEN],
                          SNAP_LEN * 4);
    return httpd_resp_send_chunk(req, NULL, 0);
  }
  if (strncmp(u, "/api/relay/mic/minutes", 22) == 0) {
    uint32_t since = query_u32(req, "since", 0);
    uint32_t last = s.minute_n;
    if (last - since > MINUTES) {
      since = last - MINUTES;
    }
    cJSON *root = cJSON_CreateObject();
    cJSON_AddNumberToObject(root, "next", last);
    cJSON *arr = cJSON_AddArrayToObject(root, "items");
    for (uint32_t i = since; i < last; i++) {
      const minute_t *m = &s.minutes[i % MINUTES];
      cJSON *o = cJSON_CreateObject();
      cJSON_AddNumberToObject(o, "up_s", round(m->up_s));
      cJSON_AddNumberToObject(o, "tone_db", round(m->tone_db * 10.0) / 10.0);
      cJSON_AddNumberToObject(o, "floor_db", round(m->floor_db * 10.0) / 10.0);
      cJSON_AddNumberToObject(o, "max_click_db",
                              round(m->max_click_db * 10.0) / 10.0);
      cJSON_AddNumberToObject(o, "max_drop_db",
                              round(m->max_drop_db * 10.0) / 10.0);
      cJSON_AddNumberToObject(o, "max_phase_deg",
                              round(m->max_phase_deg * 10.0) / 10.0);
      cJSON_AddNumberToObject(o, "drift_min_us", round(m->drift_min_us));
      cJSON_AddNumberToObject(o, "drift_max_us", round(m->drift_max_us));
      cJSON_AddNumberToObject(o, "events", m->events);
      cJSON_AddNumberToObject(o, "burst_blocks", m->burst_blocks);
      cJSON_AddNumberToObject(o, "lat_n", m->lat_n);
      if (m->lat_n) {
        cJSON_AddNumberToObject(o, "lat_min_ms",
                                round(m->lat_min_ms * 1000.0) / 1000.0);
        cJSON_AddNumberToObject(o, "lat_max_ms",
                                round(m->lat_max_ms * 1000.0) / 1000.0);
        cJSON_AddNumberToObject(o, "lat_mean_ms",
                                round(m->lat_mean_ms * 1000.0) / 1000.0);
      }
      cJSON_AddItemToArray(arr, o);
    }
    return send_json(req, root);
  }
  bool events = strncmp(u, "/api/relay/mic/events", 21) == 0;
  uint32_t since = query_u32(req, "since", 0);
  uint32_t last = events ? s.event_n : s.lat_n;
  uint32_t keep = events ? EVENTS : LAT_HIST;
  if (last - since > keep - 8) {
    since = last > keep - 8 ? last - (keep - 8) : 0;
  }
  if (last - since > 400) {
    last = since + 400; // in pages
  }
  cJSON *root = cJSON_CreateObject();
  cJSON_AddNumberToObject(root, "next", last);
  cJSON *arr = cJSON_AddArrayToObject(root, "items");
  for (uint32_t i = since; i < last; i++) {
    if (events) {
      event_json(arr, &s.events[i % EVENTS]);
    } else {
      const lat_rec_t *r = &s.lat_hist[i % LAT_HIST];
      cJSON *o = cJSON_CreateObject();
      cJSON_AddNumberToObject(o, "up_s", round(r->up_s * 10.0) / 10.0);
      cJSON_AddNumberToObject(o, "ms", round(r->lat_ms * 1000.0) / 1000.0);
      cJSON_AddNumberToObject(o, "conf", round(r->conf * 10.0) / 10.0);
      cJSON_AddNumberToObject(o, "ms2", round(r->lat2_ms * 10.0) / 10.0);
      cJSON_AddNumberToObject(o, "rel2", round(r->rel2 * 100.0) / 100.0);
      cJSON_AddNumberToObject(o, "mic_db", round(r->mic_db * 10.0) / 10.0);
      cJSON_AddNumberToObject(o, "src_db", round(r->ref_db * 10.0) / 10.0);
      cJSON_AddItemToArray(arr, o);
    }
  }
  return send_json(req, root);
}

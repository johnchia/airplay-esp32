// SPDX-FileCopyrightText: 2026 airplay-esp32 contributors
// SPDX-License-Identifier: GPL-3.0-or-later

#include "linktest_clock.h"

#include <stdbool.h>
#include <string.h>

// Far more than two crystals differ by; a fit beyond it is noise.
#define SLOPE_LIMIT 0.05

void lt_track_init(lt_track_t *t, int64_t window_us) {
  memset(t, 0, sizeof(*t));
  t->window_us = window_us;
}

void lt_track_reset(lt_track_t *t) {
  lt_track_init(t, t->window_us);
}

// A point this far above the line had no quick observation in its window:
// the channel was busy for all of it.
#define OUTLIER_US 250
#define FIT_PASSES 3

// Least squares through the points held, about their own middle. Delays only
// ever add, so a point well above the line is left out and the rest fitted
// again.
static void fit(lt_track_t *t) {
  unsigned n = t->n_pts;
  const lt_track_point_t *ref = &t->pts[0];
  bool use[LT_TRACK_POINTS];
  for (unsigned i = 0; i < n; i++) {
    use[i] = true;
  }
  double mean_x = 0;
  double mean_e = 0;
  double slope = 0;
  for (int pass = 0; pass < FIT_PASSES; pass++) {
    unsigned used = 0;
    mean_x = 0;
    mean_e = 0;
    for (unsigned i = 0; i < n; i++) {
      if (use[i]) {
        mean_x += (double)(t->pts[i].x - ref->x);
        mean_e += (double)(t->pts[i].e - ref->e);
        used++;
      }
    }
    mean_x /= used;
    mean_e /= used;
    double sxx = 0;
    double sxe = 0;
    for (unsigned i = 0; i < n; i++) {
      if (use[i]) {
        double dx = (double)(t->pts[i].x - ref->x) - mean_x;
        double de = (double)(t->pts[i].e - ref->e) - mean_e;
        sxx += dx * dx;
        sxe += dx * de;
      }
    }
    slope = used >= 2 && sxx > 0 ? sxe / sxx : 0;
    if (slope > SLOPE_LIMIT) {
      slope = SLOPE_LIMIT;
    } else if (slope < -SLOPE_LIMIT) {
      slope = -SLOPE_LIMIT;
    }
    // Drop the worst point above the line, if any is far enough out.
    int worst = -1;
    double worst_by = OUTLIER_US;
    for (unsigned i = 0; i < n && used > 2; i++) {
      if (use[i]) {
        double dx = (double)(t->pts[i].x - ref->x) - mean_x;
        double de = (double)(t->pts[i].e - ref->e) - mean_e;
        double above = de - slope * dx;
        if (above > worst_by) {
          worst_by = above;
          worst = (int)i;
        }
      }
    }
    if (worst < 0) {
      break;
    }
    use[worst] = false;
  }
  t->x0 = ref->x + (int64_t)mean_x;
  t->e0 = ref->e + (int64_t)mean_e;
  t->slope = slope;
  t->valid = true;
}

void lt_track_add(lt_track_t *t, int64_t x, int64_t y) {
  // A step back, or a long silence, is another stream.
  if (t->open && (x < t->win_start || x - t->last_x > 4 * t->window_us)) {
    lt_track_reset(t);
  }
  int64_t e = y - x;
  if (!t->open) {
    t->open = true;
    t->win_start = x;
    t->win_n = 0;
  }
  if (t->win_n == 0 || e < t->win_min_e) {
    t->win_min_e = e;
    t->win_min_x = x;
  }
  t->win_n++;
  t->last_x = x;

  if (t->n_pts == 0 && t->win_n >= LT_TRACK_FIRST) {
    // Until a window has closed: the quickest so far, with no drift.
    t->x0 = t->win_min_x;
    t->e0 = t->win_min_e;
    t->slope = 0;
    t->valid = true;
  }
  if (x - t->win_start >= t->window_us && t->win_n >= LT_TRACK_FIRST / 4) {
    t->pts[t->next] = (lt_track_point_t){t->win_min_x, t->win_min_e};
    t->next = (t->next + 1) % LT_TRACK_POINTS;
    if (t->n_pts < LT_TRACK_POINTS) {
      t->n_pts++;
    }
    fit(t);
    t->win_start = x;
    t->win_n = 0;
  }
}

int64_t lt_track_map(const lt_track_t *t, int64_t x) {
  return x + t->e0 + (int64_t)(t->slope * (double)(x - t->x0));
}

int64_t lt_track_unmap(const lt_track_t *t, int64_t y) {
  return t->x0 + (int64_t)((double)(y - t->x0 - t->e0) / (1.0 + t->slope));
}

double lt_track_ppm(const lt_track_t *t) {
  return t->slope * 1e6;
}

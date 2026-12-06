// SPDX-FileCopyrightText: 2026 airplay-esp32 contributors
// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include <stdbool.h>
#include <stdint.h>

/**
 * Follows one clock by another from observations that are only ever late:
 * a time `x` on the first clock was seen at `y` on the second, after a delay
 * that is never negative and now and then short. The quickest observation of
 * each window gives one point, and a straight line through the last few
 * points gives the offset and the drift between the two clocks.
 *
 * The link test's listener uses it to place the sender's samples on its own
 * clock: `x` is a sample's time in the stream and `y` when the packet that
 * carried it arrived.
 *
 * Times are in microseconds. No ESP-IDF dependencies.
 */

#define LT_TRACK_POINTS 16
/** Observations before the first, rough answer. */
#define LT_TRACK_FIRST 32

typedef struct {
  int64_t x;
  int64_t e; /**< y - x of the window's quickest observation */
} lt_track_point_t;

typedef struct {
  int64_t window_us;
  bool open;
  int64_t win_start;
  int64_t win_min_x;
  int64_t win_min_e;
  uint32_t win_n;
  int64_t last_x;
  lt_track_point_t pts[LT_TRACK_POINTS];
  unsigned n_pts;
  unsigned next;
  /** The line: y = x + e0 + slope * (x - x0). */
  bool valid;
  int64_t x0;
  int64_t e0;
  double slope;
} lt_track_t;

void lt_track_init(lt_track_t *t, int64_t window_us);

/** Forget everything; the window length stays. */
void lt_track_reset(lt_track_t *t);

void lt_track_add(lt_track_t *t, int64_t x, int64_t y);

/** When `x` is seen on the second clock, at the quickest. Needs `valid`. */
int64_t lt_track_map(const lt_track_t *t, int64_t x);

/** The other way: the `x` whose quickest sighting is at `y`. */
int64_t lt_track_unmap(const lt_track_t *t, int64_t y);

/** How much faster the second clock runs than the first, parts per million. */
double lt_track_ppm(const lt_track_t *t);

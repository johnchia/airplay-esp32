// SPDX-FileCopyrightText: 2026 airplay-esp32 contributors
// SPDX-License-Identifier: GPL-3.0-or-later

#pragma once

/*
 * The software EQ's filter in 32-bit integers, for a chip without an FPU
 * (CONFIG_AUDIO_EQ_FIXED_POINT). Private to audio_eq.c and its host test.
 *
 * It is the float path's state-variable filter, section for section. Every
 * product keeps its high word only: one mulh, a single cycle on the ESP32-C5.
 *
 * Between sections a sample is an int16 shifted up by the channel's in_shift,
 * and never past EQ_FIX_LIMIT: a chain that would exceed it clips there
 * instead of wrapping. Inside a section the signal is shifted down again, by
 * as much as that section's resonance needs, so that no input within the
 * limit can overflow its state.
 */

#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define EQ_FIX_LIMIT (1 << 30)
/* The state of a section grows with g = tan(pi f / fs), without bound towards
 * Nyquist. Past this (0.42 fs) the section runs mirrored: the same filter
 * with z replaced by -z, which turns g into 1/g. */
#define EQ_FIX_MIRROR_G 4.0
/* in_shift: 13 bits below an int16 LSB, 12 dB above full scale. A chain that
 * boosts trades the one for the other. */
#define EQ_FIX_IN_SHIFT_MAX 13
#define EQ_FIX_IN_SHIFT_MIN 1

typedef struct {
  int32_t a1, a2, a3; /* integrator coefficients, Q31 */
  int32_t m0, m1, m2; /* output mix, sharing the exponent in out_shift */
  int32_t out_max;    /* EQ_FIX_LIMIT ahead of out_shift */
  int8_t in_shift;    /* right shift into the section */
  int8_t out_shift;   /* left shift of the output mix */
  int8_t mirrored;    /* designed with z negated, see EQ_FIX_MIRROR_G */
} eq_fix_section_t;

/* High word of the product. */
static inline int32_t eq_fix_mulh(int32_t a, int32_t b) {
  return (int32_t)(((int64_t)a * b) >> 32);
}

/* Shift left, wrapping: an intermediate may, where the sum it goes into fits
 * again. */
static inline int32_t eq_fix_shl(int32_t v, int n) {
  return (int32_t)((uint32_t)v << n);
}

/* Shift by @p n either way (right when negative, rounding), held within
 * +-@p limit. */
static inline int32_t eq_fix_rescale(int32_t v, int n, int32_t limit) {
  int64_t w = v;
  if (n >= 0) {
    w = w * ((int64_t)1 << (n > 31 ? 31 : n));
  } else {
    n = -n > 62 ? 62 : -n;
    w = (w + ((int64_t)1 << (n - 1))) >> n;
  }
  return w > limit ? limit : w < -limit ? -limit : (int32_t)w;
}

static inline int32_t eq_fix_from_double(double v, int bits) {
  const double r = floor(ldexp(v, bits) + 0.5);
  return r >= 2147483647.0    ? INT32_MAX
         : r <= -2147483648.0 ? INT32_MIN
                              : (int32_t)r;
}

/* Most that any internal value of the filter reaches for an input within
 * +-1: the state swings with the resonance (1/k), and near Nyquist with g.
 * The host test holds this against the true worst case. */
static inline double eq_fix_section_gain(double g, double k) {
  return 3.0 * fmax(1.0, 1.0 / k) * fmax(1.0, g);
}

/* @p a and @p m are the float path's a1..a3 and m0..m2. */
static inline eq_fix_section_t
eq_fix_section(const double a[3], const double m[3], double g, double k) {
  /* Half the integer range is left for state carried over from before an
   * edit. */
  int down = (int)ceil(log2(eq_fix_section_gain(g, k)));
  down = down > 30 ? 30 : down;
  /* m1 and m2 make up for the shift into the section. */
  const double m1 = ldexp(m[1], down);
  const double m2 = ldexp(m[2], down);
  const double top = fmax(fabs(m[0]), fmax(fabs(m1), fabs(m2)));
  int e = -2;
  while (e < 26 && top >= ldexp(1.0, e)) {
    e++;
  }
  eq_fix_section_t s = {
      .a1 = eq_fix_from_double(a[0], 31),
      .a2 = eq_fix_from_double(a[1], 31),
      .a3 = eq_fix_from_double(a[2], 31),
      .m0 = eq_fix_from_double(m[0], 30 - e),
      .m1 = eq_fix_from_double(m1, 30 - e),
      .m2 = eq_fix_from_double(m2, 30 - e),
      .out_max = EQ_FIX_LIMIT >> (e + 2),
      .in_shift = (int8_t)down,
      .out_shift = (int8_t)(e + 2),
  };
  return s;
}

/* A mirrored section filters (-1)^n x and hands back (-1)^n y. Keeping its
 * state with that sign taken out as well leaves one difference: the state
 * changes sign at every step. */
static inline __attribute__((always_inline)) void
eq_fix_loop(const eq_fix_section_t *section, int32_t *x, size_t frames,
            int32_t *ic1, int32_t *ic2, const bool mirrored) {
  const eq_fix_section_t f = *section;
  const int32_t half = 1 << (f.in_shift - 1);
  int32_t s1 = *ic1;
  int32_t s2 = *ic2;
  for (const int32_t *end = x + 2 * frames; x != end; x += 2) {
    const int32_t v0 = *x;
    const int32_t v3 = ((v0 + half) >> f.in_shift) - s2;
    /* v1 and v2 - s2, halved. The 1 makes up for two products rounded down. */
    const int32_t h1 = eq_fix_mulh(f.a1, s1) + eq_fix_mulh(f.a2, v3) + 1;
    const int32_t h2 = eq_fix_mulh(f.a2, s1) + eq_fix_mulh(f.a3, v3) + 1;
    const int32_t v1 = eq_fix_shl(h1, 1);
    const int32_t v2 = (int32_t)((uint32_t)s2 + (uint32_t)eq_fix_shl(h2, 1));
    s1 = (int32_t)((uint32_t)eq_fix_shl(h1, 2) - (uint32_t)s1);
    s2 = (int32_t)((uint32_t)s2 + (uint32_t)eq_fix_shl(h2, 2));
    if (mirrored) {
      s1 = (int32_t)(0u - (uint32_t)s1);
      s2 = (int32_t)(0u - (uint32_t)s2);
    }
    int32_t y = eq_fix_mulh(f.m0, v0) + eq_fix_mulh(f.m1, v1) +
                eq_fix_mulh(f.m2, v2) + 1;
    if (y > f.out_max) {
      y = f.out_max;
    } else if (y < -f.out_max) {
      y = -f.out_max;
    }
    *x = eq_fix_shl(y, f.out_shift);
  }
  *ic1 = s1;
  *ic2 = s2;
}

/* One section over every other sample of @p x: one channel of an interleaved
 * buffer. */
static inline void eq_fix_run(const eq_fix_section_t *section, int32_t *x,
                              size_t frames, int32_t *ic1, int32_t *ic2) {
  if (section->mirrored) {
    eq_fix_loop(section, x, frames, ic1, ic2, true);
  } else {
    eq_fix_loop(section, x, frames, ic1, ic2, false);
  }
}

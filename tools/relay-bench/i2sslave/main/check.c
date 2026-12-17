#include "check.h"
#include <inttypes.h>
#include <stdio.h>

uint32_t pat_fill(uint32_t *buf, int frames, uint32_t left) {
  for (int i = 0; i < frames; i++) {
    buf[2 * i] = left;
    buf[2 * i + 1] = left ^ PAT_XOR;
    left = pat_next(left);
  }
  return left;
}

static void event(check_t *c, ck_event_kind_t kind, const uint32_t *f,
                  int32_t jump, int64_t now) {
  c->events[c->n_events++ % CK_EVENTS] = (ck_event_t){
      .t_us = now, .kind = kind, .got = f[0], .right = f[1], .jump = jump};
}

void check_run(check_t *c, const uint32_t *buf, int frames, int64_t now) {
  c->frames += frames;
  for (int i = 0; i < frames; i++) {
    const uint32_t *f = &buf[2 * i];
    uint32_t src = f[0] & ~PAT_MASK;
    if ((f[0] ^ f[1]) == PAT_XOR && (src == SRC_S3 || src == SRC_C5)) {
      if (c->state != CK_LOCKED) {
        c->locks++;
        c->run = 0;
        event(c, EV_LOCK, f, 0, now);
      } else if (f[0] != c->expect) {
        if (src != c->src) {
          c->sources++;
          event(c, EV_SOURCE, f, 0, now);
        } else {
          // Sign-extend the 28-bit difference
          int32_t jump = (int32_t)((f[0] - c->expect) << 4) >> 4;
          c->slips++;
          event(c, EV_SLIP, f, jump, now);
        }
        c->run = 0;
      }
      c->state = CK_LOCKED;
      c->src = src;
      c->expect = pat_next(f[0]);
      c->good++;
      c->run++;
      continue;
    }
    bool zero = f[0] == 0 && f[1] == 0;
    ck_state_t to = zero ? CK_SILENT : CK_GARBAGE;
    if (zero) {
      c->silent++;
    } else {
      c->garbage++;
    }
    if (c->state == CK_LOCKED) {
      c->drops++;
    }
    // Zeros are what a garbled stream often holds in places: only the first
    // change away from a good stream or from silence is an event.
    if (c->state == CK_LOCKED || (c->state == CK_SILENT && !zero)) {
      event(c, zero ? EV_SILENT : EV_GARBAGE, f, 0, now);
      c->state = to;
    }
    c->run = 0;
  }
}

static const char *src_name(uint32_t src) {
  return src == SRC_S3 ? "S3" : src == SRC_C5 ? "C5" : "-";
}

void check_print(const check_t *c) {
  static const char *const st[] = {"silent", "locked", "garbage"};
  printf("check: state=%s src=%s run=%" PRIu32 " frames=%" PRIu64
         " good=%" PRIu64 " silent=%" PRIu64 " garbage=%" PRIu64
         " slips=%" PRIu32 " locks=%" PRIu32 " drops=%" PRIu32
         " sources=%" PRIu32 "\n",
         st[c->state], src_name(c->src), c->run, c->frames, c->good, c->silent,
         c->garbage, c->slips, c->locks, c->drops, c->sources);
}

void check_print_events(const check_t *c) {
  static const char *const kn[] = {"lock", "slip", "source", "silent",
                                   "garbage"};
  uint32_t first = c->n_events > CK_EVENTS ? c->n_events - CK_EVENTS : 0;
  printf("%" PRIu32 " events\n", c->n_events);
  for (uint32_t i = first; i < c->n_events; i++) {
    const ck_event_t *e = &c->events[i % CK_EVENTS];
    printf("  %10.3f s %-7s left=%08" PRIx32 " right=%08" PRIx32
           " jump=%" PRId32 "\n",
           (double)e->t_us / 1e6, kn[e->kind], e->got, e->right, e->jump);
  }
}

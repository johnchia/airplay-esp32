// The test pattern and its checker, shared by both boards.
//
// Left slot: the source in the top four bits, a 28-bit sample counter below.
// Right slot: the left one XOR a constant. The constant, and not a plain
// complement, so that a stream shifted by a bit does not pass as a good one.
#pragma once
#include <stdbool.h>
#include <stdint.h>

#define PAT_XOR  0x5AC30F96u
#define PAT_MASK 0x0FFFFFFFu
#define SRC_S3   0x50000000u
#define SRC_C5   0xA0000000u

#define FRAMES    240 // in one DMA buffer: 5 ms at 48 kHz
#define BUFS      8
#define BUF_BYTES (FRAMES * 8)

typedef enum { CK_SILENT, CK_LOCKED, CK_GARBAGE } ck_state_t;
typedef enum {
  EV_LOCK,
  EV_SLIP,
  EV_SOURCE,
  EV_SILENT,
  EV_GARBAGE
} ck_event_kind_t;

typedef struct {
  int64_t t_us;
  ck_event_kind_t kind;
  uint32_t got, right;
  int32_t jump; // EV_SLIP: samples skipped, negative for a repeat
} ck_event_t;

#define CK_EVENTS 24

typedef struct {
  ck_state_t state;
  uint32_t src;    // of the last good frame
  uint32_t expect; // left slot of the next frame
  uint32_t run;    // good frames since the last lock, slip or source change
  uint64_t frames, good, silent, garbage;
  uint32_t slips, locks, sources, drops;
  uint32_t n_events; // ever; the ring holds the last CK_EVENTS
  ck_event_t events[CK_EVENTS];
} check_t;

static inline uint32_t pat_next(uint32_t left) {
  return (left & ~PAT_MASK) | ((left + 1) & PAT_MASK);
}

// Writes frames of the pattern from left on, and returns the next left.
uint32_t pat_fill(uint32_t *buf, int frames, uint32_t left);
// From a DMA callback.
void check_run(check_t *c, const uint32_t *buf, int frames, int64_t now);
void check_print(const check_t *c);
void check_print_events(const check_t *c);

// Console on the USB port. Prompts, and returns the next line typed.
void console_init(void);
void console_line(char *buf, int size);

// SPDX-FileCopyrightText: 2026 airplay-esp32 contributors
// SPDX-License-Identifier: GPL-3.0-or-later

#include "iec61937.h"

#include <string.h>

// Pa and Pb as their bytes arrive in a little-endian stream: 72 F8 1F 4E.
#define SYNC_BYTES 0x72F81F4EULL

void iec61937_init(iec61937_t *p, iec61937_burst_cb_t cb, void *ctx) {
  memset(p, 0, sizeof(*p));
  p->cb = cb;
  p->ctx = ctx;
}

static void finish_burst(iec61937_t *p) {
  // Each 16-bit word carries two payload bytes, the first in its high half,
  // so on a little-endian stream every pair arrives swapped.
  for (size_t i = 0; i + 1 < p->have; i += 2) {
    uint8_t first = p->payload[i + 1];
    p->payload[i + 1] = p->payload[i];
    p->payload[i] = first;
  }
  p->bursts++;
  if (p->cb != NULL) {
    p->cb(p->ctx, p->data_type, p->payload, p->len, p->burst_offset);
  }
}

void iec61937_feed(iec61937_t *p, const uint8_t *data, size_t len) {
  size_t i = 0;
  while (i < len) {
    if (p->want > 0) {
      size_t n = len - i;
      if (n > p->want) {
        n = p->want;
      }
      memcpy(p->payload + p->have, data + i, n);
      p->have += n;
      p->want -= n;
      p->offset += n;
      i += n;
      if (p->want == 0) {
        finish_burst(p);
        p->window = 0;
      }
      continue;
    }

    p->window = (p->window << 8) | data[i];
    p->offset++;
    i++;
    if ((p->window >> 32) != SYNC_BYTES) {
      continue;
    }
    // Pc and Pd follow, low byte first.
    uint16_t pc = (uint16_t)(((p->window >> 24) & 0xFF) |
                             (((p->window >> 16) & 0xFF) << 8));
    uint16_t pd =
        (uint16_t)(((p->window >> 8) & 0xFF) | ((p->window & 0xFF) << 8));
    size_t bytes = ((size_t)pd + 7) / 8;
    p->window = 0;
    if (bytes == 0) {
      continue;
    }
    if (bytes > IEC61937_MAX_PAYLOAD) {
      p->oversized++;
      continue;
    }
    p->data_type = (uint8_t)(pc & 0x7F);
    p->burst_offset = p->offset - 8;
    p->len = bytes;
    p->want = (bytes + 1) & ~(size_t)1;
    p->have = 0;
  }
}

// SPDX-FileCopyrightText: 2026 airplay-esp32 contributors
// SPDX-License-Identifier: GPL-3.0-or-later

/* Host tests for main/linktest: the IEC 61937 burst parser and the AC-3
 * checksums against FFmpeg's output, the packet header, and the listener's
 * reassembly and loss counting through chosen losses. */

#include "ac3_frame.h"
#include "iec61937.h"
#include "linktest_clock.h"
#include "linktest_proto.h"
#include "linktest_rx.h"

#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int failures;

#define CHECK(cond, ...)                            \
  do {                                              \
    if (!(cond)) {                                  \
      failures++;                                   \
      printf("  FAIL %s:%d: ", __FILE__, __LINE__); \
      printf(__VA_ARGS__);                          \
      printf("\n");                                 \
    }                                               \
  } while (0)

static uint8_t *load(const char *dir, const char *name, size_t *len) {
  char path[1024];
  snprintf(path, sizeof(path), "%s/%s", dir, name);
  FILE *f = fopen(path, "rb");
  if (f == NULL) {
    printf("cannot open %s\n", path);
    exit(2);
  }
  fseek(f, 0, SEEK_END);
  *len = (size_t)ftell(f);
  fseek(f, 0, SEEK_SET);
  uint8_t *buf = malloc(*len);
  if (fread(buf, 1, *len, f) != *len) {
    printf("cannot read %s\n", path);
    exit(2);
  }
  fclose(f);
  return buf;
}

// ---------------------------------------------------------------------------
// AC-3 frames
// ---------------------------------------------------------------------------

static void test_ac3(const char *dir, const char *name, unsigned kbps,
                     unsigned frame_bytes) {
  printf("AC-3 checksums, %s\n", name);
  size_t len;
  uint8_t *file = load(dir, name, &len);
  unsigned frames = 0;
  for (size_t off = 0; off < len;) {
    ac3_frame_info_t info;
    if (!ac3_frame_parse(file + off, len - off, &info)) {
      CHECK(false, "no frame at %zu", off);
      break;
    }
    CHECK(info.sample_rate == 48000, "rate %u", (unsigned)info.sample_rate);
    CHECK(info.bitrate_kbps == kbps, "bitrate %u", info.bitrate_kbps);
    CHECK(info.frame_bytes == frame_bytes, "size %u", info.frame_bytes);
    CHECK(ac3_frame_check(file + off, info.frame_bytes), "frame %u fails",
          frames);

    // One wrong bit anywhere must show: in the part crc1 covers, and after.
    size_t spots[] = {7, info.frame_bytes / 2, info.frame_bytes - 9};
    for (size_t i = 0; i < 3; i++) {
      file[off + spots[i]] ^= 0x10;
      CHECK(!ac3_frame_check(file + off, info.frame_bytes),
            "frame %u passes with byte %zu damaged", frames, spots[i]);
      file[off + spots[i]] ^= 0x10;
    }
    CHECK(!ac3_frame_check(file + off, info.frame_bytes - 2),
          "short frame passes");
    off += info.frame_bytes;
    frames++;
  }
  CHECK(frames == 4, "%u frames", frames);
  free(file);
}

// ---------------------------------------------------------------------------
// IEC 61937
// ---------------------------------------------------------------------------

typedef struct {
  const uint8_t *want;
  size_t want_len;
  unsigned bursts;
} burst_ctx_t;

static void on_burst(void *ctx, uint8_t type, const uint8_t *payload,
                     size_t len, uint64_t offset) {
  burst_ctx_t *b = ctx;
  CHECK(type == IEC61937_TYPE_AC3, "type %u", type);
  CHECK(len == 1536, "payload %zu", len);
  // FFmpeg repeats an AC-3 burst every 1536 stereo frames.
  CHECK(offset == (uint64_t)b->bursts * 6144, "burst %u at %llu", b->bursts,
        (unsigned long long)offset);
  size_t at = (size_t)b->bursts * 1536;
  CHECK(at + len <= b->want_len && memcmp(payload, b->want + at, len) == 0,
        "burst %u differs from the file", b->bursts);
  CHECK(ac3_frame_check(payload, len), "burst %u fails its checksums",
        b->bursts);
  b->bursts++;
}

static void test_iec61937(const char *dir) {
  size_t ac3_len;
  size_t spdif_len;
  uint8_t *ac3 = load(dir, "fixture-384.ac3", &ac3_len);
  uint8_t *spdif = load(dir, "fixture-384.spdif", &spdif_len);
  iec61937_t *p = malloc(sizeof(*p));

  // A byte at a time, a size that never lines up, and a 1 ms USB packet.
  static const size_t chunks[] = {1, 7, 192, 5000};
  for (size_t c = 0; c < 4; c++) {
    printf("IEC 61937 bursts, %zu bytes at a time\n", chunks[c]);
    burst_ctx_t ctx = {.want = ac3, .want_len = ac3_len};
    iec61937_init(p, on_burst, &ctx);
    for (size_t off = 0; off < spdif_len; off += chunks[c]) {
      size_t n = spdif_len - off < chunks[c] ? spdif_len - off : chunks[c];
      iec61937_feed(p, spdif + off, n);
    }
    CHECK(ctx.bursts == 4, "%u bursts", ctx.bursts);
    CHECK(p->bursts == 4 && p->oversized == 0, "parser counts");
  }

  printf("IEC 61937 after a gap in the stream\n");
  // 1 ms of the first burst never arrives: that frame fails its checksum or
  // runs into the next preamble, and the parser is back in step afterwards.
  unsigned good = 0;
  iec61937_init(p, NULL, NULL);
  iec61937_feed(p, spdif, 960);
  iec61937_feed(p, spdif + 1152, 6144 - 1152);
  for (unsigned b = 1; b < 4; b++) {
    uint32_t before = p->bursts;
    iec61937_feed(p, spdif + (size_t)b * 6144, 6144);
    if (p->bursts == before + 1 && ac3_frame_check(p->payload, p->len)) {
      good++;
    }
  }
  CHECK(good >= 2, "%u good bursts after the gap", good);

  printf("IEC 61937 oversized and plain PCM\n");
  iec61937_init(p, NULL, NULL);
  uint8_t big[8] = {0x72, 0xF8, 0x1F, 0x4E, 0x01, 0x00, 0xFF, 0xFF};
  iec61937_feed(p, big, sizeof(big));
  CHECK(p->oversized == 1 && p->want == 0, "oversized burst taken");
  uint8_t pcm[4096];
  for (size_t i = 0; i < sizeof(pcm); i++) {
    pcm[i] = (uint8_t)(i * 31);
  }
  iec61937_feed(p, pcm, sizeof(pcm));
  CHECK(p->bursts == 0, "burst found in PCM");

  free(p);
  free(ac3);
  free(spdif);
}

// ---------------------------------------------------------------------------
// Packet header
// ---------------------------------------------------------------------------

static size_t make_packet(uint8_t *pkt, const uint8_t *frame, size_t frame_len,
                          uint32_t frame_no, unsigned frag, unsigned copy,
                          unsigned copies, uint16_t stream, uint32_t tx_us) {
  lt_header_t h = {
      .format = LT_FORMAT_PATTERN,
      .stream_id = stream,
      .frag_idx = (uint8_t)frag,
      .frag_count = (uint8_t)lt_frag_count(frame_len),
      .frame_no = frame_no,
      .frame_len = (uint16_t)frame_len,
      .copy_idx = (uint8_t)copy,
      .copy_count = (uint8_t)copies,
      .rate_mbps = 24,
      .spacing_ms = 5,
      .tx_us = tx_us,
      .frame_us = tx_us,
  };
  size_t off = frag * LT_MAX_FRAG;
  size_t n = frame_len - off;
  if (n > LT_MAX_FRAG) {
    n = LT_MAX_FRAG;
  }
  lt_header_pack(&h, pkt);
  memcpy(pkt + LT_HEADER_SIZE, frame + off, n);
  return LT_HEADER_SIZE + n;
}

static void test_header(void) {
  printf("Packet header\n");
  CHECK(lt_frag_count(1) == 1 && lt_frag_count(LT_MAX_FRAG) == 1 &&
            lt_frag_count(LT_MAX_FRAG + 1) == 2 && lt_frag_count(2560) == 2 &&
            lt_frag_count(3840) == 3 && lt_frag_count(LT_MAX_FRAME) == 5,
        "fragment counts");

  uint8_t frame[2560];
  lt_pattern_fill(frame, sizeof(frame), 77);
  CHECK(lt_pattern_check(frame, sizeof(frame), 77), "pattern");
  CHECK(!lt_pattern_check(frame, sizeof(frame), 78), "pattern of another");
  frame[1000] ^= 1;
  CHECK(!lt_pattern_check(frame, sizeof(frame), 77), "damaged pattern");
  frame[1000] ^= 1;

  uint8_t pkt[LT_MAX_PACKET];
  size_t len = make_packet(pkt, frame, sizeof(frame), 0x01020304, 1, 2, 3,
                           0xBEEF, 0x90000000U);
  CHECK(len == LT_HEADER_SIZE + 2560 - LT_MAX_FRAG, "length %zu", len);
  lt_header_t h;
  CHECK(lt_header_parse(pkt, len, &h), "parse");
  CHECK(h.format == LT_FORMAT_PATTERN && h.stream_id == 0xBEEF &&
            h.frag_idx == 1 && h.frag_count == 2 && h.frame_no == 0x01020304 &&
            h.frame_len == 2560 && h.frag_off == LT_MAX_FRAG &&
            h.copy_idx == 2 && h.copy_count == 3 && h.rate_mbps == 24 &&
            h.spacing_ms == 5 && h.tx_us == 0x90000000U &&
            h.frame_us == 0x90000000U,
        "fields");

  CHECK(!lt_header_parse(pkt, len - 1, &h), "short payload taken");
  CHECK(!lt_header_parse(pkt, LT_HEADER_SIZE, &h), "empty payload taken");
  uint8_t bad[LT_MAX_PACKET];
  memcpy(bad, pkt, len);
  bad[0] ^= 1;
  CHECK(!lt_header_parse(bad, len, &h), "wrong magic taken");
  memcpy(bad, pkt, len);
  bad[2] = LT_VERSION + 1;
  CHECK(!lt_header_parse(bad, len, &h), "wrong version taken");
  memcpy(bad, pkt, len);
  bad[6] = 2;
  CHECK(!lt_header_parse(bad, len, &h), "fragment past the count taken");
  memcpy(bad, pkt, len);
  bad[16] = 3;
  CHECK(!lt_header_parse(bad, len, &h), "copy past the count taken");
  memcpy(bad, pkt, len);
  bad[14] ^= 4;
  CHECK(!lt_header_parse(bad, len, &h), "wrong offset taken");
}

// ---------------------------------------------------------------------------
// Reassembly and counting
// ---------------------------------------------------------------------------

#define FRAME_LEN 2560 /* AC-3 at 640 kbps: two fragments */
#define FRAME_US  32000

static lt_rx_t *rx;
static unsigned delivered;
static unsigned delivered_bad;

static void on_frame(void *ctx, const lt_header_t *h, const uint8_t *frame,
                     size_t len) {
  (void)ctx;
  delivered++;
  if (len != h->frame_len || !lt_pattern_check(frame, len, h->frame_no)) {
    delivered_bad++;
  }
}

// drop(frame, frag, copy) says whether that packet is lost on the way.
typedef bool (*drop_fn_t)(uint32_t frame, unsigned frag, unsigned copy);

static void send_frames(uint32_t first, uint32_t count, unsigned copies,
                        uint16_t stream, drop_fn_t drop) {
  uint8_t frame[FRAME_LEN];
  uint8_t pkt[LT_MAX_PACKET];
  for (uint32_t f = first; f < first + count; f++) {
    lt_pattern_fill(frame, sizeof(frame), f);
    for (unsigned copy = 0; copy < copies; copy++) {
      for (unsigned frag = 0; frag < 2; frag++) {
        if (drop != NULL && drop(f, frag, copy)) {
          continue;
        }
        uint32_t t = f * FRAME_US + copy * 5000 + frag * 300;
        size_t len = make_packet(pkt, frame, sizeof(frame), f, frag, copy,
                                 copies, stream, t);
        lt_rx_packet(rx, pkt, len, t + 1000, t + 1200, -50);
      }
    }
  }
}

static bool drop_first_copy_of_10(uint32_t f, unsigned frag, unsigned copy) {
  return f == 10 && frag == 1 && copy == 0;
}

static bool drop_needs_third(uint32_t f, unsigned frag, unsigned copy) {
  // Frame 5 loses a different fragment from each of its first two copies.
  return f == 5 && ((copy == 0 && frag == 0) || (copy == 1 && frag == 0) ||
                    (copy == 0 && frag == 1));
}

static bool drop_bursts(uint32_t f, unsigned frag, unsigned copy) {
  (void)copy;
  // Lost outright: 20; 30-31; 40-49. Frame 60 loses one fragment only.
  if (f == 20 || f == 30 || f == 31 || (f >= 40 && f < 50)) {
    return true;
  }
  return f == 60 && frag == 0;
}

static void begin(void) {
  lt_rx_init(rx, on_frame, NULL);
  delivered = 0;
  delivered_bad = 0;
}

static void test_rx(void) {
  rx = malloc(sizeof(*rx));
  lt_rx_stats_t *st = &rx->stats;

  printf("Reassembly with nothing lost\n");
  begin();
  send_frames(0, 100, 3, 1, NULL);
  CHECK(delivered == 100 && delivered_bad == 0, "%u delivered, %u bad",
        delivered, delivered_bad);
  CHECK(st->frames_first == 100 && st->frames_recovered == 0 &&
            st->frames_lost == 0,
        "first %u recovered %u lost %u", (unsigned)st->frames_first,
        (unsigned)st->frames_recovered, (unsigned)st->frames_lost);
  CHECK(st->packets == 600 && st->dup_packets == 400, "packets %u dup %u",
        (unsigned)st->packets, (unsigned)st->dup_packets);
  CHECK(st->done_by_copy[0] == 100, "done by copy");
  CHECK(st->jitter_mac.max_us == 0 && st->jitter_mac.hist[0] == 599,
        "jitter max %u", (unsigned)st->jitter_mac.max_us);
  CHECK(st->rssi_min == -50 && st->rssi_max == -50 && st->rssi_sum == -50 * 600,
        "rssi");
  CHECK(st->copy_count == 3 && st->rate_mbps == 24 && st->frame_len == 2560,
        "run settings");

  printf("Reassembly from a repeat\n");
  begin();
  send_frames(0, 20, 2, 1, drop_first_copy_of_10);
  CHECK(delivered == 20 && delivered_bad == 0, "%u delivered", delivered);
  CHECK(st->frames_first == 19 && st->frames_recovered == 1 &&
            st->frames_lost == 0 && st->done_by_copy[1] == 1,
        "first %u recovered %u", (unsigned)st->frames_first,
        (unsigned)st->frames_recovered);

  printf("Reassembly across three copies\n");
  begin();
  send_frames(0, 10, 3, 1, drop_needs_third);
  CHECK(delivered == 10 && delivered_bad == 0, "%u delivered", delivered);
  CHECK(st->frames_recovered == 1 && st->done_by_copy[2] == 1,
        "recovered %u by third %u", (unsigned)st->frames_recovered,
        (unsigned)st->done_by_copy[2]);

  printf("Losses and their bursts\n");
  begin();
  send_frames(0, 100, 2, 1, drop_bursts);
  CHECK(delivered == 86 && delivered_bad == 0, "%u delivered", delivered);
  CHECK(st->frames_lost == 14 && st->frames_partial == 1, "lost %u partial %u",
        (unsigned)st->frames_lost, (unsigned)st->frames_partial);
  CHECK(st->burst_hist[0] == 2 && st->burst_hist[1] == 1 &&
            st->burst_hist[5] == 1 && st->burst_max == 10,
        "bursts %u %u %u max %u", (unsigned)st->burst_hist[0],
        (unsigned)st->burst_hist[1], (unsigned)st->burst_hist[5],
        (unsigned)st->burst_max);
  CHECK(st->first_frame_no == 0 && st->last_frame_no == 99, "frame range");
  CHECK(st->bursts == 4 && st->burst_longest.first_frame == 40 &&
            st->burst_longest.frames == 10,
        "%u bursts, longest %u from %u", (unsigned)st->bursts,
        (unsigned)st->burst_longest.frames,
        (unsigned)st->burst_longest.first_frame);
  CHECK(st->burst_log[0].first_frame == 20 && st->burst_log[0].frames == 1 &&
            st->burst_log[1].first_frame == 30 &&
            st->burst_log[1].frames == 2 &&
            st->burst_log[3].first_frame == 60 && st->burst_log[3].frames == 1,
        "burst log");

  printf("A long outage\n");
  begin();
  send_frames(0, 10, 1, 1, NULL);
  send_frames(5010, 10, 1, 1, NULL);
  send_frames(5020, LT_RX_WINDOW, 1, 1, NULL);
  CHECK(st->frames_lost == 5000 && st->burst_max == 5000 &&
            st->burst_hist[5] == 1,
        "lost %u max %u", (unsigned)st->frames_lost, (unsigned)st->burst_max);
  CHECK(delivered == 20 + LT_RX_WINDOW, "%u delivered", delivered);

  printf("A late packet and a new run\n");
  begin();
  send_frames(0, 30, 1, 1, NULL);
  send_frames(3, 1, 1, 1, NULL);
  CHECK(st->late_packets == 2 && delivered == 30, "late %u",
        (unsigned)st->late_packets);
  send_frames(1000, 5, 1, 2, NULL);
  CHECK(st->streams == 2 && st->stream_id == 2 && st->frames_first == 5 &&
            st->frames_lost == 0 && st->first_frame_no == 1000,
        "new run: streams %u first %u lost %u", (unsigned)st->streams,
        (unsigned)st->frames_first, (unsigned)st->frames_lost);

  printf("Jitter and junk\n");
  begin();
  uint8_t frame[FRAME_LEN];
  uint8_t pkt[LT_MAX_PACKET];
  lt_pattern_fill(frame, sizeof(frame), 0);
  size_t len = make_packet(pkt, frame, sizeof(frame), 0, 0, 0, 1, 1, 1000);
  lt_rx_packet(rx, pkt, len, 5000, 5100, -40);
  len = make_packet(pkt, frame, sizeof(frame), 0, 1, 0, 1, 1, 2000);
  // Sent 1 ms after the first, heard 4 ms after it: 3 ms of jitter. The
  // callback ran a further 9 ms late.
  lt_rx_packet(rx, pkt, len, 9000, 18100, -70);
  CHECK(st->jitter_mac.max_us == 3000 && st->jitter_mac.hist[4] == 1,
        "radio jitter %u", (unsigned)st->jitter_mac.max_us);
  CHECK(st->jitter_cb.max_us == 12000 && st->jitter_cb.hist[6] == 1,
        "callback jitter %u", (unsigned)st->jitter_cb.max_us);
  CHECK(st->rssi_min == -70 && st->rssi_max == -40, "rssi range");
  CHECK(delivered == 1, "frame from two packets");
  lt_rx_packet(rx, frame, 200, 0, 0, -40);
  CHECK(st->bad_packets == 1 && st->packets == 2, "junk counted");

  printf("Lateness\n");
  begin();
  // Three frames 32 ms apart. The first two take 4 ms to arrive; the third
  // takes 26 ms, so it is 22 ms late.
  static const uint32_t TRANSIT[3] = {4000, 4000, 26000};
  for (uint32_t f = 0; f < 3; f++) {
    uint32_t t = 0xFFFF0000U + f * 32000; // the sender's clock wraps
    for (unsigned frag = 0; frag < 2; frag++) {
      len = make_packet(pkt, frame, sizeof(frame), f, frag, 0, 1, 1, t);
      uint32_t at = 500 + f * 32000 + TRANSIT[f];
      lt_rx_packet(rx, pkt, len, at, at, -40);
    }
  }
  CHECK(st->lateness.hist[0] == 2 && st->lateness.hist[5] == 1 &&
            st->lateness.max_us == 22000,
        "lateness max %u bins %u %u", (unsigned)st->lateness.max_us,
        (unsigned)st->lateness.hist[0], (unsigned)st->lateness.hist[5]);
}

// One shard of a frame, as the sender makes it.
static size_t make_shard(uint8_t *pkt, const uint8_t *frame, size_t frame_len,
                         uint32_t frame_no, unsigned k, unsigned m, unsigned i,
                         uint32_t tx_us) {
  lt_header_t h = {
      .format = LT_FORMAT_PATTERN,
      .stream_id = 9,
      .frag_idx = (uint8_t)i,
      .frag_count = (uint8_t)(k + m),
      .frame_no = frame_no,
      .frame_len = (uint16_t)frame_len,
      .fec_k = (uint8_t)k,
      .fec_m = (uint8_t)m,
      .copy_count = 1,
      .rate_mbps = 24,
      .spacing_ms = 1,
      .tx_us = tx_us,
      .frame_us = tx_us,
  };
  size_t shard = lt_fec_shard_len(frame_len, k);
  lt_header_pack(&h, pkt);
  uint8_t *body = pkt + LT_HEADER_SIZE;
  if (i < k) {
    size_t off = i * shard;
    size_t n = frame_len - off < shard ? frame_len - off : shard;
    memcpy(body, frame + off, n);
    memset(body + n, 0, shard - n);
  } else {
    lt_fec_parity(frame, frame_len, k, i - k, body);
  }
  return LT_HEADER_SIZE + shard;
}

static unsigned bits(unsigned x) {
  unsigned n = 0;
  for (; x != 0; x >>= 1) {
    n += x & 1;
  }
  return n;
}

static void test_fec(void) {
  printf("Erasure code: every way of losing shards\n");
  // A length that does not divide, so the last shard is padded.
  enum { LEN = 2561 };
  static uint8_t frame[LEN];
  uint8_t pkt[LT_MAX_PACKET];
  lt_rx_stats_t *st = &rx->stats;
  struct {
    unsigned k, m;
  } codes[] = {{4, 4}, {4, 6}, {2, 1}, {2, 3}, {8, 8}, {3, 0}};
  for (unsigned c = 0; c < sizeof(codes) / sizeof(codes[0]); c++) {
    unsigned k = codes[c].k;
    unsigned m = codes[c].m;
    unsigned n = k + m;
    begin();
    uint32_t f = 0;
    unsigned whole = 0;
    // `lost` has a bit for each shard that does not arrive. The 8 + 8 code
    // has too many ways to try them all: every 37th will do.
    for (unsigned lost = 0; lost < (1U << n); lost += n > 12 ? 37 : 1) {
      lt_pattern_fill(frame, LEN, f);
      for (unsigned i = 0; i < n; i++) {
        if (lost & (1U << i)) {
          continue;
        }
        uint32_t t = f * FRAME_US + i * 1000;
        size_t len = make_shard(pkt, frame, LEN, f, k, m, i, t);
        lt_rx_packet(rx, pkt, len, t + 1000, t + 1200, -50);
      }
      whole += bits(lost) <= m;
      f++;
    }
    // Push the last frames out of the window so that they are counted.
    for (unsigned extra = 0; extra < LT_RX_WINDOW; extra++, f++) {
      lt_pattern_fill(frame, LEN, f);
      for (unsigned i = 0; i < k; i++) {
        size_t len = make_shard(pkt, frame, LEN, f, k, m, i, f * FRAME_US);
        lt_rx_packet(rx, pkt, len, 0, 0, -50);
      }
      whole++;
    }
    CHECK(delivered == whole && delivered_bad == 0,
          "%u + %u: %u delivered of %u, %u bad", k, m, delivered, whole,
          delivered_bad);
    CHECK(st->frames_lost == f - whole, "%u + %u: lost %u of %u", k, m,
          (unsigned)st->frames_lost, (unsigned)(f - whole));
  }

  printf("Erasure code: what a frame needed\n");
  begin();
  for (uint32_t f = 0; f < 3; f++) {
    lt_pattern_fill(frame, LEN, f);
    for (unsigned i = 0; i < 8; i++) {
      // Frame 1 loses shard 0 and frame 2 shards 1 and 3.
      if ((f == 1 && i == 0) || (f == 2 && (i == 1 || i == 3))) {
        continue;
      }
      size_t len = make_shard(pkt, frame, LEN, f, 4, 4, i, f * FRAME_US);
      lt_rx_packet(rx, pkt, len, 0, 0, -50);
    }
  }
  CHECK(st->done_at_shard[3] == 1 && st->done_at_shard[4] == 1 &&
            st->done_at_shard[5] == 1 && st->frames_first == 1 &&
            st->frames_recovered == 2 && st->dup_packets == 9,
        "at shard 3/4/5: %u %u %u, dup %u", (unsigned)st->done_at_shard[3],
        (unsigned)st->done_at_shard[4], (unsigned)st->done_at_shard[5],
        (unsigned)st->dup_packets);

  printf("Erasure code: headers that do not fit\n");
  lt_header_t h;
  size_t len = make_shard(pkt, frame, LEN, 0, 4, 4, 7, 0);
  CHECK(lt_header_parse(pkt, len, &h) && h.fec_k == 4 && h.fec_m == 4,
        "a good shard");
  CHECK(!lt_header_parse(pkt, len - 1, &h), "a short shard");
  pkt[6] = 8;
  CHECK(!lt_header_parse(pkt, len, &h), "a shard number past the end");
  pkt[6] = 7;
  pkt[14] = 9;
  CHECK(!lt_header_parse(pkt, len, &h), "too many data shards");
}

static void test_pcm_head(void) {
  uint8_t frame[LT_PCM_FRAME] = {0};
  lt_pcm_head_t in = {.rate_hz = 48000, .pos = 0x89ABCDEF, .gain_q15 = 12345};
  lt_pcm_head_t out;
  lt_pcm_head_pack(&in, frame);
  CHECK(lt_pcm_head_parse(frame, sizeof(frame), &out), "PCM head parses");
  CHECK(out.rate_hz == in.rate_hz && out.pos == in.pos &&
            out.gain_q15 == in.gain_q15,
        "PCM head round trip");
  CHECK(!lt_pcm_head_parse(frame, LT_PCM_HEAD, &out), "PCM head, no samples");
  CHECK(!lt_pcm_head_parse(frame, sizeof(frame) - 1, &out),
        "PCM head, half a sample");
  in.rate_hz = 0;
  lt_pcm_head_pack(&in, frame);
  CHECK(!lt_pcm_head_parse(frame, sizeof(frame), &out), "PCM head, no rate");
  in.rate_hz = 48000;
  in.gain_q15 = 40000;
  lt_pcm_head_pack(&in, frame);
  CHECK(!lt_pcm_head_parse(frame, sizeof(frame), &out), "PCM head, gain");
  // A frame fits four shards of one packet each.
  CHECK(LT_PCM_FRAME <= LT_MAX_FRAME &&
            lt_fec_shard_len(LT_PCM_FRAME, 4) <= LT_MAX_FRAG,
        "PCM frame fits its shards");
}

static uint32_t track_rand(uint32_t *x) {
  *x ^= *x << 13;
  *x ^= *x >> 17;
  *x ^= *x << 5;
  return *x;
}

// Observations every 4 ms, each late by a delay that is usually a fraction of
// a millisecond and sometimes tens, seen by a clock `ppm` fast and `offset`
// ahead. Returns the worst error of the map over the last ten seconds.
static int64_t track_run_busy(lt_track_t *t, double ppm, int64_t offset,
                              int seconds, int64_t x_start, bool busy) {
  uint32_t r = 0x1234567;
  int64_t worst = 0;
  for (int i = 0; i < seconds * 250; i++) {
    int64_t x = x_start + (int64_t)i * 4000;
    int64_t truth = x + offset + (int64_t)((double)(x - x_start) * ppm * 1e-6);
    uint32_t v = track_rand(&r);
    int64_t delay = 150 + v % 600;
    if (v % 16 == 0) {
      delay += (v >> 8) % 40000;
    }
    if (busy && i / 250 % 7 == 3) {
      // A second in which nothing got through quickly.
      delay += 4000;
    }
    lt_track_add(t, x, truth + delay);
    if (t->valid && i >= (seconds - 10) * 250) {
      int64_t err = lt_track_map(t, x) - (truth + 150);
      if (err < 0) {
        err = -err;
      }
      if (err > worst) {
        worst = err;
      }
    }
  }
  return worst;
}

static int64_t track_run(lt_track_t *t, double ppm, int64_t offset, int seconds,
                         int64_t x_start) {
  return track_run_busy(t, ppm, offset, seconds, x_start, false);
}

static void test_track(void) {
  lt_track_t t;
  lt_track_init(&t, 1000000);
  CHECK(!t.valid, "track starts with no answer");
  for (int i = 0; i < LT_TRACK_FIRST - 1; i++) {
    lt_track_add(&t, i * 4000, i * 4000 + 777);
  }
  CHECK(!t.valid, "track waits for enough observations");
  lt_track_add(&t, 31 * 4000, 31 * 4000 + 777);
  CHECK(t.valid && lt_track_map(&t, 500000) == 500777, "first answer");

  static const double PPM[] = {0, 40, -40, 300, -300};
  for (unsigned i = 0; i < sizeof(PPM) / sizeof(PPM[0]); i++) {
    lt_track_init(&t, 1000000);
    int64_t worst = track_run(&t, PPM[i], 123456789, 40, 5000000000LL);
    if (worst > 120) {
      printf("FAIL: track at %g ppm is %lld us out\n", PPM[i],
             (long long)worst);
      failures++;
    }
    double got = lt_track_ppm(&t);
    if (got < PPM[i] - 15 || got > PPM[i] + 15) {
      printf("FAIL: track at %g ppm reads %g\n", PPM[i], got);
      failures++;
    }
    int64_t x = 5000000000LL + 39000000;
    int64_t back = lt_track_unmap(&t, lt_track_map(&t, x)) - x;
    CHECK(back >= -2 && back <= 2, "unmap undoes map");
  }

  // Whole seconds of a busy channel do not move the line.
  lt_track_init(&t, 1000000);
  int64_t busy_worst = track_run_busy(&t, 40, 1000, 60, 5000000000LL, true);
  CHECK(busy_worst <= 150, "track through busy seconds");
  CHECK(lt_track_ppm(&t) > 25 && lt_track_ppm(&t) < 55,
        "drift through busy seconds");

  // Another stream: its times start again and the offset is another.
  lt_track_init(&t, 1000000);
  track_run(&t, 40, 1000, 20, 5000000000LL);
  int64_t worst = track_run(&t, 40, 900000000, 20, 0);
  CHECK(worst <= 120, "track starts over for a new stream");
  // And so does a stream that went quiet for a while.
  worst = track_run(&t, 40, 5000, 20, 60000000);
  CHECK(worst <= 120, "track starts over after a silence");
}

int main(int argc, char **argv) {
  const char *dir = argc > 1 ? argv[1] : ".";
  test_ac3(dir, "fixture-384.ac3", 384, 1536);
  test_ac3(dir, "fixture-640.ac3", 640, 2560);
  test_iec61937(dir);
  test_header();
  test_rx();
  test_fec();
  test_pcm_head();
  test_track();
  free(rx);
  if (failures != 0) {
    printf("%d FAILED\n", failures);
    return 1;
  }
  printf("all passed\n");
  return 0;
}

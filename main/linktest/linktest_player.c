// SPDX-FileCopyrightText: 2026 airplay-esp32 contributors
// SPDX-License-Identifier: GPL-3.0-or-later

#include "linktest_player.h"

#include "audio_engine_v2.h"
#include "audio_output.h"
#include "linktest_clock.h"
#include "playback_events.h"

#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"

#include <inttypes.h>
#include <limits.h>
#include <string.h>

static const char *TAG = "lt_player";

// The engine takes audio in blocks of one size; a frame is three of them.
#define BLOCK_SAMPLES 512
// A third of a second of blocks: far more than the playout delay holds.
#define TIMELINE_BLOCKS 32
// Audio that must be there, unbroken, for the output to start on it.
#define PREROLL_SAMPLES BLOCK_SAMPLES
// With no audio whole from the wanted sample, start on what there is.
#define FALLBACK_US 200000
// No frame for this long and the output goes back to AirPlay.
#define IDLE_US 2000000
// Stream time in the engine's terms starts here, never below zero.
#define NETWORK_BIAS_NS  10000000000LL
#define DELAY_DEFAULT_MS 120

typedef struct {
  uint32_t frames;      // whole frames taken
  uint32_t frames_late; // of them, whole only after their first sample was due
  int32_t lead_min_us;  // least time a frame was whole ahead of that
  int64_t lead_sum_us;
} player_counts_t;

static struct {
  portMUX_TYPE mux;
  // Written on the Wi-Fi task only; `fit` is the copy other tasks read.
  lt_track_t track;
  lt_track_t fit;
  bool have_stream;
  uint16_t stream_id;
  uint32_t rate_hz;
  uint32_t samples; // per frame, from the last whole one
  volatile bool need_start;
  volatile bool running;
  volatile bool anchored;
  volatile int64_t last_frame_us;
  volatile int32_t delay_us;
  volatile bool muted; // count the frames but leave the output alone
  uint32_t epoch;
  bool engine_ready;
  uint32_t engine_rate;
  audio_engine_v2_t engine;
  player_counts_t n;
  int16_t block[BLOCK_SAMPLES * 2];
} s = {.mux = portMUX_INITIALIZER_UNLOCKED,
       .delay_us = DELAY_DEFAULT_MS * 1000,
       .rate_hz = 48000,
       .samples = LT_PCM_SAMPLES};

// Samples (pairs, for stereo) in a PCM frame of `frame_len` bytes.
static uint32_t frame_samples(uint8_t format, size_t frame_len) {
  uint32_t width = format == LT_FORMAT_PCM2 ? 4 : 2;
  return (uint32_t)(frame_len - LT_PCM_HEAD) / width;
}

static int64_t pos_us(uint64_t pos) {
  return (int64_t)(pos * 1000000ULL / s.rate_hz);
}

static bool fit_get(lt_track_t *fit) {
  portENTER_CRITICAL(&s.mux);
  fit->valid = s.fit.valid;
  fit->x0 = s.fit.x0;
  fit->e0 = s.fit.e0;
  fit->slope = s.fit.slope;
  portEXIT_CRITICAL(&s.mux);
  return fit->valid;
}

void linktest_player_packet(const lt_header_t *h, int64_t rx_us) {
  if (!s.have_stream || h->stream_id != s.stream_id) {
    s.have_stream = true;
    s.stream_id = h->stream_id;
    lt_track_init(&s.track, 1000000);
    memset(&s.n, 0, sizeof(s.n));
    s.n.lead_min_us = INT32_MAX;
    s.anchored = false;
    s.need_start = true;
  }
  // The frame's last sample reached the sender at `frame_us` on its clock,
  // and this packet left it `tx_us - frame_us` later.
  uint32_t samples = frame_samples(h->format, h->frame_len);
  int64_t x = pos_us(((uint64_t)h->frame_no + 1) * samples);
  int64_t y = rx_us - (int32_t)(h->tx_us - h->frame_us);
  lt_track_add(&s.track, x, y);
  portENTER_CRITICAL(&s.mux);
  s.fit.valid = s.track.valid;
  s.fit.x0 = s.track.x0;
  s.fit.e0 = s.track.e0;
  s.fit.slope = s.track.slope;
  portEXIT_CRITICAL(&s.mux);
}

void linktest_player_frame(const lt_header_t *h, const uint8_t *frame,
                           size_t len) {
  lt_pcm_head_t head;
  if (!lt_pcm_head_parse(frame, len, &head)) {
    return;
  }
  int64_t now = esp_timer_get_time();
  bool stereo = h->format == LT_FORMAT_PCM2;
  uint32_t samples = frame_samples(h->format, len);
  s.rate_hz = head.rate_hz;
  s.samples = samples;
  s.last_frame_us = now;
  if (!s.running || s.need_start || !s.track.valid ||
      head.rate_hz != s.engine_rate || samples % BLOCK_SAMPLES != 0) {
    return;
  }
  if (!s.anchored) {
    // Stream time is the engine's network clock: sample 0 is at the bias.
    uint64_t at = (uint64_t)NETWORK_BIAS_NS +
                  (uint64_t)head.pos * 1000000000ULL / head.rate_hz;
    s.anchored = audio_engine_v2_set_anchor(&s.engine, head.pos, at, 0);
  }
  int32_t lead =
      (int32_t)(lt_track_map(&s.track, pos_us(head.pos)) + s.delay_us - now);
  s.n.frames++;
  s.n.lead_sum_us += lead;
  if (lead < s.n.lead_min_us) {
    s.n.lead_min_us = lead;
  }
  if (lead < 0) {
    s.n.frames_late++;
  }

  const uint8_t *in = frame + LT_PCM_HEAD;
  for (uint32_t done = 0; done < samples; done += BLOCK_SAMPLES) {
    for (uint32_t i = 0; i < BLOCK_SAMPLES * 2; i++) {
      int16_t v = (int16_t)(in[0] | (in[1] << 8));
      v = (int16_t)(((int32_t)v * (int32_t)head.gain_q15) >> 15);
      s.block[i] = v;
      if (stereo || i % 2 == 1) {
        in += 2; // mono: the same sample on both channels
      }
    }
    // A block that is already past is refused, and counted by the engine.
    (void)audio_engine_v2_push_pcm(&s.engine, s.epoch, head.pos + done, s.block,
                                   BLOCK_SAMPLES, 2);
  }
}

// On the playback task, in place of the AirPlay receiver.
static size_t player_read(int16_t *buffer, size_t samples) {
  lt_track_t fit;
  if (!s.running || !s.anchored || !fit_get(&fit)) {
    return 0;
  }
  int64_t out_us =
      audio_output_get_next_playout_time_ns(esp_timer_get_time()) / 1000;
  // The sample that reached the sender `delay_us` before that.
  int64_t x = lt_track_unmap(&fit, out_us - s.delay_us);
  return audio_engine_v2_render(&s.engine, NETWORK_BIAS_NS + x * 1000, buffer,
                                samples);
}

static bool engine_start(uint32_t rate_hz) {
  if (s.engine_ready && s.engine_rate != rate_hz) {
    audio_engine_v2_deinit(&s.engine);
    s.engine_ready = false;
  }
  if (!s.engine_ready) {
    audio_format_t format = {.sample_rate = (int)rate_hz,
                             .channels = 2,
                             .bits_per_sample = 16,
                             .frame_size = BLOCK_SAMPLES};
    esp_err_t err = audio_engine_v2_init(&s.engine, &format, BLOCK_SAMPLES,
                                         TIMELINE_BLOCKS);
    if (err != ESP_OK) {
      ESP_LOGE(TAG, "No audio engine: %s", esp_err_to_name(err));
      return false;
    }
    // The engine sets itself up for AirPlay's deep buffer; here a frame is
    // due some tens of milliseconds after it arrives.
    audio_scheduler_init(&s.engine.scheduler, PREROLL_SAMPLES, FALLBACK_US);
    s.engine_ready = true;
    s.engine_rate = rate_hz;
  }
  return true;
}

void linktest_player_tick(void) {
  int64_t now = esp_timer_get_time();
  if (s.muted) {
    // As if the stream had gone quiet; it starts again when let.
    if (s.running) {
      s.last_frame_us = now - IDLE_US - 1;
      s.need_start = false;
    } else {
      return;
    }
  }
  if (s.need_start) {
    uint32_t rate_hz = s.rate_hz;
    if (!engine_start(rate_hz)) {
      return;
    }
    bool was_running = s.running;
    s.running = false;
    s.anchored = false;
    audio_output_set_source_rate((int)rate_hz);
    s.epoch = audio_engine_v2_begin_epoch(&s.engine, now);
    audio_engine_v2_wait_for_anchor(&s.engine, now);
    audio_engine_v2_set_playing(&s.engine, true);
    audio_output_set_source(player_read);
    s.last_frame_us = now;
    s.need_start = false;
    s.running = true;
    if (!was_running) {
      // What wakes an amplifier that sleeps between streams.
      playback_events_emit(PLAYBACK_SOURCE_USB, PLAYBACK_EVENT_CONNECTED, NULL);
      playback_events_emit(PLAYBACK_SOURCE_USB, PLAYBACK_EVENT_PLAYING, NULL);
    }
    ESP_LOGI(TAG, "Playing stream %04x at %" PRIu32 " Hz, %d ms after capture",
             s.stream_id, rate_hz, (int)(s.delay_us / 1000));
  } else if (s.running && now - s.last_frame_us > IDLE_US) {
    s.running = false;
    s.anchored = false;
    audio_engine_v2_set_playing(&s.engine, false);
    audio_output_set_source(NULL);
    playback_events_emit(PLAYBACK_SOURCE_USB, PLAYBACK_EVENT_DISCONNECTED,
                         NULL);
    ESP_LOGI(TAG, "Stream %04x went quiet", s.stream_id);
  }
}

void linktest_player_set_play(bool play) {
  s.muted = !play;
  if (play && s.have_stream) {
    s.need_start = true;
  }
}

void linktest_player_set_delay_ms(int ms) {
  s.delay_us = ms * 1000;
}

void linktest_player_status(cJSON *obj) {
  lt_track_t fit;
  bool valid = fit_get(&fit);
  player_counts_t n = s.n;
  cJSON_AddBoolToObject(obj, "play", !s.muted);
  cJSON_AddBoolToObject(obj, "playing", s.running);
  cJSON_AddBoolToObject(obj, "anchored", s.anchored);
  cJSON_AddNumberToObject(obj, "play_ms", s.delay_us / 1000);
  cJSON_AddNumberToObject(obj, "rate_hz", s.rate_hz);
  // What the output holds ahead of the DAC: a frame has to be whole this
  // long before its first sample is due, or part of it is too late to play.
  int64_t now = esp_timer_get_time();
  cJSON_AddNumberToObject(
      obj, "output_us",
      (double)(audio_output_get_next_playout_time_ns(now) / 1000 - now));
  cJSON_AddNumberToObject(obj, "frames", n.frames);
  cJSON_AddNumberToObject(obj, "frames_late", n.frames_late);
  if (n.frames != 0) {
    cJSON_AddNumberToObject(obj, "lead_min_us", n.lead_min_us);
    cJSON_AddNumberToObject(obj, "lead_avg_us",
                            (double)n.lead_sum_us / n.frames);
  }
  if (valid) {
    cJSON_AddNumberToObject(obj, "clock_ppm", lt_track_ppm(&fit));
  }
  if (!s.engine_ready) {
    return;
  }
  const audio_scheduler_t *sch = &s.engine.scheduler;
  cJSON_AddStringToObject(obj, "state", audio_scheduler_state_name(sch->state));
  cJSON_AddNumberToObject(obj, "blocks_refused",
                          (double)s.engine.blocks_rejected);
  cJSON_AddNumberToObject(obj, "concealed_samples",
                          (double)s.engine.concealed_samples);
  cJSON_AddNumberToObject(obj, "conceal_events",
                          (double)s.engine.conceal_events);
  cJSON_AddNumberToObject(obj, "servo_trims", sch->drift_servo_trims);
  cJSON_AddNumberToObject(obj, "servo_steps", sch->drift_steps);
  cJSON_AddNumberToObject(obj, "playout_error_samples",
                          sch->playout_error_samples);
  cJSON_AddNumberToObject(obj, "start_attempts", (double)sch->start_attempts);
}

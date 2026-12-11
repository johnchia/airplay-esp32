// SPDX-FileCopyrightText: 2026 airplay-esp32 contributors
// SPDX-License-Identifier: GPL-3.0-or-later

#include "relay_link.h"

#include "linktest_player.h"
#include "linktest_proto.h"
#ifdef CONFIG_LINK_TEST
#include "linktest.h"
#endif
#ifdef CONFIG_RELAY_MIC
#include "relay_mic.h"
#endif

#include "cJSON.h"
#include "driver/gpio.h"
#include "driver/uart.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_random.h"
#include "esp_rom_crc.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "sdkconfig.h"

#ifdef CONFIG_RELAY_LINK_MAIN
#include "esp32_port.h"
#include "esp_loader.h"
#endif

#include <inttypes.h>
#include <stdlib.h>
#include <string.h>

static const char *TAG = "relay";

#define UART_PORT  ((uart_port_t)CONFIG_RELAY_LINK_UART_NUM)
#define MAGIC0     0xA5
#define MAGIC1     0x5A
#define WIRE_HEAD  16
#define TYPE_AUDIO 1
#define TYPE_STAT  2

// 512 stereo pairs: one engine block, 11.6 ms at 44.1 kHz.
#define FRAME_PAIRS 512
#define AUDIO_BYTES (LT_PCM_HEAD + FRAME_PAIRS * 4)
#define MAX_BODY    (WIRE_HEAD + AUDIO_BYTES)
#define MAX_WIRE    (4 + MAX_BODY + 4)
// Frames waiting for the line: 8 is 93 ms of audio.
#define POOL 8

static void put16(uint8_t *p, uint32_t v) {
  p[0] = (uint8_t)v;
  p[1] = (uint8_t)(v >> 8);
}
static void put32(uint8_t *p, uint32_t v) {
  for (int i = 0; i < 4; i++) {
    p[i] = (uint8_t)(v >> (8 * i));
  }
}
static uint32_t get16(const uint8_t *p) {
  return (uint32_t)p[0] | ((uint32_t)p[1] << 8);
}
static uint32_t get32(const uint8_t *p) {
  return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) |
         ((uint32_t)p[3] << 24);
}

// Header: type, 0, stream id (16), sequence (32), frame_us (32), tx_us (32).
// Fills in everything around `body + WIRE_HEAD`, which the caller has
// written; returns the bytes to send from `wire`.
static size_t wire_wrap(uint8_t *wire, uint8_t type, uint16_t stream,
                        uint32_t seq, uint32_t frame_us, size_t payload) {
  uint8_t *body = wire + 4;
  size_t len = WIRE_HEAD + payload;
  wire[0] = MAGIC0;
  wire[1] = MAGIC1;
  put16(wire + 2, (uint32_t)len);
  body[0] = type;
  body[1] = 0;
  put16(body + 2, stream);
  put32(body + 4, seq);
  put32(body + 8, frame_us);
  put32(body + 12, (uint32_t)esp_timer_get_time());
  put32(body + len, esp_rom_crc32_le(0, body, len));
  return 4 + len + 4;
}

static void uart_open(void) {
  uart_config_t c = {.baud_rate = CONFIG_RELAY_LINK_BAUD,
                     .data_bits = UART_DATA_8_BITS,
                     .parity = UART_PARITY_DISABLE,
                     .stop_bits = UART_STOP_BITS_1,
                     .flow_ctrl = UART_HW_FLOWCTRL_CTS_RTS,
                     .rx_flow_ctrl_thresh = 100,
                     .source_clk = UART_SCLK_DEFAULT};
  ESP_ERROR_CHECK(uart_driver_install(UART_PORT, 16384, 8192, 0, NULL, 0));
  ESP_ERROR_CHECK(uart_param_config(UART_PORT, &c));
  ESP_ERROR_CHECK(
      uart_set_pin(UART_PORT, CONFIG_RELAY_LINK_TX_IO, CONFIG_RELAY_LINK_RX_IO,
                   CONFIG_RELAY_LINK_RTS_IO, CONFIG_RELAY_LINK_CTS_IO));
  ESP_LOGI(TAG, "Link on UART%d at %d baud, RTS/CTS, TX %d RX %d RTS %d CTS %d",
           CONFIG_RELAY_LINK_UART_NUM, CONFIG_RELAY_LINK_BAUD,
           CONFIG_RELAY_LINK_TX_IO, CONFIG_RELAY_LINK_RX_IO,
           CONFIG_RELAY_LINK_RTS_IO, CONFIG_RELAY_LINK_CTS_IO);
}

// ============================================================================
// Receiving: both ends parse the same frames
// ============================================================================

typedef struct {
  uint32_t frames;   // whole frames with a good CRC
  uint32_t crc_fail; // whole frames with a bad one
  uint32_t lost;     // gaps in the sequence numbers of good frames
  uint32_t skipped;  // bytes thrown away looking for the start of a frame
  uint32_t streams;  // new stream ids seen
  uint32_t buf_max;  // most bytes waiting in the UART driver
  bool have_seq;
  uint16_t stream;
  uint32_t next_seq;
} rx_counts_t;

typedef void (*rx_handler_t)(const uint8_t *body, size_t len, int64_t rx_us);

typedef struct {
  uint8_t buf[MAX_BODY + 8];
  size_t have;
  size_t need; // body + CRC, once the length is known
  int state;   // 0 magic0, 1 magic1, 2 length, 3 body
} rx_parser_t;

static rx_counts_t s_rx;
static portMUX_TYPE s_rx_mux = portMUX_INITIALIZER_UNLOCKED;

static void rx_count_frame(const uint8_t *body) {
  uint16_t stream = (uint16_t)get16(body + 2);
  uint32_t seq = get32(body + 4);
  if (body[0] != TYPE_AUDIO) {
    return;
  }
  if (!s_rx.have_seq || stream != s_rx.stream) {
    s_rx.have_seq = true;
    s_rx.stream = stream;
    s_rx.streams++;
  } else if ((int32_t)(seq - s_rx.next_seq) > 0) {
    s_rx.lost += seq - s_rx.next_seq;
  }
  s_rx.next_seq = seq + 1;
}

static void rx_bytes(rx_parser_t *p, const uint8_t *d, size_t n, int64_t now,
                     rx_handler_t handler) {
  for (size_t i = 0; i < n; i++) {
    uint8_t b = d[i];
    switch (p->state) {
    case 0:
      if (b == MAGIC0) {
        p->state = 1;
      } else {
        s_rx.skipped++;
      }
      break;
    case 1:
      if (b == MAGIC1) {
        p->state = 2;
        p->have = 0;
      } else {
        s_rx.skipped += 2;
        p->state = b == MAGIC0 ? 1 : 0;
      }
      break;
    case 2:
      p->buf[p->have++] = b;
      if (p->have == 2) {
        size_t len = get16(p->buf);
        if (len < WIRE_HEAD || len > MAX_BODY) {
          s_rx.skipped += 4;
          p->state = 0;
        } else {
          p->need = len + 4;
          p->have = 0;
          p->state = 3;
        }
      }
      break;
    default:
      p->buf[p->have++] = b;
      if (p->have == p->need) {
        size_t len = p->need - 4;
        p->state = 0;
        if (esp_rom_crc32_le(0, p->buf, len) != get32(p->buf + len)) {
          s_rx.crc_fail++;
        } else {
          portENTER_CRITICAL(&s_rx_mux);
          s_rx.frames++;
          rx_count_frame(p->buf);
          portEXIT_CRITICAL(&s_rx_mux);
          handler(p->buf, len, now);
        }
      }
      break;
    }
  }
}

// Set while the main module has the UART for flashing the radio module.
static volatile bool s_paused;
static volatile uint32_t s_parked; // a bit per task that has let go

static void park(uint32_t bit) {
  s_parked |= bit;
  while (s_paused) {
    vTaskDelay(pdMS_TO_TICKS(10));
  }
  s_parked &= ~bit;
}

// Takes what has arrived as soon as any has, so a frame is timed by when its
// last byte came and not by when a fixed-size read filled up.
static void rx_task(void *arg) {
  rx_handler_t handler = (rx_handler_t)arg;
  static rx_parser_t parser;
  static uint8_t chunk[1024];
  for (;;) {
    if (s_paused) {
      park(1);
      parser.state = 0;
      continue;
    }
#if defined(CONFIG_RELAY_LINK_RADIO) && CONFIG_RELAY_LINK_PLAY_DELAY_MS > 0
    // The first timing: a frame is timed by when a 1 KB read filled.
    int n = uart_read_bytes(UART_PORT, chunk, sizeof(chunk), pdMS_TO_TICKS(20));
    if (n <= 0) {
      continue;
    }
    size_t waiting = 0;
    uart_get_buffered_data_len(UART_PORT, &waiting);
    if (waiting > s_rx.buf_max) {
      s_rx.buf_max = (uint32_t)waiting;
    }
    rx_bytes(&parser, chunk, (size_t)n, esp_timer_get_time(), handler);
#else
    int n = uart_read_bytes(UART_PORT, chunk, 1, pdMS_TO_TICKS(20));
    if (n <= 0) {
      continue;
    }
    size_t waiting = 0;
    uart_get_buffered_data_len(UART_PORT, &waiting);
    if (waiting > s_rx.buf_max) {
      s_rx.buf_max = (uint32_t)waiting;
    }
    if (waiting > sizeof(chunk) - 1) {
      waiting = sizeof(chunk) - 1;
    }
    if (waiting > 0) {
      int more = uart_read_bytes(UART_PORT, chunk + 1, waiting, 0);
      n += more > 0 ? more : 0;
    }
    rx_bytes(&parser, chunk, (size_t)n, esp_timer_get_time(), handler);
#endif
  }
}

static void rx_counts_json(cJSON *o, const rx_counts_t *r) {
  cJSON_AddNumberToObject(o, "frames", r->frames);
  cJSON_AddNumberToObject(o, "crc_fail", r->crc_fail);
  cJSON_AddNumberToObject(o, "lost", r->lost);
  cJSON_AddNumberToObject(o, "skipped_bytes", r->skipped);
  cJSON_AddNumberToObject(o, "streams", r->streams);
  cJSON_AddNumberToObject(o, "uart_buf_max", r->buf_max);
}

#ifdef CONFIG_RELAY_LINK_MAIN
// ============================================================================
// Main role: frames out, the radio's counts in
// ============================================================================

typedef struct {
  uint8_t *wire;
  size_t len;
  int64_t made_us;
} tx_slot_t;

static struct {
  QueueHandle_t free_q;
  QueueHandle_t send_q;
  tx_slot_t slots[POOL];
  tx_slot_t *cur;
  size_t pairs;
  uint16_t stream;
  uint32_t rate_hz;
  uint32_t seq;
  // counts
  uint32_t made;
  uint32_t dropped; // no slot free: the line has fallen behind
  uint32_t sent;
  int64_t wait_max_us; // made to handed to the driver
  int64_t write_max_us;
  SemaphoreHandle_t stat_lock;
  char *radio_json;
  int64_t radio_us;
} s_tx;

static void feed_pairs(const int16_t *pcm, size_t frames, uint32_t rate_hz,
                       int64_t play_us, int32_t volume_q15) {
#ifdef CONFIG_RELAY_MIC
  relay_mic_ref(pcm, frames, rate_hz, play_us);
#endif
  if (rate_hz != s_tx.rate_hz) {
    // The radio places samples by their number: a new rate starts over.
    s_tx.rate_hz = rate_hz;
    s_tx.stream = (uint16_t)esp_random();
    s_tx.seq = 0;
    s_tx.pairs = 0;
  }
  for (size_t i = 0; i < frames; i++) {
    if (s_tx.cur == NULL &&
        xQueueReceive(s_tx.free_q, &s_tx.cur, 0) != pdTRUE) {
      s_tx.cur = NULL;
    }
    if (s_tx.cur != NULL) {
      uint8_t *out =
          s_tx.cur->wire + 4 + WIRE_HEAD + LT_PCM_HEAD + s_tx.pairs * 4;
      put16(out, (uint16_t)pcm[2 * i]);
      put16(out + 2, (uint16_t)pcm[2 * i + 1]);
    }
    if (++s_tx.pairs < FRAME_PAIRS) {
      continue;
    }
    s_tx.pairs = 0;
    uint32_t seq = s_tx.seq++;
    if (s_tx.cur == NULL) {
      s_tx.dropped++; // these samples are gone; the number keeps their place
      continue;
    }
    // The frame's last sample is heard this long after the chunk's first.
    int64_t last_us = play_us + (int64_t)(i + 1) * 1000000 / rate_hz;
    lt_pcm_head_t head = {.rate_hz = rate_hz,
                          .pos = seq * FRAME_PAIRS,
                          .gain_q15 = (uint32_t)volume_q15};
    lt_pcm_head_pack(&head, s_tx.cur->wire + 4 + WIRE_HEAD);
    // tx_us goes in as the frame is handed to the line; see tx_task.
    s_tx.cur->len = wire_wrap(s_tx.cur->wire, TYPE_AUDIO, s_tx.stream, seq,
                              (uint32_t)last_us, AUDIO_BYTES);
    s_tx.cur->made_us = esp_timer_get_time();
    xQueueSend(s_tx.send_q, &s_tx.cur, 0);
    s_tx.cur = NULL;
    s_tx.made++;
  }
}

void relay_link_feed(int16_t *pcm, size_t frames, uint32_t rate_hz,
                     int64_t play_us, int32_t volume_q15) {
  if (s_tx.free_q == NULL) {
    return;
  }
#ifdef CONFIG_RELAY_MIC
  if (relay_mic_tone_on() && rate_hz != 0) {
    // Sent in place of what is played, at full level on the speakers.
    // In local mode this board plays it instead, and the radio sends it at
    // gain 0: the microphone then times this board's own output.
    static int16_t tone[2 * 512];
    bool local = relay_mic_tone_local();
    while (frames > 0) {
      size_t n = frames < 512 ? frames : 512;
      relay_mic_tone_fill(tone, n);
      if (local) {
        memcpy(pcm, tone, n * 2 * sizeof(int16_t));
      }
      feed_pairs(tone, n, rate_hz, play_us, local ? 0 : 32768);
      pcm += 2 * n;
      frames -= n;
      play_us += (int64_t)n * 1000000 / rate_hz;
    }
    return;
  }
#endif
  feed_pairs(pcm, frames, rate_hz, play_us, volume_q15);
}

static void tx_task(void *arg) {
  (void)arg;
  for (;;) {
    tx_slot_t *t;
    if (s_paused) {
      park(2);
      continue;
    }
    if (xQueueReceive(s_tx.send_q, &t, pdMS_TO_TICKS(20)) != pdTRUE) {
      continue;
    }
    if (s_paused) {
      s_tx.dropped++; // the link is busy flashing the radio module
      xQueueSend(s_tx.free_q, &t, portMAX_DELAY);
      continue;
    }
    int64_t now = esp_timer_get_time();
    if (now - t->made_us > s_tx.wait_max_us) {
      s_tx.wait_max_us = now - t->made_us;
    }
    // Stamp the time it goes, and the CRC again with it in.
    uint8_t *body = t->wire + 4;
    size_t len = t->len - 8;
    put32(body + 12, (uint32_t)now);
    put32(body + len, esp_rom_crc32_le(0, body, len));
    uart_write_bytes(UART_PORT, t->wire, t->len);
    int64_t took = esp_timer_get_time() - now;
    if (took > s_tx.write_max_us) {
      s_tx.write_max_us = took;
    }
    s_tx.sent++;
    xQueueSend(s_tx.free_q, &t, portMAX_DELAY);
  }
}

static void on_radio_frame(const uint8_t *body, size_t len, int64_t rx_us) {
  if (body[0] != TYPE_STAT) {
    return;
  }
  char *json = malloc(len - WIRE_HEAD + 1);
  if (json == NULL) {
    return;
  }
  memcpy(json, body + WIRE_HEAD, len - WIRE_HEAD);
  json[len - WIRE_HEAD] = 0;
  xSemaphoreTake(s_tx.stat_lock, portMAX_DELAY);
  free(s_tx.radio_json);
  s_tx.radio_json = json;
  s_tx.radio_us = rx_us;
  xSemaphoreGive(s_tx.stat_lock);
}

char *relay_link_status_json(void) {
  cJSON *root = cJSON_CreateObject();
  cJSON *m = cJSON_AddObjectToObject(root, "main");
  cJSON_AddNumberToObject(m, "rate_hz", s_tx.rate_hz);
  cJSON_AddNumberToObject(m, "frames_made", s_tx.made);
  cJSON_AddNumberToObject(m, "frames_sent", s_tx.sent);
  cJSON_AddNumberToObject(m, "frames_dropped", s_tx.dropped);
  cJSON_AddNumberToObject(m, "queue_wait_max_us", (double)s_tx.wait_max_us);
  cJSON_AddNumberToObject(m, "write_max_us", (double)s_tx.write_max_us);
  rx_counts_t r;
  portENTER_CRITICAL(&s_rx_mux);
  r = s_rx;
  portEXIT_CRITICAL(&s_rx_mux);
  rx_counts_json(cJSON_AddObjectToObject(m, "from_radio"), &r);
#ifdef CONFIG_RELAY_MIC
  relay_mic_status(cJSON_AddObjectToObject(root, "mic"));
#endif
  xSemaphoreTake(s_tx.stat_lock, portMAX_DELAY);
  if (s_tx.radio_json != NULL) {
    cJSON *radio = cJSON_Parse(s_tx.radio_json);
    if (radio != NULL) {
      cJSON_AddNumberToObject(
          radio, "age_ms",
          (double)((esp_timer_get_time() - s_tx.radio_us) / 1000));
      cJSON_AddItemToObject(root, "radio", radio);
    }
  }
  xSemaphoreGive(s_tx.stat_lock);
  char *text = cJSON_PrintUnformatted(root);
  cJSON_Delete(root);
  return text;
}

// ----------------------------------------------------------------------------
// Flashing the radio module over the link (esp-serial-flasher)
// ----------------------------------------------------------------------------

typedef struct {
  uint32_t addr, raw_len, z_len, off;
  uint8_t md5[16];
} region_t;

typedef struct {
  const uint8_t *img;
  size_t len;
  uint32_t baud;
  char *report;
  size_t report_len;
  esp_err_t result;
  SemaphoreHandle_t done;
} flash_job_t;

#define REPORT(...)                                                  \
  do {                                                               \
    size_t used_ = strlen(j->report);                                \
    snprintf(j->report + used_, j->report_len - used_, __VA_ARGS__); \
  } while (0)

static void release_pins(void) {
  gpio_reset_pin(CONFIG_RELAY_LINK_EN_IO); // inputs with pull-ups
  gpio_reset_pin(CONFIG_RELAY_LINK_BOOT_IO);
}

static void flash_job(flash_job_t *j) {
  j->result = ESP_FAIL;
  j->report[0] = 0;
  if (j->len < 32 || memcmp(j->img, "C5MR", 4) != 0) {
    REPORT("not a multi-region image\n");
    return;
  }
  uint32_t n;
  memcpy(&n, j->img + 4, 4);
  if (n == 0 || n > 16 || 32 + 32 * n > j->len) {
    REPORT("bad region table\n");
    return;
  }
  // Take the UART from the link's tasks.
  s_paused = true;
  for (int i = 0; i < 100 && s_parked != 3; i++) {
    vTaskDelay(pdMS_TO_TICKS(10));
  }
  if (s_parked != 3) {
    s_paused = false;
    REPORT("the link's tasks did not let go\n");
    return;
  }
  uart_driver_delete(UART_PORT);
  int64_t t0 = esp_timer_get_time();
  esp_loader_t loader;
  esp32_port_t port = {.port.ops = &esp32_uart_ops,
                       .baud_rate = 115200,
                       .uart_port = CONFIG_RELAY_LINK_UART_NUM,
                       .uart_rx_pin = CONFIG_RELAY_LINK_RX_IO,
                       .uart_tx_pin = CONFIG_RELAY_LINK_TX_IO,
                       .reset_pin = CONFIG_RELAY_LINK_EN_IO,
                       .boot_pin = CONFIG_RELAY_LINK_BOOT_IO,
                       .rx_buffer_size = 4096,
                       .tx_buffer_size = 4096};
  bool inited =
      esp_loader_init_serial(&loader, &port.port) == ESP_LOADER_SUCCESS;
  esp_loader_error_t e = ESP_LOADER_ERROR_FAIL;
  if (inited) {
    esp_loader_connect_args_t ca = ESP_LOADER_CONNECT_DEFAULT();
    e = esp_loader_connect_with_stub(&loader, &ca);
    if (e == ESP_LOADER_SUCCESS && j->baud != 115200) {
      e = esp_loader_change_transmission_rate(&loader, j->baud);
    }
  }
  REPORT("connect at %lu baud: %s (%lld ms)\n", (unsigned long)j->baud,
         e == ESP_LOADER_SUCCESS ? "ok" : "FAILED",
         (esp_timer_get_time() - t0) / 1000);
  for (uint32_t i = 0; e == ESP_LOADER_SUCCESS && i < n; i++) {
    region_t r;
    memcpy(&r, j->img + 32 + 32 * i, sizeof(r));
    if ((size_t)r.off + r.z_len > j->len) {
      e = ESP_LOADER_ERROR_INVALID_PARAM;
      break;
    }
    int64_t ts = esp_timer_get_time();
    esp_loader_flash_deflate_cfg_t dc = {.offset = r.addr,
                                         .image_size = r.raw_len,
                                         .compressed_size = r.z_len,
                                         .block_size = 0x4000};
    e = esp_loader_flash_deflate_start(&loader, &dc);
    for (uint32_t done = 0; e == ESP_LOADER_SUCCESS && done < r.z_len;) {
      uint32_t k = r.z_len - done < 0x4000 ? r.z_len - done : 0x4000;
      // The library takes a non-const buffer; it does not write to it.
      e = esp_loader_flash_deflate_write(&loader, &dc,
                                         (void *)(j->img + r.off + done), k);
      done += k;
    }
    if (e == ESP_LOADER_SUCCESS) {
      e = esp_loader_flash_deflate_finish(&loader, &dc);
    }
    if (e == ESP_LOADER_SUCCESS) {
      uint8_t hex[33]; // the library compares against the MD5 as hex text
      for (int k = 0; k < 16; k++) {
        snprintf((char *)hex + 2 * k, 3, "%02x", r.md5[k]);
      }
      e = esp_loader_flash_verify_known_md5(&loader, r.addr, r.raw_len, hex);
    }
    REPORT("0x%06lx: %lu bytes (%lu compressed): %s (%lld ms)\n",
           (unsigned long)r.addr, (unsigned long)r.raw_len,
           (unsigned long)r.z_len,
           e == ESP_LOADER_SUCCESS ? "written, MD5 verified" : "FAILED",
           (esp_timer_get_time() - ts) / 1000);
  }
  if (inited) {
    esp_loader_reset_target(&loader); // boot strap high: boots from flash
    esp_loader_deinit(&loader);
  }
  release_pins();
  REPORT("%s, %lld ms in all\n", e == ESP_LOADER_SUCCESS ? "PASS" : "FAIL",
         (esp_timer_get_time() - t0) / 1000);
  ESP_LOGI(TAG, "Radio module flash: %s",
           e == ESP_LOADER_SUCCESS ? "done" : "FAILED");
  uart_open();
  s_paused = false;
  j->result = e == ESP_LOADER_SUCCESS ? ESP_OK : ESP_FAIL;
}

static void flash_task(void *arg) {
  flash_job_t *j = arg;
  flash_job(j);
  xSemaphoreGive(j->done);
  vTaskDelete(NULL);
}

esp_err_t relay_link_flash_radio(const uint8_t *img, size_t len, uint32_t baud,
                                 char *report, size_t report_len) {
  flash_job_t j = {.img = img,
                   .len = len,
                   .baud = baud,
                   .report = report,
                   .report_len = report_len,
                   .done = xSemaphoreCreateBinary()};
  if (j.done == NULL ||
      xTaskCreate(flash_task, "relay_flash", 8192, &j, 5, NULL) != pdPASS) {
    if (j.done != NULL) {
      vSemaphoreDelete(j.done);
    }
    snprintf(report, report_len, "no memory for the flash task\n");
    return ESP_ERR_NO_MEM;
  }
  xSemaphoreTake(j.done, portMAX_DELAY);
  vSemaphoreDelete(j.done);
  return j.result;
}

static void log_task(void *arg) {
  (void)arg;
  for (;;) {
    vTaskDelay(pdMS_TO_TICKS(10000));
    char *text = relay_link_status_json();
    if (text != NULL) {
      ESP_LOGI(TAG, "%s", text);
      free(text);
    }
  }
}

void relay_link_start(void) {
  release_pins();
  uart_open();
  s_tx.stat_lock = xSemaphoreCreateMutex();
  s_tx.free_q = xQueueCreate(POOL, sizeof(tx_slot_t *));
  s_tx.send_q = xQueueCreate(POOL, sizeof(tx_slot_t *));
  for (int i = 0; i < POOL; i++) {
    s_tx.slots[i].wire = heap_caps_malloc(MAX_WIRE, MALLOC_CAP_INTERNAL);
    tx_slot_t *t = &s_tx.slots[i];
    xQueueSend(s_tx.free_q, &t, 0);
  }
  xTaskCreate(tx_task, "relay_tx", 3072, NULL, 10, NULL);
  xTaskCreate(rx_task, "relay_rx", 3072, (void *)on_radio_frame, 4, NULL);
  xTaskCreate(log_task, "relay_log", 3072, NULL, 2, NULL);
}

#else // CONFIG_RELAY_LINK_RADIO
// ============================================================================
// Radio role: frames in, played; counts out
// ============================================================================

static void on_main_frame(const uint8_t *body, size_t len, int64_t rx_us) {
  if (body[0] != TYPE_AUDIO) {
    return;
  }
#ifdef CONFIG_LINK_TEST
  // Sent on by ESP-NOW for the speakers to play; nothing is played here.
  (void)rx_us;
  lt_pcm_head_t head;
  const uint8_t *audio = body + WIRE_HEAD;
  size_t audio_len = len - WIRE_HEAD;
  if (!lt_pcm_head_parse(audio, audio_len, &head)) {
    return;
  }
  linktest_relay_feed(audio + LT_PCM_HEAD, (audio_len - LT_PCM_HEAD) / 4,
                      head.rate_hz, head.gain_q15, (uint16_t)get16(body + 2));
#else
  lt_header_t h = {.format = LT_FORMAT_PCM2,
                   .stream_id = (uint16_t)get16(body + 2),
                   .frame_no = get32(body + 4),
                   .frame_len = (uint16_t)(len - WIRE_HEAD),
                   .frame_us = get32(body + 8),
                   .tx_us = get32(body + 12)};
  // The frame arrived whole at rx_us; it began to leave the main module at
  // tx_us on its clock, and spent its length on the wire. The player follows
  // that clock from these, as it does by radio.
#if CONFIG_RELAY_LINK_PLAY_DELAY_MS > 0
  int64_t wire_us = 0;
#else
  int64_t wire_us =
      (int64_t)(4 + len + 4) * 10 * 1000000 / CONFIG_RELAY_LINK_BAUD;
#endif
  linktest_player_packet(&h, rx_us - wire_us);
  linktest_player_frame(&h, body + WIRE_HEAD, len - WIRE_HEAD);
#endif
}

static void status_task(void *arg) {
  (void)arg;
#define STAT_MAX (AUDIO_BYTES - 16)
  static uint8_t wire[4 + WIRE_HEAD + STAT_MAX + 4];
  uint32_t n = 0;
  for (;;) {
    vTaskDelay(pdMS_TO_TICKS(1000));
#ifndef CONFIG_LINK_TEST
    linktest_player_tick();
#endif
    cJSON *o = cJSON_CreateObject();
    cJSON_AddNumberToObject(o, "up_s",
                            (double)(esp_timer_get_time() / 1000000));
    rx_counts_t r;
    portENTER_CRITICAL(&s_rx_mux);
    r = s_rx;
    portEXIT_CRITICAL(&s_rx_mux);
    rx_counts_json(cJSON_AddObjectToObject(o, "from_main"), &r);
#ifdef CONFIG_LINK_TEST
    linktest_sender_summary(cJSON_AddObjectToObject(o, "espnow"));
#else
    linktest_player_status(cJSON_AddObjectToObject(o, "player"));
#endif
    char *text = cJSON_PrintUnformatted(o);
    cJSON_Delete(o);
    if (text == NULL) {
      continue;
    }
    size_t len = strlen(text);
    if (len <= STAT_MAX) {
      memcpy(wire + 4 + WIRE_HEAD, text, len);
      size_t total = wire_wrap(wire, TYPE_STAT, 0, n++, 0, len);
      uart_write_bytes(UART_PORT, wire, total);
    }
    if (n % 10 == 1) {
      ESP_LOGI(TAG, "%s", text);
    }
    free(text);
  }
}

void relay_link_start(void) {
  uart_open();
  // Frames are stamped with when they are to be heard (the main module
  // renders ahead by its lead), so they are played then, with no delay.
  linktest_player_set_delay_ms(CONFIG_RELAY_LINK_PLAY_DELAY_MS);
  xTaskCreate(rx_task, "relay_rx", 4096, (void *)on_main_frame, 10, NULL);
  xTaskCreate(status_task, "relay_stat", 4096, NULL, 3, NULL);
}

void relay_link_feed(int16_t *pcm, size_t frames, uint32_t rate_hz,
                     int64_t play_us, int32_t volume_q15) {
  (void)pcm;
  (void)frames;
  (void)rate_hz;
  (void)play_us;
  (void)volume_q15;
}

char *relay_link_status_json(void) {
  return NULL;
}
#endif

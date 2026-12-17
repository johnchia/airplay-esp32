// The relay's radio load: 512-pair frames of 16-bit stereo cut into two shards
// with two parity shards, 1 ms apart, on the raw send path at 24 Mbps. The
// packets are the link test's own (main/linktest), with the gain at 0 so that a
// listener in range plays silence and not the test pattern.
#include "radio.h"
#include "esp_event.h"
#include "esp_random.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "linktest_fec.h"
#include "linktest_proto.h"
#include <inttypes.h>
#include <stdio.h>
#include <string.h>

#define FEC_K      2
#define FEC_M      2
#define SHARDS     (FEC_K + FEC_M)
#define FRAME_LEN  (LT_PCM_HEAD + RADIO_SAMPLES * 4)
#define SHARD_LEN  ((FRAME_LEN + FEC_K - 1) / FEC_K)
#define SLOTS      8
#define TX_CAP     4
#define GIVE_UP_US 40000
#define STUCK_US   500000
#define RATE_MBPS  24

#define RAW_HEAD      32
#define RAW_ELEM_HEAD 7
#define RAW_ELEM_BODY 250

typedef struct {
  uint32_t no;
  int64_t due_us;
  uint8_t data[FRAME_LEN];
} slot_t;

static slot_t s_slot[SLOTS];
static uint32_t s_put, s_get; // frames queued and done
static unsigned s_shard;      // next one of the frame at s_get
static uint16_t s_stream;
static volatile bool s_on;
static TaskHandle_t s_task;
static uint8_t s_raw[1500];

static uint32_t s_sent_at[16];
static volatile uint32_t s_head, s_tail;

static struct {
  uint32_t frames, packets, ok, fail, gave_up, no_mem, err, overflow, resync;
  uint32_t skipped; // audio frames not sent: the port had started again
  uint32_t late_max, confirm_max, rate;
} s_n;

static void on_confirm(const esp_80211_tx_info_t *info) {
  if (info->tx_status == WIFI_SEND_SUCCESS) {
    s_n.ok++;
  } else {
    s_n.fail++;
  }
  s_n.rate = info->rate;
  uint32_t tail = s_tail;
  if (tail != s_head) {
    uint32_t took = (uint32_t)esp_timer_get_time() - s_sent_at[tail % 16];
    s_tail = tail + 1;
    if (took > s_n.confirm_max) {
      s_n.confirm_max = took;
    }
  }
}

static esp_err_t send_raw(const uint8_t *pkt, size_t len) {
  static const uint8_t oui[3] = {0x18, 0xFE, 0x34};
  memset(s_raw, 0, RAW_HEAD);
  s_raw[0] = 0xD0;
  memset(s_raw + 4, 0xFF, 6);
  esp_wifi_get_mac(WIFI_IF_STA, s_raw + 10);
  memset(s_raw + 16, 0xFF, 6);
  s_raw[24] = 127;
  memcpy(s_raw + 25, oui, 3);
  uint32_t random = esp_random();
  memcpy(s_raw + 28, &random, 4);
  size_t at = RAW_HEAD;
  while (len > 0) {
    size_t n = len > RAW_ELEM_BODY ? RAW_ELEM_BODY : len;
    len -= n;
    s_raw[at] = 221;
    s_raw[at + 1] = (uint8_t)(n + 5);
    memcpy(s_raw + at + 2, oui, 3);
    s_raw[at + 5] = 4;
    s_raw[at + 6] = (uint8_t)(2 | (len > 0 ? 0x10 : 0));
    memcpy(s_raw + at + RAW_ELEM_HEAD, pkt, n);
    pkt += n;
    at += RAW_ELEM_HEAD + n;
  }
  return esp_wifi_80211_tx(WIFI_IF_STA, s_raw, (int)at, true);
}

// False if the packet has to wait.
static bool send_shard(const slot_t *f, unsigned i) {
  static uint8_t pkt[LT_HEADER_SIZE + SHARD_LEN];
  int64_t now = esp_timer_get_time();
  uint32_t late = (uint32_t)(now - f->due_us - i * 1000);
  if (late > s_n.late_max) {
    s_n.late_max = late;
  }
  if (late > GIVE_UP_US) {
    s_n.gave_up++;
    return true;
  }
  if (s_head - s_tail >= TX_CAP) {
    if ((uint32_t)now - s_sent_at[s_tail % 16] < STUCK_US) {
      return false;
    }
    s_tail = s_head;
    s_n.resync++;
  }
  lt_header_t h = {.format = LT_FORMAT_PCM2,
                   .stream_id = s_stream,
                   .frag_idx = (uint8_t)i,
                   .frag_count = SHARDS,
                   .frame_no = f->no,
                   .frame_len = FRAME_LEN,
                   .fec_k = FEC_K,
                   .fec_m = FEC_M,
                   .copy_count = 1,
                   .rate_mbps = RATE_MBPS,
                   .spacing_ms = 1,
                   .tx_us = (uint32_t)now,
                   .frame_us = (uint32_t)f->due_us};
  lt_header_pack(&h, pkt);
  uint8_t *body = pkt + LT_HEADER_SIZE;
  if (i < FEC_K) {
    size_t off = i * SHARD_LEN;
    size_t n = FRAME_LEN - off < SHARD_LEN ? FRAME_LEN - off : SHARD_LEN;
    memcpy(body, f->data + off, n);
    memset(body + n, 0, SHARD_LEN - n);
  } else {
    lt_fec_parity(f->data, FRAME_LEN, FEC_K, i - FEC_K, body);
  }
  // Noted first: the confirmation can come before the call returns
  s_sent_at[s_head % 16] = (uint32_t)now;
  s_head++;
  esp_err_t err = send_raw(pkt, sizeof(pkt));
  if (err == ESP_OK) {
    s_n.packets++;
    return true;
  }
  s_head--;
  if (err == ESP_ERR_NO_MEM) {
    s_n.no_mem++;
    return false;
  }
  s_n.err++;
  return true;
}

static void radio_task(void *arg) {
  uint32_t epoch = 0, pos = 0;
  bool synced = false;
  for (;;) {
    vTaskDelay(1);
    if (!s_on) {
      synced = false;
      s_get = s_put;
      s_shard = 0;
      continue;
    }
    uint32_t e, have = bus_received(&e);
    if (!synced || e != epoch || have - pos > 16 * RADIO_SAMPLES) {
      if (synced) {
        s_n.skipped++;
      }
      synced = true;
      epoch = e;
      pos = have;
    }
    while (have - pos >= RADIO_SAMPLES) {
      if (s_put - s_get == SLOTS) {
        s_n.overflow++;
      } else {
        slot_t *f = &s_slot[s_put % SLOTS];
        static uint32_t no;
        f->no = no++;
        f->due_us = esp_timer_get_time();
        lt_pcm_head_t head = {
            .rate_hz = 48000, .pos = f->no * RADIO_SAMPLES, .gain_q15 = 0};
        lt_pcm_head_pack(&head, f->data);
        bus_copy(pos, RADIO_SAMPLES, (int16_t *)(f->data + LT_PCM_HEAD));
        s_put++;
        s_n.frames++;
      }
      pos += RADIO_SAMPLES;
    }
    while (s_get != s_put) {
      const slot_t *f = &s_slot[s_get % SLOTS];
      if (esp_timer_get_time() < f->due_us + s_shard * 1000 ||
          !send_shard(f, s_shard)) {
        break;
      }
      if (++s_shard == SHARDS) {
        s_shard = 0;
        s_get++;
      }
    }
  }
}

void radio_start(uint8_t channel) {
  static bool ready;
  if (!ready) {
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    wifi_init_config_t wc = WIFI_INIT_CONFIG_DEFAULT();
    wc.nvs_enable = 0; // leave the stored settings alone
    ESP_ERROR_CHECK(esp_wifi_init(&wc));
    ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_register_80211_tx_cb(on_confirm));
    s_stream = (uint16_t)esp_random();
    // As the relay's sender task: above the rest, below the driver's
    xTaskCreate(radio_task, "radio", 4096, NULL, 15, &s_task);
    ready = true;
  }
  ESP_ERROR_CHECK(esp_wifi_start());
  ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE));
  ESP_ERROR_CHECK(esp_wifi_set_country_code("CA", false));
  ESP_ERROR_CHECK(esp_wifi_set_max_tx_power(80));
  ESP_ERROR_CHECK(esp_wifi_set_channel(channel, WIFI_SECOND_CHAN_NONE));
  wifi_tx_rate_config_t rc = {.phymode = WIFI_PHY_MODE_11A,
                              .rate = WIFI_PHY_RATE_24M};
  ESP_ERROR_CHECK(esp_wifi_config_80211_tx(WIFI_IF_STA, &rc));
  s_head = s_tail = 0;
  s_on = true;
}

void radio_stop(void) {
  if (s_on) {
    s_on = false;
    vTaskDelay(pdMS_TO_TICKS(50));
    ESP_ERROR_CHECK(esp_wifi_stop());
  }
}

void radio_clear(void) {
  memset(&s_n, 0, sizeof(s_n));
}

void radio_print(void) {
  uint8_t ch = 0;
  wifi_second_chan_t second;
  if (s_on) {
    esp_wifi_get_channel(&ch, &second);
  }
  printf("radio: %s ch=%u frames=%" PRIu32 " packets=%" PRIu32 " ok=%" PRIu32
         " fail=%" PRIu32 " gave_up=%" PRIu32 " no_mem=%" PRIu32 " err=%" PRIu32
         " overflow=%" PRIu32 " resync=%" PRIu32 " skipped=%" PRIu32
         " late_max=%" PRIu32 "us confirm_max=%" PRIu32 "us rate=%" PRIu32 "\n",
         s_on ? "on" : "off", ch, s_n.frames, s_n.packets, s_n.ok, s_n.fail,
         s_n.gave_up, s_n.no_mem, s_n.err, s_n.overflow, s_n.resync,
         s_n.skipped, s_n.late_max, s_n.confirm_max, s_n.rate);
}

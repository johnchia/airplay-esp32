// Relay-EH bench test, Part 3: the C5, the part under test. One I2S port, slave
// in both directions on clocks it does not own; sends back what it receives
// after a fixed delay. Wiring and commands: ../README.md.
#include "check.h"
#include "radio.h"
#include "driver/gpio.h"
#include "driver/i2s_std.h"
#include "esp_cpu.h"
#include "esp_rom_sys.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "soc/gpio_reg.h"
#include <inttypes.h>
#include <stdio.h>
#include <string.h>

#define PIN_WS   GPIO_NUM_2
#define PIN_BCLK GPIO_NUM_3
#define PIN_DIN  GPIO_NUM_0
#define PIN_DOUT GPIO_NUM_1
#define REQ      GPIO_NUM_6  // high: be clock master
#define ACK      GPIO_NUM_10 // high: we are

#define RING_BUFS   34
#define RING_FRAMES (RING_BUFS * FRAMES)
// The transmit ring, a buffer not yet received, and some room
#define DELAY_MIN ((BUFS + 2) * FRAMES)
#define DELAY_MAX (RING_FRAMES - 2 * FRAMES)

typedef enum { M_OFF, M_SLAVE, M_RX_ONLY, M_MASTER } bus_mode_t;

// Which buffer a DMA event is about, so that events that were merged because
// the interrupt came late are seen and made up for.
typedef struct {
  void *order[BUFS];
  int known, last;
  uint32_t count; // buffers finished since the start
  uint32_t merged;
} dma_pos_t;

static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
static SemaphoreHandle_t s_lock; // mode changes
static bus_mode_t s_mode;
static bus_mode_t s_slave_mode = M_SLAVE;
static uint32_t s_rate = 44100;
static int s_delay = 2688; // samples, 56 ms at 48 kHz
static int s_bclk_div = 16;

static i2s_chan_handle_t s_tx, s_rx;
static uint32_t s_ring[RING_FRAMES * 2];
static dma_pos_t s_rp, s_tp;
static check_t s_ck;
static int64_t s_rx_us, s_rx_first_us, s_start_us;
static bool s_aligned;
static int32_t s_offset; // receive position less transmit position, samples
static uint32_t s_fill = SRC_C5;
static uint32_t s_epoch; // port starts
static uint32_t s_idle_from;

static uint32_t s_underruns, s_overruns, s_lost, s_rearms;
static int32_t s_room_min = INT32_MAX; // samples to spare when refilling
static uint64_t s_isr_cycles;
static uint32_t s_isr_max;
static int64_t s_clear_us;

static int IRAM_ATTR dma_advance(dma_pos_t *p, void *buf) {
  if (p->known < BUFS) {
    p->order[p->known] = buf;
    p->last = p->known++;
    p->count++;
    return 1;
  }
  int i = 0;
  while (i < BUFS - 1 && p->order[i] != buf) {
    i++;
  }
  int k = (i - p->last + BUFS) % BUFS;
  if (k == 0) {
    k = BUFS;
  }
  p->last = i;
  p->count += k;
  p->merged += k - 1;
  return k;
}

static void IRAM_ATTR isr_account(uint32_t from) {
  uint32_t n = esp_cpu_get_cycle_count() - from;
  s_isr_cycles += n;
  if (n > s_isr_max) {
    s_isr_max = n;
  }
}

static bool IRAM_ATTR on_recv(i2s_chan_handle_t h, i2s_event_data_t *e,
                              void *arg) {
  uint32_t c0 = esp_cpu_get_cycle_count();
  portENTER_CRITICAL_ISR(&s_mux);
  int64_t now = esp_timer_get_time();
  int k = dma_advance(&s_rp, e->dma_buf);
  for (int j = k - 1; j >= 0; j--) {
    const uint32_t *b = s_rp.order[(s_rp.last - j + BUFS) % BUFS];
    uint32_t at = (s_rp.count - 1 - j) % RING_BUFS;
    memcpy(&s_ring[at * FRAMES * 2], b, BUF_BYTES);
    check_run(&s_ck, b, FRAMES, now);
  }
  if (s_rp.count == 1) {
    s_rx_first_us = now;
  }
  s_rx_us = now;
  isr_account(c0);
  portEXIT_CRITICAL_ISR(&s_mux);
  return false;
}

// The two directions count from different starts. Fixed once, and from then on
// the delay can only change by a slip.
static void IRAM_ATTR align(int64_t now) {
  if (s_rp.count < 4 || s_tp.count < 4) {
    return;
  }
  int64_t span = s_rx_us - s_rx_first_us;
  int64_t part =
      ((now - s_rx_us) * (int64_t)(s_rp.count - 1) * FRAMES + span / 2) / span;
  s_offset = (int32_t)(s_rp.count * FRAMES + part - s_tp.count * FRAMES);
  s_aligned = true;
}

static void IRAM_ATTR refill(uint32_t *b, uint32_t play_buf) {
  int64_t from = (int64_t)play_buf * FRAMES + s_offset - s_delay;
  int64_t have = (int64_t)s_rp.count * FRAMES;
  if (!s_aligned || from < 0) {
    memset(b, 0, BUF_BYTES);
    return;
  }
  int32_t room = (int32_t)(have - from - FRAMES);
  if (room < s_room_min) {
    s_room_min = room;
  }
  if (room < 0 || from < have - RING_FRAMES) {
    if (room < 0) {
      s_underruns++;
    } else {
      s_overruns++;
    }
    memset(b, 0, BUF_BYTES);
    return;
  }
  uint32_t at = (uint32_t)(from % RING_FRAMES);
  uint32_t n = RING_FRAMES - at < FRAMES ? RING_FRAMES - at : FRAMES;
  memcpy(b, &s_ring[at * 2], n * 8);
  memcpy(b + n * 2, s_ring, (FRAMES - n) * 8);
}

static bool IRAM_ATTR on_sent(i2s_chan_handle_t h, i2s_event_data_t *e,
                              void *arg) {
  uint32_t c0 = esp_cpu_get_cycle_count();
  portENTER_CRITICAL_ISR(&s_mux);
  int k = dma_advance(&s_tp, e->dma_buf);
  if (!s_aligned) {
    align(esp_timer_get_time());
  }
  for (int j = k - 1; j >= 0; j--) {
    refill(s_tp.order[(s_tp.last - j + BUFS) % BUFS],
           s_tp.count - 1 - j + BUFS);
  }
  isr_account(c0);
  portEXIT_CRITICAL_ISR(&s_mux);
  return false;
}

static bool IRAM_ATTR on_sent_master(i2s_chan_handle_t h, i2s_event_data_t *e,
                                     void *arg) {
  s_fill = pat_fill(e->dma_buf, FRAMES, s_fill);
  return false;
}

uint32_t bus_received(uint32_t *epoch) {
  portENTER_CRITICAL(&s_mux);
  uint32_t n = s_rp.count * FRAMES;
  *epoch = s_epoch;
  portEXIT_CRITICAL(&s_mux);
  return n;
}

void bus_copy(uint32_t from, int n, int16_t *out) {
  uint32_t at = from % RING_FRAMES;
  for (int i = 0; i < n; i++) {
    out[2 * i] = (int16_t)(s_ring[2 * at] >> 16);
    out[2 * i + 1] = (int16_t)(s_ring[2 * at + 1] >> 16);
    at = at + 1 == RING_FRAMES ? 0 : at + 1;
  }
}

static void bus_stop(void) {
  i2s_chan_handle_t *ch[] = {&s_tx, &s_rx};
  for (int i = 0; i < 2; i++) {
    if (*ch[i]) {
      ESP_ERROR_CHECK(i2s_channel_disable(*ch[i]));
      ESP_ERROR_CHECK(i2s_del_channel(*ch[i]));
      *ch[i] = NULL;
    }
  }
  // Inputs, and low while nobody drives the clocks
  gpio_config_t in = {.pin_bit_mask = BIT64(PIN_WS) | BIT64(PIN_BCLK),
                      .mode = GPIO_MODE_INPUT,
                      .pull_down_en = GPIO_PULLDOWN_ENABLE};
  ESP_ERROR_CHECK(gpio_config(&in));
  s_mode = M_OFF;
}

static void bus_start(bus_mode_t mode) {
  bool master = mode == M_MASTER;
  bool tx = mode != M_RX_ONLY, rx = !master;
  i2s_chan_config_t cc = I2S_CHANNEL_DEFAULT_CONFIG(
      I2S_NUM_0, master ? I2S_ROLE_MASTER : I2S_ROLE_SLAVE);
  cc.dma_desc_num = BUFS;
  cc.dma_frame_num = FRAMES;
  ESP_ERROR_CHECK(i2s_new_channel(&cc, tx ? &s_tx : NULL, rx ? &s_rx : NULL));
  i2s_std_config_t sc = {
      .clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(master ? s_rate : 48000),
      .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_32BIT,
                                                      I2S_SLOT_MODE_STEREO),
      .gpio_cfg = {.mclk = I2S_GPIO_UNUSED,
                   .bclk = PIN_BCLK,
                   .ws = PIN_WS,
                   .dout = PIN_DOUT,
                   .din = PIN_DIN},
  };
  sc.clk_cfg.bclk_div = s_bclk_div;

  portENTER_CRITICAL(&s_mux);
  uint32_t rm = s_rp.merged, tm = s_tp.merged;
  memset(&s_rp, 0, sizeof(s_rp));
  memset(&s_tp, 0, sizeof(s_tp));
  s_rp.merged = rm;
  s_tp.merged = tm;
  s_aligned = false;
  s_epoch++;
  s_rx_us = 0;
  portEXIT_CRITICAL(&s_mux);

  if (rx) {
    i2s_event_callbacks_t cb = {.on_recv = on_recv};
    ESP_ERROR_CHECK(i2s_channel_init_std_mode(s_rx, &sc));
    ESP_ERROR_CHECK(i2s_channel_register_event_callback(s_rx, &cb, NULL));
  }
  if (tx) {
    i2s_event_callbacks_t cb = {.on_sent = master ? on_sent_master : on_sent};
    ESP_ERROR_CHECK(i2s_channel_init_std_mode(s_tx, &sc));
    ESP_ERROR_CHECK(i2s_channel_register_event_callback(s_tx, &cb, NULL));
  }
  if (master) {
    static uint32_t buf[FRAMES * 2];
    s_fill = SRC_C5 | ((s_fill + 100000) & PAT_MASK);
    for (int i = 0; i < BUFS; i++) {
      size_t n;
      s_fill = pat_fill(buf, FRAMES, s_fill);
      ESP_ERROR_CHECK(i2s_channel_preload_data(s_tx, buf, sizeof(buf), &n));
    }
  }
  if (rx) {
    ESP_ERROR_CHECK(i2s_channel_enable(s_rx));
  }
  if (tx) {
    ESP_ERROR_CHECK(i2s_channel_enable(s_tx));
  }
  s_start_us = esp_timer_get_time();
  s_mode = mode;
}

static void set_mode(bus_mode_t mode) {
  xSemaphoreTake(s_lock, portMAX_DELAY);
  bus_stop();
  bus_start(mode);
  gpio_set_level(ACK, mode == M_MASTER);
  xSemaphoreGive(s_lock);
}

// Follows the S3's request line, and starts the port again when the clocks have
// gone or the stream stays garbled.
static void bus_task(void *arg) {
  int req = 0, bad = 0;
  for (;;) {
    vTaskDelay(pdMS_TO_TICKS(5));
    int r = gpio_get_level(REQ);
    if (r != req) {
      req = r;
      set_mode(r ? M_MASTER : s_slave_mode);
      bad = 0;
      continue;
    }
    if (s_mode != M_SLAVE && s_mode != M_RX_ONLY) {
      continue;
    }
    portENTER_CRITICAL(&s_mux);
    int64_t last = s_rx_us;
    bool garbled = s_ck.state == CK_GARBAGE;
    portEXIT_CRITICAL(&s_mux);
    if (!last) {
      continue; // armed, no clocks since
    }
    if (esp_timer_get_time() - last > 30000) {
      s_lost++;
      set_mode(s_mode);
      bad = 0;
      continue;
    }
    bad = garbled ? bad + 1 : 0;
    if (bad >= 100) {
      s_rearms++;
      set_mode(s_mode);
      bad = 0;
    }
  }
}

static void stat_clear(void) {
  portENTER_CRITICAL(&s_mux);
  ck_state_t st = s_ck.state;
  uint32_t src = s_ck.src, expect = s_ck.expect;
  memset(&s_ck, 0, sizeof(s_ck));
  s_ck.state = st;
  s_ck.src = src;
  s_ck.expect = expect;
  s_underruns = s_overruns = s_lost = s_rearms = 0;
  s_rp.merged = s_tp.merged = 0;
  s_room_min = INT32_MAX;
  s_isr_cycles = 0;
  s_isr_max = 0;
  s_clear_us = esp_timer_get_time();
  s_idle_from = ulTaskGetIdleRunTimeCounter();
  portEXIT_CRITICAL(&s_mux);
}

static void cmd_stat(void) {
  static const char *const mn[] = {"off", "slave", "rx-only", "master"};
  static check_t c;
  portENTER_CRITICAL(&s_mux);
  c = s_ck;
  int64_t now = esp_timer_get_time(), last = s_rx_us;
  int64_t span = s_rx_us - s_rx_first_us;
  uint32_t n = s_rp.count, rm = s_rp.merged, tm = s_tp.merged;
  uint64_t cyc = s_isr_cycles;
  uint32_t cmax = s_isr_max;
  int32_t room = s_room_min;
  portEXIT_CRITICAL(&s_mux);
  double t = (double)(now - s_clear_us) / 1e6;
  uint32_t mhz = esp_rom_get_cpu_ticks_per_us();
  printf("c5: t=%.1f mode=%s div=%d clocks=%s rate=%.1f delay_set=%d "
         "aligned=%d offset=%" PRId32 " underruns=%" PRIu32 " overruns=%" PRIu32
         " merged=%" PRIu32 "/%" PRIu32 " lost=%" PRIu32 " rearms=%" PRIu32,
         t, mn[s_mode], s_bclk_div, last && now - last < 30000 ? "yes" : "no",
         n > 1 && span > 0 ? (n - 1) * (double)FRAMES * 1e6 / (double)span : 0,
         s_delay, s_aligned, s_offset, s_underruns, s_overruns, rm, tm, s_lost,
         s_rearms);
  if (room != INT32_MAX) {
    printf(" room_min=%" PRId32, room);
  }
  // The idle task's share, which takes the interrupts' time as its own
  uint32_t idle = ulTaskGetIdleRunTimeCounter() - s_idle_from;
  printf(" isr=%.2f%% isr_max=%" PRIu32 "us cpu=%.1f%%\n",
         (double)cyc / mhz / 1e4 / t, cmax / mhz,
         100.0 - (double)idle / 1e4 / t);
  radio_print();
  check_print(&c);
}

// Edges and level on every free pin of the kit's J1, in header order, over
// 20 ms with the port stopped, to check the wiring: WS shows 2 edges a sample,
// BCLK more than can be counted here.
static void cmd_pins(void) {
  static const uint8_t pins[] = {2, 3, 0, 1, 6, 7, 8, 9, 10, 26, 25};
  enum { N = sizeof(pins) };
  uint32_t edges[N] = {0}, high[N] = {0}, n = 0;
  xSemaphoreTake(s_lock, portMAX_DELAY);
  bus_mode_t mode = s_mode;
  bus_stop();
  for (int i = 0; i < N; i++) {
    if (pins[i] != ACK) {
      gpio_set_direction(pins[i], GPIO_MODE_INPUT);
      gpio_set_pull_mode(pins[i], GPIO_PULLDOWN_ONLY);
    }
  }
  uint32_t was = REG_READ(GPIO_IN_REG);
  int64_t end = esp_timer_get_time() + 20000;
  while (esp_timer_get_time() < end) {
    for (int k = 0; k < 64; k++) {
      uint32_t in = REG_READ(GPIO_IN_REG), diff = in ^ was;
      was = in;
      for (int i = 0; i < N; i++) {
        edges[i] += diff >> pins[i] & 1;
        high[i] += in >> pins[i] & 1;
      }
      n++;
    }
  }
  if (mode != M_OFF) {
    bus_start(mode);
  }
  xSemaphoreGive(s_lock);
  for (int i = 0; i < N; i++) {
    printf("GPIO%d: %" PRIu32 " edges/s, high %" PRIu32 " %%\n", pins[i],
           edges[i] * 50, (uint32_t)((uint64_t)high[i] * 100 / n));
  }
}

void app_main(void) {
  console_init();
  s_lock = xSemaphoreCreateMutex();
  gpio_config_t req = {.pin_bit_mask = BIT64(REQ),
                       .mode = GPIO_MODE_INPUT,
                       .pull_down_en = GPIO_PULLDOWN_ENABLE};
  ESP_ERROR_CHECK(gpio_config(&req));
  gpio_config_t ack = {.pin_bit_mask = BIT64(ACK), .mode = GPIO_MODE_OUTPUT};
  // Tells the S3 that the program runs
  gpio_set_level(ACK, 1);
  ESP_ERROR_CHECK(gpio_config(&ack));
  vTaskDelay(pdMS_TO_TICKS(100));
  set_mode(M_SLAVE);
  xTaskCreate(bus_task, "bus", 4096, NULL, 10, NULL);
  printf("\ni2sslave C5 ready, reset reason %d\n", esp_reset_reason());

  char line[80];
  for (;;) {
    console_line(line, sizeof(line));
    char cmd[16] = "";
    int a = 0;
    int n = sscanf(line, "%15s %d", cmd, &a);
    if (n < 1) {
      continue;
    }
    if (!strcmp(cmd, "stat")) {
      cmd_stat();
    } else if (!strcmp(cmd, "events")) {
      static check_t e;
      portENTER_CRITICAL(&s_mux);
      e = s_ck;
      portEXIT_CRITICAL(&s_mux);
      check_print_events(&e);
    } else if (!strcmp(cmd, "clear")) {
      stat_clear();
      radio_clear();
    } else if (!strcmp(cmd, "radio") && n == 2 &&
               (a == 0 || a == 1 || (a >= 149 && a <= 165))) {
      if (a) {
        radio_start(a == 1 ? 165 : a);
      } else {
        radio_stop();
      }
    } else if (!strcmp(cmd, "pins")) {
      cmd_pins();
    } else if (!strcmp(cmd, "slave") || !strcmp(cmd, "rx")) {
      s_slave_mode = cmd[0] == 's' ? M_SLAVE : M_RX_ONLY;
      set_mode(s_slave_mode);
    } else if (!strcmp(cmd, "delay") && n == 2 && a >= DELAY_MIN &&
               a <= DELAY_MAX) {
      s_delay = a;
      set_mode(s_slave_mode);
    } else if (!strcmp(cmd, "div") && n == 2 && a >= 8 && a <= 24) {
      s_bclk_div = a;
      set_mode(s_slave_mode);
    } else if (!strcmp(cmd, "rate") && n == 2 &&
               (a == 48000 || a == 44100 || a == 32000)) {
      s_rate = a;
    } else {
      printf("stat | events | clear | pins | radio 0|1 | slave | rx | delay "
             "%d..%d | div "
             "8..24 | "
             "rate 48000|44100|32000 (as master)\n",
             DELAY_MIN, DELAY_MAX);
    }
  }
}

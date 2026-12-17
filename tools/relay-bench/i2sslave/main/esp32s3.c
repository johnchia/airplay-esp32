// Relay-EH bench test, Part 3: the S3. I2S port 0 stands in for the CS8416
// (clock master, sends the pattern) and port 1 for the amp (slave, checks what
// the C5 sends). Wiring and commands: ../README.md.
#include "check.h"
#include "driver/gpio.h"
#include "driver/i2s_std.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <inttypes.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define P0_WS   GPIO_NUM_14
#define P0_BCLK GPIO_NUM_13
#define P0_DOUT GPIO_NUM_12
#define P1_WS   GPIO_NUM_9
#define P1_BCLK GPIO_NUM_10
#define P1_DIN  GPIO_NUM_11
#define C5_RST  GPIO_NUM_8
#define REQ     GPIO_NUM_17 // high: the C5 is to be clock master
#define ACK     GPIO_NUM_18 // high: the C5 is clock master

static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;

// Port 0
static i2s_chan_handle_t s_tx;
static bool s_running; // its clocks are going
static uint32_t s_rate = 48000;
static uint32_t s_fill = SRC_S3; // next left to queue
static uint32_t s_sent;          // next left to leave
static int64_t s_sent_us;        // when s_sent was set, 0: not yet
static uint32_t s_tx_missed;     // refills too late: a slip of our own making

// Port 1
static i2s_chan_handle_t s_rx;
static check_t s_ck;
static uint32_t s_rx_rearms;
static int32_t s_delay, s_delay_min = INT32_MAX, s_delay_max = INT32_MIN;
static int64_t s_rx_us;
static int64_t s_clear_us;

static bool IRAM_ATTR on_sent(i2s_chan_handle_t h, i2s_event_data_t *e,
                              void *arg) {
  uint32_t *buf = e->dma_buf;
  portENTER_CRITICAL_ISR(&s_mux);
  if (buf[0] != s_sent) {
    s_tx_missed++;
  }
  s_sent = (buf[0] & ~PAT_MASK) | ((buf[0] + FRAMES) & PAT_MASK);
  s_sent_us = esp_timer_get_time();
  portEXIT_CRITICAL_ISR(&s_mux);
  s_fill = pat_fill(buf, FRAMES, s_fill);
  return false;
}

static bool IRAM_ATTR on_recv(i2s_chan_handle_t h, i2s_event_data_t *e,
                              void *arg) {
  int64_t now = esp_timer_get_time();
  portENTER_CRITICAL_ISR(&s_mux);
  check_run(&s_ck, e->dma_buf, FRAMES, now);
  s_rx_us = now;
  if (s_ck.state == CK_LOCKED && s_ck.src == SRC_S3 && s_ck.run > FRAMES &&
      s_running && s_sent_us) {
    // Where port 0 is now, less what has just come back
    int32_t at = (int32_t)((s_sent - s_ck.expect) << 4) >> 4;
    s_delay = at + (int32_t)((now - s_sent_us) * s_rate / 1000000);
    if (s_delay < s_delay_min) {
      s_delay_min = s_delay;
    }
    if (s_delay > s_delay_max) {
      s_delay_max = s_delay;
    }
  }
  portEXIT_CRITICAL_ISR(&s_mux);
  return false;
}

static void stat_clear(void) {
  portENTER_CRITICAL(&s_mux);
  ck_state_t st = s_ck.state;
  uint32_t src = s_ck.src, expect = s_ck.expect;
  memset(&s_ck, 0, sizeof(s_ck));
  s_ck.state = st;
  s_ck.src = src;
  s_ck.expect = expect;
  s_tx_missed = s_rx_rearms = 0;
  s_delay_min = INT32_MAX;
  s_delay_max = INT32_MIN;
  s_clear_us = esp_timer_get_time();
  portEXIT_CRITICAL(&s_mux);
}

static i2s_std_config_t std_config(uint32_t rate, gpio_num_t bclk,
                                   gpio_num_t ws, gpio_num_t dout,
                                   gpio_num_t din) {
  return (i2s_std_config_t){
      .clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(rate),
      .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_32BIT,
                                                      I2S_SLOT_MODE_STEREO),
      .gpio_cfg = {.mclk = I2S_GPIO_UNUSED,
                   .bclk = bclk,
                   .ws = ws,
                   .dout = dout,
                   .din = din},
  };
}

static void port1_start(void) {
  i2s_chan_config_t cc = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_1, I2S_ROLE_SLAVE);
  cc.dma_desc_num = BUFS;
  cc.dma_frame_num = FRAMES;
  ESP_ERROR_CHECK(i2s_new_channel(&cc, NULL, &s_rx));
  i2s_std_config_t sc =
      std_config(48000, P1_BCLK, P1_WS, I2S_GPIO_UNUSED, P1_DIN);
  ESP_ERROR_CHECK(i2s_channel_init_std_mode(s_rx, &sc));
  i2s_event_callbacks_t cb = {.on_recv = on_recv};
  ESP_ERROR_CHECK(i2s_channel_register_event_callback(s_rx, &cb, NULL));
  ESP_ERROR_CHECK(i2s_channel_enable(s_rx));
}

// Clocks stop dead; the pins stay driven.
static void port0_stop(void) {
  portENTER_CRITICAL(&s_mux);
  s_running = false;
  s_sent_us = 0;
  portEXIT_CRITICAL(&s_mux);
  if (s_tx) {
    ESP_ERROR_CHECK(i2s_channel_disable(s_tx));
    ESP_ERROR_CHECK(i2s_del_channel(s_tx));
    s_tx = NULL;
  }
}

static void port0_release(void) {
  port0_stop();
  gpio_config_t io = {.pin_bit_mask =
                          BIT64(P0_WS) | BIT64(P0_BCLK) | BIT64(P0_DOUT),
                      .mode = GPIO_MODE_INPUT};
  ESP_ERROR_CHECK(gpio_config(&io));
}

static void port0_drive(uint32_t rate) {
  static uint32_t buf[FRAMES * 2];
  port0_stop();
  s_rate = rate;
  i2s_chan_config_t cc = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_0, I2S_ROLE_MASTER);
  cc.dma_desc_num = BUFS;
  cc.dma_frame_num = FRAMES;
  ESP_ERROR_CHECK(i2s_new_channel(&cc, &s_tx, NULL));
  i2s_std_config_t sc =
      std_config(rate, P0_BCLK, P0_WS, P0_DOUT, I2S_GPIO_UNUSED);
  ESP_ERROR_CHECK(i2s_channel_init_std_mode(s_tx, &sc));
  i2s_event_callbacks_t cb = {.on_sent = on_sent};
  ESP_ERROR_CHECK(i2s_channel_register_event_callback(s_tx, &cb, NULL));
  // A jump of 100,000 marks the restart in the checkers' event lists
  s_fill = SRC_S3 | ((s_fill + 100000) & PAT_MASK);
  s_sent = s_fill;
  for (int i = 0; i < BUFS; i++) {
    size_t n;
    s_fill = pat_fill(buf, FRAMES, s_fill);
    ESP_ERROR_CHECK(i2s_channel_preload_data(s_tx, buf, sizeof(buf), &n));
  }
  s_running = true;
  ESP_ERROR_CHECK(i2s_channel_enable(s_tx));
}

// Restarts port 1 if clocks run but the stream stays garbled, and counts it: a
// receiver that does not find the frame again by itself is a result.
static void rearm_task(void *arg) {
  int bad = 0;
  for (;;) {
    vTaskDelay(pdMS_TO_TICKS(50));
    portENTER_CRITICAL(&s_mux);
    bool garbled =
        s_ck.state == CK_GARBAGE && esp_timer_get_time() - s_rx_us < 50000;
    portEXIT_CRITICAL(&s_mux);
    bad = garbled ? bad + 1 : 0;
    if (bad >= 20) {
      bad = 0;
      s_rx_rearms++;
      i2s_channel_disable(s_rx);
      i2s_channel_enable(s_rx);
    }
  }
}

// Port 1 has the stream from src without a fault for 0.3 s. Returns how long
// that took to begin, in ms, or -1.
static int wait_lock(uint32_t src, int timeout_ms) {
  // The C5 as master runs at 44.1 kHz unless told otherwise
  uint32_t rate = src == SRC_S3 ? s_rate : 44100;
  int64_t t0 = esp_timer_get_time();
  while (esp_timer_get_time() - t0 < (int64_t)timeout_ms * 1000) {
    vTaskDelay(pdMS_TO_TICKS(5));
    portENTER_CRITICAL(&s_mux);
    bool ok = s_ck.state == CK_LOCKED && s_ck.src == src &&
              s_ck.run > rate * 3 / 10 &&
              esp_timer_get_time() - s_rx_us < 50000;
    portEXIT_CRITICAL(&s_mux);
    if (ok) {
      // Below 0 when the first buffer had mostly arrived before the call; -1 is
      // the answer for no stream at all
      int ms = (int)((esp_timer_get_time() - t0) / 1000) - 300;
      return ms > 0 ? ms : 0;
    }
  }
  return -1;
}

static bool wait_ack(int level, int timeout_ms) {
  for (int i = 0; i < timeout_ms; i++) {
    if (gpio_get_level(ACK) == level) {
      return true;
    }
    vTaskDelay(pdMS_TO_TICKS(1));
  }
  return false;
}

// A fresh look at the stream, so that wait_lock() cannot pass on the old one
static void forget_run(void) {
  portENTER_CRITICAL(&s_mux);
  s_ck.run = 0;
  portEXIT_CRITICAL(&s_mux);
}

static void cmd_hand(int n) {
  int pass = 0;
  uint32_t rearms = s_rx_rearms;
  if (!s_running) {
    port0_drive(48000);
  }
  for (int i = 1; i <= n; i++) {
    port0_release();
    vTaskDelay(pdMS_TO_TICKS(2));
    gpio_set_level(REQ, 1);
    bool a1 = wait_ack(1, 1000);
    forget_run();
    int t1 = wait_lock(SRC_C5, 3000);
    gpio_set_level(REQ, 0);
    bool a0 = wait_ack(0, 1000);
    int t2 = -1;
    if (a0) { // never drive against a C5 that has not let go
      port0_drive(48000);
      forget_run();
      t2 = wait_lock(SRC_S3, 3000);
    }
    bool ok = a1 && a0 && t1 >= 0 && t2 >= 0;
    pass += ok;
    printf("hand %d: %s, to C5 %d ms, back %d ms%s\n", i, ok ? "ok" : "FAIL",
           t1, t2, a1 && a0 ? "" : ", no answer from the C5");
    if (!a0) {
      break;
    }
  }
  printf("hand: %d of %d, port 1 rearmed %" PRIu32 " times\n", pass, n,
         s_rx_rearms - rearms);
}

static void cmd_fight(int seconds) {
  if (!s_running) {
    port0_drive(48000);
  }
  gpio_set_level(REQ, 1);
  printf("both driving for %d s\n", seconds);
  if (!wait_ack(1, 1000)) {
    printf("no answer from the C5\n");
  }
  vTaskDelay(pdMS_TO_TICKS(seconds * 1000));
  gpio_set_level(REQ, 0);
  bool a0 = wait_ack(0, 1000);
  forget_run();
  printf("fight: C5 %s, port 0's stream back after %d ms\n",
         a0 ? "let go" : "DID NOT LET GO", wait_lock(SRC_S3, 5000));
}

static void cmd_lost(int n, int off_ms, uint32_t rate) {
  int pass = 0;
  for (int i = 1; i <= n; i++) {
    uint32_t r = rate && i % 2 ? rate : 48000;
    port0_stop();
    if (off_ms) {
      vTaskDelay(pdMS_TO_TICKS(off_ms));
    }
    port0_drive(r);
    forget_run();
    int t = wait_lock(SRC_S3, 5000);
    pass += t >= 0;
    printf("lost %d: %" PRIu32 " Hz, back after %d ms, delay %" PRId32 "\n", i,
           r, t, s_delay);
  }
  printf("lost: %d of %d\n", pass, n);
}

static void cmd_rst(int n, int hold_ms) {
  int pass = 0;
  for (int i = 1; i <= n; i++) {
    gpio_set_level(C5_RST, 0);
    vTaskDelay(pdMS_TO_TICKS(hold_ms));
    gpio_set_level(C5_RST, 1);
    int64_t t0 = esp_timer_get_time();
    // The program raises the line for 100 ms when it starts
    bool ok = wait_ack(1, 4000);
    int ms = (int)((esp_timer_get_time() - t0) / 1000);
    vTaskDelay(pdMS_TO_TICKS(20));
    ok = ok && gpio_get_level(ACK) && wait_ack(0, 500);
    pass += ok;
    printf("rst %d: %s, %d ms\n", i, ok ? "running" : "FAIL", ms);
    vTaskDelay(pdMS_TO_TICKS(300));
  }
  printf("rst: %d of %d\n", pass, n);
}

static void cmd_stat(void) {
  static check_t c;
  portENTER_CRITICAL(&s_mux);
  c = s_ck;
  int32_t d = s_delay, dmin = s_delay_min, dmax = s_delay_max;
  uint32_t missed = s_tx_missed, rearms = s_rx_rearms;
  int64_t quiet = esp_timer_get_time() - s_rx_us;
  portEXIT_CRITICAL(&s_mux);
  printf("s3: t=%.1f port0=%s rate=%" PRIu32 " late_refills=%" PRIu32
         " port1_clocks=%s rearms=%" PRIu32,
         (double)(esp_timer_get_time() - s_clear_us) / 1e6,
         s_running ? "drives" : "off", s_rate, missed,
         quiet < 50000 ? "yes" : "no", rearms);
  if (dmin <= dmax) {
    printf(" delay=%" PRId32 " (%" PRId32 "..%" PRId32 ")", d, dmin, dmax);
  }
  printf("\n");
  check_print(&c);
}

void app_main(void) {
  console_init();
  gpio_config_t rst = {.pin_bit_mask = BIT64(C5_RST),
                       .mode = GPIO_MODE_OUTPUT_OD};
  gpio_set_level(C5_RST, 1);
  ESP_ERROR_CHECK(gpio_config(&rst));
  gpio_config_t req = {.pin_bit_mask = BIT64(REQ), .mode = GPIO_MODE_OUTPUT};
  gpio_set_level(REQ, 0);
  ESP_ERROR_CHECK(gpio_config(&req));
  gpio_config_t ack = {.pin_bit_mask = BIT64(ACK),
                       .mode = GPIO_MODE_INPUT,
                       .pull_down_en = GPIO_PULLDOWN_ENABLE};
  ESP_ERROR_CHECK(gpio_config(&ack));
  port0_release();
  port1_start();
  xTaskCreate(rearm_task, "rearm", 3072, NULL, 5, NULL);
  printf("\ni2sslave S3 ready, port 0 off\n");

  char line[80];
  for (;;) {
    console_line(line, sizeof(line));
    char cmd[16] = "";
    int a = 0, b = 0, c = 0;
    int n = sscanf(line, "%15s %d %d %d", cmd, &a, &b, &c);
    if (n < 1) {
      continue;
    }
    if (!strcmp(cmd, "drive")) {
      if (n < 2) {
        a = 48000;
      }
      if (a != 48000 && a != 44100 && a != 32000) {
        printf("rate: 48000, 44100 or 32000\n");
      } else if (gpio_get_level(ACK)) {
        printf("the C5 is clock master\n");
      } else {
        port0_drive(a);
      }
    } else if (!strcmp(cmd, "release")) {
      port0_release();
    } else if (!strcmp(cmd, "stop")) {
      port0_stop();
    } else if (!strcmp(cmd, "stat")) {
      cmd_stat();
    } else if (!strcmp(cmd, "events")) {
      static check_t e;
      portENTER_CRITICAL(&s_mux);
      e = s_ck;
      portEXIT_CRITICAL(&s_mux);
      check_print_events(&e);
    } else if (!strcmp(cmd, "clear")) {
      stat_clear();
    } else if (!strcmp(cmd, "hand")) {
      cmd_hand(n > 1 ? a : 1);
    } else if (!strcmp(cmd, "fight")) {
      cmd_fight(n > 1 && a > 0 && a <= 10 ? a : 3);
    } else if (!strcmp(cmd, "lost")) {
      cmd_lost(n > 1 ? a : 1, n > 2 ? b : 500, c);
    } else if (!strcmp(cmd, "req")) {
      gpio_set_level(REQ, a);
      printf("request %d, answer %d\n", a, gpio_get_level(ACK));
    } else if (!strcmp(cmd, "rst")) {
      cmd_rst(n > 1 ? a : 1, n > 2 ? b : 20);
    } else {
      printf("drive [rate] | release | stop | stat | events | clear | hand N | "
             "fight S | lost N [off_ms] [rate] | rst N [hold_ms] | req 0|1\n");
    }
  }
}

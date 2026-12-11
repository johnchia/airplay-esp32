// Relay-EH bench test, main side (Part 1): resets the C5 and reflashes it over
// the link, wired as the board has it. Console on the S3's USB port.
//   reset                 pulse the C5's EN, then show the link for 3 s
//   dl                    hold GPIO28 low, pulse EN, show the ROM's output
//   mon S                 show the link for S seconds
//   slots                 list the images held in flash
//   flash A|B [rom|stub] [baud] [z] [halt=P] [base]  (base: also the
//                         C5's bootloader and partition table)
//   cycle N [rom|stub] [baud] [z]   alternate A and B N times
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "driver/gpio.h"
#include "driver/uart.h"
#include "driver/usb_serial_jtag.h"
#include "driver/usb_serial_jtag_vfs.h"
#include "esp32_port.h"
#include "esp_loader.h"
#include "esp_partition.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define LINK_UART UART_NUM_1
#define PIN_TX    40
#define PIN_RX    41
#define PIN_EN    2
#define PIN_BOOT  48
#define APP_ADDR  0x10000

typedef struct {
  char magic[4];
  uint32_t raw_len;
  uint32_t z_len;
  uint8_t md5[16];
  char ver[32];
  uint8_t pad[4];
} slot_hdr_t; // 64 bytes, raw image at 64, compressed at 64 + align4(raw)

static bool s_link_open;

extern const uint8_t boot_start[] asm("_binary_c5_boot_bin_start");
extern const uint8_t boot_end[] asm("_binary_c5_boot_bin_end");
extern const uint8_t pt_start[] asm("_binary_c5_pt_bin_start");
extern const uint8_t pt_end[] asm("_binary_c5_pt_bin_end");

// Writes a small region from memory (the C5's bootloader or partition table).
static esp_loader_error_t write_mem(esp_loader_t *l, uint32_t addr,
                                    const uint8_t *d, uint32_t len,
                                    uint32_t block) {
  static uint8_t buf[0x4000];
  uint32_t padded = (len + 3) & ~3u;
  esp_loader_flash_cfg_t fc = {
      .offset = addr, .image_size = padded, .block_size = block};
  esp_loader_error_t e = esp_loader_flash_start(l, &fc);
  for (uint32_t done = 0; e == ESP_LOADER_SUCCESS && done < padded;) {
    uint32_t n = padded - done < block ? padded - done : block;
    memset(buf, 0xff, n);
    memcpy(buf, d + done, done + n <= len ? n : len - done);
    e = esp_loader_flash_write(l, &fc, buf, n);
    done += n;
  }
  if (e == ESP_LOADER_SUCCESS) {
    e = esp_loader_flash_finish(l, &fc);
  }
  printf("  0x%05lx: %lu bytes %s\n", (unsigned long)addr, (unsigned long)len,
         e == ESP_LOADER_SUCCESS ? "written and MD5 verified" : "FAILED");
  return e;
}

static void pins_release(void) {
  gpio_reset_pin(PIN_EN); // input with pull-up
  gpio_reset_pin(PIN_BOOT);
}

static void link_open(void) {
  if (s_link_open) {
    return;
  }
  uart_config_t c = {.baud_rate = 115200,
                     .data_bits = UART_DATA_8_BITS,
                     .parity = UART_PARITY_DISABLE,
                     .stop_bits = UART_STOP_BITS_1,
                     .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
                     .source_clk = UART_SCLK_DEFAULT};
  uart_driver_install(LINK_UART, 4096, 0, 0, NULL, 0);
  uart_param_config(LINK_UART, &c);
  uart_set_pin(LINK_UART, PIN_TX, PIN_RX, UART_PIN_NO_CHANGE,
               UART_PIN_NO_CHANGE);
  s_link_open = true;
}

static void link_close(void) {
  if (s_link_open) {
    uart_driver_delete(LINK_UART);
    s_link_open = false;
  }
}

static void pulse_en(int ms) {
  gpio_set_level(PIN_EN, 0);
  gpio_set_direction(PIN_EN, GPIO_MODE_OUTPUT);
  vTaskDelay(pdMS_TO_TICKS(ms));
  gpio_reset_pin(PIN_EN);
}

// Shows the link for ms. Non-printing bytes are shown as \xNN. If want is
// given, stops at the first line containing it and copies that line out.
static bool monitor(int ms, const char *want, char *got, size_t gotlen) {
  link_open();
  char line[160];
  size_t n = 0;
  int64_t end = esp_timer_get_time() + (int64_t)ms * 1000;
  while (esp_timer_get_time() < end) {
    uint8_t b[64];
    int r = uart_read_bytes(LINK_UART, b, sizeof(b), pdMS_TO_TICKS(20));
    for (int i = 0; i < r; i++) {
      char c = (char)b[i];
      if (c == '\n' || n == sizeof(line) - 1) {
        line[n] = 0;
        printf("  link| %s\n", line);
        if (want != NULL && strstr(line, want) != NULL) {
          if (got != NULL) {
            snprintf(got, gotlen, "%s", line);
          }
          return true;
        }
        n = 0;
      } else if (c == '\r') {
      } else if (c >= 32 && c < 127) {
        line[n++] = c;
      } else if (n + 4 < sizeof(line) - 1) {
        n += snprintf(line + n, sizeof(line) - n, "\\x%02x", b[i]);
      }
    }
  }
  if (n) {
    line[n] = 0;
    printf("  link| %s\n", line);
  }
  return false;
}

static const esp_partition_t *slot_part(char s) {
  return esp_partition_find_first(ESP_PARTITION_TYPE_DATA,
                                  s == 'A' ? 0x40 : 0x41, NULL);
}

static bool slot_hdr(char s, slot_hdr_t *h) {
  const esp_partition_t *p = slot_part(s);
  if (p == NULL || esp_partition_read(p, 0, h, sizeof(*h)) != ESP_OK ||
      memcmp(h->magic, "C5IM", 4) != 0) {
    return false;
  }
  h->ver[31] = 0;
  return true;
}

typedef struct {
  bool ok;
  int64_t connect_ms, erase_ms, write_ms, verify_ms, boot_ms, total_ms;
} result_t;

static result_t flash_slot(char s, bool stub, uint32_t baud, bool z,
                           int halt_pct, bool base) {
  result_t res = {0};
  slot_hdr_t h;
  if (!slot_hdr(s, &h)) {
    printf("slot %c is empty\n", s);
    return res;
  }
  const esp_partition_t *part = slot_part(s);
  printf("flash %c: version %s, %lu bytes (%lu compressed), %s, %lu baud%s\n",
         s, h.ver, (unsigned long)h.raw_len, (unsigned long)h.z_len,
         stub ? "stub" : "ROM", (unsigned long)baud, z ? ", deflate" : "");
  link_close();
  esp_loader_t loader;
  esp32_port_t port = {.port.ops = &esp32_uart_ops,
                       .baud_rate = 115200,
                       .uart_port = LINK_UART,
                       .uart_rx_pin = PIN_RX,
                       .uart_tx_pin = PIN_TX,
                       .reset_pin = PIN_EN,
                       .boot_pin = PIN_BOOT,
                       .rx_buffer_size = 4096,
                       .tx_buffer_size = 4096};
  int64_t t0 = esp_timer_get_time();
  int64_t t;
  if (esp_loader_init_serial(&loader, &port.port) != ESP_LOADER_SUCCESS) {
    printf("  port init failed\n");
    pins_release();
    return res;
  }
  esp_loader_connect_args_t ca = ESP_LOADER_CONNECT_DEFAULT();
  esp_loader_error_t e = stub ? esp_loader_connect_with_stub(&loader, &ca)
                              : esp_loader_connect(&loader, &ca);
  if (e != ESP_LOADER_SUCCESS) {
    printf("  connect failed: %d\n", e);
    goto out;
  }
  if (baud != 115200) {
    e = esp_loader_change_transmission_rate(&loader, baud);
    if (e != ESP_LOADER_SUCCESS) {
      printf("  baud change failed: %d\n", e);
      goto out;
    }
  }
  t = esp_timer_get_time();
  res.connect_ms = (t - t0) / 1000;
  printf("  connected: target %d, %lld ms\n", esp_loader_get_target(&loader),
         res.connect_ms);

  uint32_t block = stub ? 0x4000 : 0x400;
  if (base) {
    if (write_mem(&loader, 0x2000, boot_start, boot_end - boot_start, block) !=
            ESP_LOADER_SUCCESS ||
        write_mem(&loader, 0x8000, pt_start, pt_end - pt_start, block) !=
            ESP_LOADER_SUCCESS) {
      goto out;
    }
  }
  uint32_t total = z ? h.z_len : h.raw_len;
  uint32_t src = 64 + (z ? ((h.raw_len + 3) & ~3u) : 0);
  uint8_t *buf = malloc(block);
  esp_loader_flash_cfg_t fc = {
      .offset = APP_ADDR, .image_size = h.raw_len, .block_size = block};
  esp_loader_flash_deflate_cfg_t dc = {.offset = APP_ADDR,
                                       .image_size = h.raw_len,
                                       .compressed_size = h.z_len,
                                       .block_size = block};
  int64_t ts = esp_timer_get_time();
  e = z ? esp_loader_flash_deflate_start(&loader, &dc)
        : esp_loader_flash_start(&loader, &fc);
  if (e != ESP_LOADER_SUCCESS) {
    printf("  flash start failed: %d\n", e);
    free(buf);
    goto out;
  }
  res.erase_ms = (esp_timer_get_time() - ts) / 1000;
  ts = esp_timer_get_time();
  int next_pct = 25;
  for (uint32_t done = 0; done < total;) {
    uint32_t n = total - done < block ? total - done : block;
    esp_partition_read(part, src + done, buf, n);
    e = z ? esp_loader_flash_deflate_write(&loader, &dc, buf, n)
          : esp_loader_flash_write(&loader, &fc, buf, n);
    if (e != ESP_LOADER_SUCCESS) {
      printf("  write failed at %lu: %d\n", (unsigned long)done, e);
      free(buf);
      goto out;
    }
    done += n;
    int pct = (int)(100ULL * done / total);
    if (halt_pct > 0 && pct >= halt_pct) {
      printf("  HALT: restarting the S3 at %d %% of the write\n", pct);
      fflush(stdout);
      vTaskDelay(pdMS_TO_TICKS(50));
      esp_restart();
    }
    if (pct >= next_pct) {
      printf("  %d %%\n", pct);
      next_pct += 25;
    }
  }
  free(buf);
  res.write_ms = (esp_timer_get_time() - ts) / 1000;
  ts = esp_timer_get_time();
  e = z ? esp_loader_flash_deflate_finish(&loader, &dc)
        : esp_loader_flash_finish(&loader, &fc);
  if (e == ESP_LOADER_SUCCESS && z) {
    uint8_t hex[33]; // the library compares against the MD5 as hex text
    for (int i = 0; i < 16; i++) {
      snprintf((char *)hex + 2 * i, 3, "%02x", h.md5[i]);
    }
    e = esp_loader_flash_verify_known_md5(&loader, APP_ADDR, h.raw_len, hex);
  }
  res.verify_ms = (esp_timer_get_time() - ts) / 1000;
  if (e != ESP_LOADER_SUCCESS) {
    printf("  finish/verify failed: %d\n", e);
    goto out;
  }
  printf("  written and MD5 verified\n");
  res.ok = true;
out:
  esp_loader_reset_target(&loader); // boot pin is high: boots from flash
  esp_loader_deinit(&loader);
  pins_release();
  if (!res.ok) {
    return res;
  }
  ts = esp_timer_get_time();
  char want[48], got[160];
  snprintf(want, sizeof(want), "VER=%s ", h.ver);
  res.ok = monitor(8000, "RELAY-C5 VER=", got, sizeof(got)) &&
           strstr(got, want) != NULL;
  res.boot_ms = (esp_timer_get_time() - ts) / 1000;
  res.total_ms = (esp_timer_get_time() - t0) / 1000;
  printf("RESULT %c %s: connect %lld ms, erase %lld ms, write %lld ms, "
         "verify %lld ms, boot %lld ms, total %lld ms\n",
         s, res.ok ? "PASS" : "FAIL (wrong or no version)", res.connect_ms,
         res.erase_ms, res.write_ms, res.verify_ms, res.boot_ms, res.total_ms);
  return res;
}

// A multi-region image (mkslot2.py): every region compressed, written by the
// stub, each checked by MD5. The C5's own firmware does not report on the
// link at 115200, so the check after boot is only the ROM's banner.
typedef struct {
  uint32_t addr, raw_len, z_len, off;
  uint8_t md5[16];
} region_t;

static void flash_multi(char s, uint32_t baud) {
  const esp_partition_t *part = slot_part(s);
  uint8_t head[32];
  if (part == NULL || esp_partition_read(part, 0, head, 32) != ESP_OK ||
      memcmp(head, "C5MR", 4) != 0) {
    printf("slot %c holds no multi-region image\n", s);
    return;
  }
  uint32_t n;
  memcpy(&n, head + 4, 4);
  head[31] = 0;
  printf("flashm %c: %s, %lu regions, stub, %lu baud\n", s, (char *)head + 8,
         (unsigned long)n, (unsigned long)baud);
  link_close();
  esp_loader_t loader;
  esp32_port_t port = {.port.ops = &esp32_uart_ops,
                       .baud_rate = 115200,
                       .uart_port = LINK_UART,
                       .uart_rx_pin = PIN_RX,
                       .uart_tx_pin = PIN_TX,
                       .reset_pin = PIN_EN,
                       .boot_pin = PIN_BOOT,
                       .rx_buffer_size = 4096,
                       .tx_buffer_size = 4096};
  int64_t t0 = esp_timer_get_time();
  bool ok = false;
  uint8_t *buf = malloc(0x4000);
  if (esp_loader_init_serial(&loader, &port.port) != ESP_LOADER_SUCCESS) {
    printf("  port init failed\n");
    pins_release();
    free(buf);
    return;
  }
  esp_loader_connect_args_t ca = ESP_LOADER_CONNECT_DEFAULT();
  esp_loader_error_t e = esp_loader_connect_with_stub(&loader, &ca);
  if (e == ESP_LOADER_SUCCESS && baud != 115200) {
    e = esp_loader_change_transmission_rate(&loader, baud);
  }
  if (e != ESP_LOADER_SUCCESS) {
    printf("  connect failed: %d\n", e);
    goto out;
  }
  for (uint32_t i = 0; i < n; i++) {
    region_t r;
    esp_partition_read(part, 32 + 32 * i, &r, sizeof(r));
    esp_loader_flash_deflate_cfg_t dc = {.offset = r.addr,
                                         .image_size = r.raw_len,
                                         .compressed_size = r.z_len,
                                         .block_size = 0x4000};
    int64_t ts = esp_timer_get_time();
    e = esp_loader_flash_deflate_start(&loader, &dc);
    for (uint32_t done = 0; e == ESP_LOADER_SUCCESS && done < r.z_len;) {
      uint32_t k = r.z_len - done < 0x4000 ? r.z_len - done : 0x4000;
      esp_partition_read(part, r.off + done, buf, k);
      e = esp_loader_flash_deflate_write(&loader, &dc, buf, k);
      done += k;
    }
    if (e == ESP_LOADER_SUCCESS) {
      e = esp_loader_flash_deflate_finish(&loader, &dc);
    }
    if (e == ESP_LOADER_SUCCESS) {
      uint8_t hex[33];
      for (int j = 0; j < 16; j++) {
        snprintf((char *)hex + 2 * j, 3, "%02x", r.md5[j]);
      }
      e = esp_loader_flash_verify_known_md5(&loader, r.addr, r.raw_len, hex);
    }
    printf("  0x%06lx: %lu bytes (%lu compressed) %s, %lld ms\n",
           (unsigned long)r.addr, (unsigned long)r.raw_len,
           (unsigned long)r.z_len,
           e == ESP_LOADER_SUCCESS ? "written and MD5 verified" : "FAILED",
           (esp_timer_get_time() - ts) / 1000);
    if (e != ESP_LOADER_SUCCESS) {
      goto out;
    }
  }
  ok = true;
out:
  free(buf);
  esp_loader_reset_target(&loader);
  esp_loader_deinit(&loader);
  pins_release();
  printf("RESULT flashm %c %s, total %lld ms\n", s, ok ? "PASS" : "FAIL",
         (esp_timer_get_time() - t0) / 1000);
  if (ok) {
    monitor(1500, NULL, NULL, 0);
  }
}

static void cmd_dl(void) {
  link_open();
  uart_flush_input(LINK_UART);
  gpio_set_level(PIN_BOOT, 0);
  gpio_set_direction(PIN_BOOT, GPIO_MODE_OUTPUT);
  pulse_en(100);
  vTaskDelay(pdMS_TO_TICKS(50));
  gpio_reset_pin(PIN_BOOT);
  bool ok = monitor(1500, "waiting for download", NULL, 0);
  printf("RESULT dl %s\n", ok ? "PASS: ROM is waiting for download"
                              : "FAIL: no 'waiting for download'");
  printf("  resetting the C5 back into its app\n");
  pulse_en(100);
  monitor(3000, "RELAY-C5 VER=", NULL, 0);
}

static bool s_base;

static void parse_opts(char *rest, bool *stub, uint32_t *baud, bool *z,
                       int *halt) {
  s_base = false;
  for (char *tok = strtok(rest, " "); tok; tok = strtok(NULL, " ")) {
    if (!strcmp(tok, "stub")) {
      *stub = true;
    } else if (!strcmp(tok, "rom")) {
      *stub = false;
    } else if (!strcmp(tok, "base")) {
      s_base = true;
    } else if (!strcmp(tok, "z")) {
      *z = true;
    } else if (!strncmp(tok, "halt=", 5)) {
      *halt = atoi(tok + 5);
    } else if (atoi(tok) > 0) {
      *baud = (uint32_t)atoi(tok);
    }
  }
}

void app_main(void) {
  usb_serial_jtag_driver_config_t uc = USB_SERIAL_JTAG_DRIVER_CONFIG_DEFAULT();
  usb_serial_jtag_driver_install(&uc);
  usb_serial_jtag_vfs_use_driver();
  setvbuf(stdin, NULL, _IONBF, 0);
  pins_release();
  printf("\nrelay s3flash ready (reset reason %d)\n", esp_reset_reason());
  char cmd[96];
  for (;;) {
    printf("> ");
    fflush(stdout);
    if (fgets(cmd, sizeof(cmd), stdin) == NULL) {
      vTaskDelay(pdMS_TO_TICKS(50));
      continue;
    }
    cmd[strcspn(cmd, "\r\n")] = 0;
    char *sp = strchr(cmd, ' ');
    char *rest = sp ? sp + 1 : cmd + strlen(cmd);
    if (sp) {
      *sp = 0;
    }
    bool stub = false, z = false;
    uint32_t baud = 115200;
    int halt = 0;
    if (!strcmp(cmd, "reset")) {
      link_open();
      pulse_en(100);
      monitor(3000, NULL, NULL, 0);
    } else if (!strcmp(cmd, "dl")) {
      cmd_dl();
    } else if (!strcmp(cmd, "mon")) {
      monitor(1000 * (atoi(rest) > 0 ? atoi(rest) : 3), NULL, NULL, 0);
    } else if (!strcmp(cmd, "slots")) {
      for (char s = 'A'; s <= 'B'; s++) {
        slot_hdr_t h;
        if (slot_hdr(s, &h)) {
          printf("slot %c: version %s, %lu bytes, %lu compressed\n", s, h.ver,
                 (unsigned long)h.raw_len, (unsigned long)h.z_len);
        } else {
          printf("slot %c: empty\n", s);
        }
      }
    } else if (!strcmp(cmd, "flash")) {
      char s = rest[0] == 'b' || rest[0] == 'B' ? 'B' : 'A';
      char *o = strchr(rest, ' ');
      parse_opts(o ? o + 1 : rest + strlen(rest), &stub, &baud, &z, &halt);
      flash_slot(s, stub, baud, z, halt, s_base);
    } else if (!strcmp(cmd, "flashm")) {
      char sl = rest[0] == 'b' || rest[0] == 'B' ? 'B' : 'A';
      char *o = strchr(rest, ' ');
      parse_opts(o ? o + 1 : rest + strlen(rest), &stub, &baud, &z, &halt);
      flash_multi(sl, baud);
    } else if (!strcmp(cmd, "cycle")) {
      int n = atoi(rest);
      char *o = strchr(rest, ' ');
      parse_opts(o ? o + 1 : rest + strlen(rest), &stub, &baud, &z, &halt);
      int pass = 0;
      int64_t mn = INT64_MAX, mx = 0;
      for (int i = 0; i < n; i++) {
        result_t r = flash_slot(i % 2 ? 'A' : 'B', stub, baud, z, 0, false);
        if (r.ok) {
          pass++;
          mn = r.total_ms < mn ? r.total_ms : mn;
          mx = r.total_ms > mx ? r.total_ms : mx;
        }
      }
      printf("CYCLE %d of %d passed, total time %lld to %lld ms\n", pass, n,
             pass ? mn : 0, mx);
    } else if (cmd[0]) {
      printf("commands: reset, dl, mon S, slots, flash A|B [rom|stub] [baud] "
             "[z] [halt=P] [base], cycle N [rom|stub] [baud] [z]\n");
    }
  }
}

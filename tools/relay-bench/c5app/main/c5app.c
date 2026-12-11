// Relay-EH bench test, radio side: reports its version on the link (UART0,
// GPIO11 TX / GPIO12 RX, 115200, no flow control) once a second. The console
// is on USB. pad.bin only makes the image the size of the real firmware.
#include <stdio.h>
#include <string.h>
#include "driver/uart.h"
#include "esp_app_desc.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

extern const uint8_t pad_start[] asm("_binary_pad_bin_start");
extern const uint8_t pad_end[] asm("_binary_pad_bin_end");

void app_main(void) {
  const char *ver = esp_app_get_description()->version;
  uint32_t sum = 0;
  for (const uint8_t *p = pad_start; p < pad_end; p++) {
    sum = sum * 31 + *p;
  }
  uart_config_t cfg = {.baud_rate = 115200,
                       .data_bits = UART_DATA_8_BITS,
                       .parity = UART_PARITY_DISABLE,
                       .stop_bits = UART_STOP_BITS_1,
                       .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
                       .source_clk = UART_SCLK_DEFAULT};
  uart_driver_install(UART_NUM_0, 1024, 1024, 0, NULL, 0);
  uart_param_config(UART_NUM_0, &cfg);
  uart_set_pin(UART_NUM_0, 11, 12, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
  int reason = esp_reset_reason();
  for (;;) {
    char line[128];
    int n = snprintf(
        line, sizeof(line), "RELAY-C5 VER=%s up=%llu reset=%d pad=%u/%08lx\n",
        ver, (unsigned long long)(esp_timer_get_time() / 1000000), reason,
        (unsigned)(pad_end - pad_start), (unsigned long)sum);
    uart_write_bytes(UART_NUM_0, line, n);
    fputs(line, stdout);
    vTaskDelay(pdMS_TO_TICKS(1000));
  }
}

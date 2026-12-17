#include "check.h"
#include "driver/usb_serial_jtag.h"
#include "driver/usb_serial_jtag_vfs.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <stdio.h>
#include <string.h>

void console_init(void) {
  usb_serial_jtag_driver_config_t uc = USB_SERIAL_JTAG_DRIVER_CONFIG_DEFAULT();
  uc.tx_buffer_size = 4096;
  ESP_ERROR_CHECK(usb_serial_jtag_driver_install(&uc));
  usb_serial_jtag_vfs_use_driver();
  setvbuf(stdin, NULL, _IONBF, 0);
}

void console_line(char *buf, int size) {
  printf("> ");
  fflush(stdout);
  while (fgets(buf, size, stdin) == NULL) {
    clearerr(stdin);
    vTaskDelay(pdMS_TO_TICKS(50));
  }
  buf[strcspn(buf, "\r\n")] = 0;
}

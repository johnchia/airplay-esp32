idf_component_register(SRCS "s3flash.c" INCLUDE_DIRS "."
                       PRIV_REQUIRES esp_driver_uart esp_driver_usb_serial_jtag esp_driver_gpio esp_partition esp_timer vfs
                       EMBED_FILES "c5_boot.bin" "c5_pt.bin")

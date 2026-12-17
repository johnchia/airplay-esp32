set(srcs "${IDF_TARGET}.c" "check.c" "console.c")
set(dirs ".")
if(IDF_TARGET STREQUAL "esp32c5")
  # The packet format and the parity code are the firmware's own
  set(lt "${CMAKE_CURRENT_LIST_DIR}/../../../../main/linktest")
  list(APPEND srcs "radio.c" "${lt}/linktest_proto.c" "${lt}/linktest_fec.c")
  list(APPEND dirs "${lt}")
endif()
idf_component_register(SRCS ${srcs} INCLUDE_DIRS ${dirs}
                       PRIV_REQUIRES esp_driver_i2s esp_driver_gpio esp_timer
                                     esp_driver_usb_serial_jtag vfs esp_wifi
                                     esp_event)

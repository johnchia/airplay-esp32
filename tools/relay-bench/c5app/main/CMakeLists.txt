idf_component_register(SRCS "c5app.c" INCLUDE_DIRS "."
                       PRIV_REQUIRES esp_driver_uart esp_app_format esp_timer
                       EMBED_FILES "pad.bin")

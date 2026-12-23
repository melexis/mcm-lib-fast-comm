idf_component_register(
    SRCS "src/fast_err.c"
         "src/fast_tl.c"
         "src/rmt_fast.c"
    INCLUDE_DIRS "include"
    PRIV_INCLUDE_DIRS "src"
    REQUIRES esp_driver_gpio
             esp_driver_rmt
             esp_timer
)

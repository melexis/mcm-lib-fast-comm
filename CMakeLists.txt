idf_component_register(
    SRCS "src/rmt_fast.c"
    INCLUDE_DIRS "include"
    PRIV_INCLUDE_DIRS "src"
    REQUIRES driver
             esp_driver_rmt
)

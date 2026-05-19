idf_component_register(
    SRCS "main.c" "adc_sampler.c" "ring_buffer.c"
    INCLUDE_DIRS "."
    PRIV_REQUIRES esp_adc esp_driver_uart esp_timer
)

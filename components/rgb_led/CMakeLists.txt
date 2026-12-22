idf_component_register(
    SRCS "rgb_led.cpp" "rgb_led_effects.cpp"
    INCLUDE_DIRS "include"
    REQUIRES soc ledc_shared esp_driver_gpio esp_driver_ledc esp_driver_rmt esp_timer freertos
    PRIV_REQUIRES esp_hw_support
)

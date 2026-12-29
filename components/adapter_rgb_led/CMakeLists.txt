idf_component_register(SRCS "adapter_rgb_led.cpp"
    INCLUDE_DIRS "include"
    REQUIRES sensor_abstraction app_config ledc_shared esp_driver_ledc esp_driver_rmt esp_driver_gpio esp_rom virtual_state cjson)

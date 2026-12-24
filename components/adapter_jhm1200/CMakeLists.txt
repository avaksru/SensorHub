idf_component_register(
    SRCS "adapter_jhm1200.cpp"
    INCLUDE_DIRS "include"
    REQUIRES sensor_abstraction app_config esp_driver_gpio esp_rom
)

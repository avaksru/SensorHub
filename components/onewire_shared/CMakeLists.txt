idf_component_register(
    SRCS "onewire_shared.cpp"
    INCLUDE_DIRS "include"
    REQUIRES app_config onewire_bus esp_driver_uart esp_driver_gpio esp_driver_rmt
)
idf_component_register(
    SRCS "adapter_opentherm.cpp" "opentherm_state.cpp"
    INCLUDE_DIRS "include"
    REQUIRES sensor_abstraction app_config opentherm_protocol esp_driver_rmt esp_driver_gpio esp_timer storage_nvs cjson nvs_flash
)

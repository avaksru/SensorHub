idf_component_register(SRCS "homed_discovery.cpp"
                       INCLUDE_DIRS "include"
                       REQUIRES sensor_manager mqtt_manager app_config esp_timer cjson lua_runtime virtual_state virtual_thermostat_pid opentherm_protocol)
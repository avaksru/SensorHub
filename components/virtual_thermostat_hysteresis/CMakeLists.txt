idf_component_register(
    SRCS "thermostat_hysteresis.cpp"
    INCLUDE_DIRS "include"
    REQUIRES sensor_abstraction app_config virtual_state cjson
)

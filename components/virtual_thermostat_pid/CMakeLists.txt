idf_component_register(
    SRCS "virtual_thermostat_pid.cpp"
    INCLUDE_DIRS "include"
    REQUIRES sensor_abstraction app_config virtual_state cjson
)
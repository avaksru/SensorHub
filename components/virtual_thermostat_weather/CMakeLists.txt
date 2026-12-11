idf_component_register(
    SRCS "weather_thermostat.cpp"
    INCLUDE_DIRS "include"
    REQUIRES sensor_abstraction app_config virtual_state cjson
)

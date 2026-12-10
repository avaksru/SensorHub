idf_component_register(
    SRCS "local_automation.cpp"
    INCLUDE_DIRS "include"
    REQUIRES storage_littlefs app_config cjson mqtt_manager
    PRIV_REQUIRES freertos lua_runtime
)
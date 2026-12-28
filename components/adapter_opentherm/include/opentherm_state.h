#pragma once

#include "app_config.h"
#include "esp_err.h"

esp_err_t opentherm_state_load(const std::string &sensor, const OpenThermParameterConfig &parameter,
                              uint16_t &raw);
esp_err_t opentherm_state_save(const std::string &sensor, const OpenThermParameterConfig &parameter,
                              uint16_t raw);
esp_err_t opentherm_state_sync(const std::vector<SensorConfig> &sensors);
esp_err_t opentherm_state_has_records(bool &has_records);

#ifndef HTTP_API_H
#define HTTP_API_H

#include "esp_err.h"
#include "sensor_manager.h"

class LocalAutomation;

void http_api_set_automation(LocalAutomation *automation);
esp_err_t http_api_start(SensorManager *manager);

#endif

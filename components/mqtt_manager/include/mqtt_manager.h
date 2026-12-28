#ifndef MQTT_MANAGER_H
#define MQTT_MANAGER_H

#include "app_config.h"
#include "esp_err.h"
#include <functional>
#include <stdint.h>
#include <string>

struct MqttStatus {
    bool enabled = false;
    bool connected = false;
    int64_t uptime_s = 0;
    std::string last_error;
};

/* Фактический идентификатор клиента MQTT — всегда формируется из MAC устройства */
const std::string &mqtt_manager_effective_client_id(void);

esp_err_t mqtt_manager_init(void);
esp_err_t mqtt_manager_apply(const MqttConfig &cfg);
esp_err_t mqtt_manager_publish(const std::string &topic, const std::string &payload, bool retain = false);
esp_err_t mqtt_manager_subscribe(const std::string &topic);
MqttStatus mqtt_manager_status(void);

// callback signature: topic, payload
using mqtt_message_cb_t = std::function<void(const std::string &topic, const std::string &payload,
                                             bool retained, bool duplicate, bool complete)>;
void mqtt_manager_set_message_callback(mqtt_message_cb_t cb);
const MqttConfig &mqtt_manager_config(void);

#endif

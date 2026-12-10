#include "homed_discovery.h"
#include "app_config.h"
#include "lua_runtime.h"
#include "mqtt_manager.h"
#include "cJSON.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "virtual_state.h"

#include <map>
#include <string>
#include <cmath>
#include <cstdlib>
#include <cstdio>

static const char *TAG = "homed_discovery";

static const SensorManager *s_manager = nullptr;
static HomedDiscoveryConfig s_cfg;
static homed_control_cb_t s_control_cb;

static std::string s_chip_id;
static std::string s_topic_prefix;
static std::string s_device_id;
static std::string s_device_name;
static std::string s_fd_topic;
static std::string s_td_topic;
static std::string s_state_topic;
static std::string s_homed_cmd_topic;

static esp_timer_handle_t s_service_timer = nullptr;
static esp_timer_handle_t s_availability_timer = nullptr;
static volatile bool s_layout_pending = true;
static std::string s_text_layout_signature;
static bool s_text_layout_signature_initialized = false;
static volatile bool s_subscribed = false;
static volatile bool s_mqtt_was_connected = false;  // для детектирования перехода disconnected -> connected
static homed_virtual_input_cb_t s_virtual_input_cb;

static std::string make_device_name(const std::string &prefix, const std::string &chip_id) {
    if (chip_id.length() >= 6)
        return prefix + "_" + chip_id.substr(chip_id.length() - 6);
    return prefix + "_" + chip_id;
}

static bool mqtt_connected() {
    return mqtt_manager_status().connected;
}

static void ensure_topics() {
    if (!s_fd_topic.empty()) return;
    s_chip_id = mqtt_manager_effective_client_id();
    s_device_id = s_chip_id;
    const MqttConfig &mqtt_cfg = mqtt_manager_config();
    s_topic_prefix = mqtt_cfg.topic_prefix.empty() ? "/sensorhub" : mqtt_cfg.topic_prefix;
    std::string prefix = s_topic_prefix;
    if (!prefix.empty() && prefix.back() == '/') prefix.pop_back();

    std::string service = s_cfg.service_name.empty() ? "sensorhub" : s_cfg.service_name;
    s_device_name = make_device_name(s_cfg.device_name_prefix, s_chip_id);
    s_fd_topic = prefix + "/fd/" + service + "/" + s_device_id;
    s_td_topic = prefix + "/td/" + service + "/" + s_device_id;
    s_state_topic = prefix + "/device/" + service + "/" + s_device_id;
    std::string homed_prefix = mqtt_cfg.homed_prefix.empty() ? "homed" : mqtt_cfg.homed_prefix;
    while (!homed_prefix.empty() && homed_prefix.front() == '/') homed_prefix.erase(0, 1);
    while (!homed_prefix.empty() && homed_prefix.back() == '/') homed_prefix.pop_back();
    s_homed_cmd_topic = homed_prefix + "/command/custom";
}

static const SensorConfig *find_discovered_sensor(const std::vector<SensorConfig> &configs,
                                                   const std::string &key,
                                                   std::string &attr) {
    const SensorConfig *match = nullptr;
    size_t match_length = 0;
    attr.clear();
    for (const auto &cfg : configs) {
        if (!cfg.homed_discovery) continue;
        if (key == cfg.id) {
            if (cfg.id.size() > match_length) {
                match = &cfg;
                match_length = cfg.id.size();
                attr.clear();
            }
            continue;
        }
        if (key.size() <= cfg.id.size() || key.compare(0, cfg.id.size(), cfg.id) != 0)
            continue;
        char separator = key[cfg.id.size()];
        if (separator != '-' && separator != '_') continue;
        if (cfg.id.size() > match_length) {
            match = &cfg;
            match_length = cfg.id.size();
            attr = key.substr(cfg.id.size() + 1);
        }
    }
    return match;
}

static std::string expose_name(const std::string &sensor_id, const std::string &attr, bool multi_attr) {
    return multi_attr ? sensor_id + "-" + attr : sensor_id;
}

static const char *expose_type(const SensorConfig &cfg) {
    if (cfg.driver == "builtin" && cfg.type == "PIN") return "toggle";
    if (cfg.driver == "virtual" && cfg.type == "SWITCH") return "toggle";
    if (cfg.driver == "virtual" && cfg.type == "INPUT") return "number";
    if (cfg.driver == "builtin" && cfg.type == "GPIO_IN") return "binary";
    return "sensor";
}

static std::string infer_unit(const std::string &attr, const std::map<std::string, std::string> &units) {
    auto it = units.find(attr);
    if (it != units.end()) return it->second;
    if (attr == "temperature" || attr.find("temp") != std::string::npos) return "°C";
    if (attr == "humidity" || attr == "hum") return "%";
    if (attr == "pressure") return "kPa";
    if (attr == "voltage") return "V";
    if (attr == "current") return "A";
    if (attr == "power") return "W";
    if (attr == "co2") return "ppm";
    return "";
}

static std::string expose_class(const std::string &attr) {
    if (attr == "temperature" || attr.find("temp") != std::string::npos) return "temperature";
    if (attr == "humidity" || attr == "hum") return "humidity";
    if (attr == "pressure") return "pressure";
    if (attr == "voltage") return "voltage";
    if (attr == "current") return "current";
    if (attr == "power") return "power";
    if (attr == "co2") return "carbon_dioxide";
    return "";
}

static bool sensor_multi_attr(const SensorDataMap &data) {
    int count = 0;
    for (const auto &kv : data) {
        (void)kv;
        count++;
    }
    return count > 1;
}

static void track_text_layout(const std::vector<SensorConfig> &configs,
                              const std::map<std::string, SensorTextDataMap> &readings) {
    std::string signature;
    for (const auto &cfg : configs) {
        if (!cfg.homed_discovery) continue;
        auto it = readings.find(cfg.id);
        if (it == readings.end()) continue;
        for (const auto &kv : it->second) {
            signature += std::to_string(cfg.id.size()) + ":" + cfg.id;
            signature += std::to_string(kv.first.size()) + ":" + kv.first;
        }
    }
    if (!s_text_layout_signature_initialized || signature != s_text_layout_signature) {
        s_text_layout_signature = signature;
        s_text_layout_signature_initialized = true;
        s_layout_pending = true;
    }
}

void homed_discovery_publish_layout() {
    ensure_topics();
    if (!mqtt_connected()) return;
    if (!s_manager) return;

    const auto configs = s_manager->configs();
    const auto readings = s_manager->latestReadings();
    const auto text_readings = s_manager->latestTextReadings();

    track_text_layout(configs, text_readings);

    cJSON *root = cJSON_CreateObject();
    cJSON_AddStringToObject(root, "action", "updateDevice");
    cJSON_AddStringToObject(root, "device", s_device_id.c_str());

    cJSON *data = cJSON_CreateObject();
    cJSON_AddBoolToObject(data, "active", true);
    cJSON_AddBoolToObject(data, "cloud", false);
    cJSON_AddBoolToObject(data, "discovery", false);
    cJSON_AddStringToObject(data, "id", s_device_id.c_str());
    cJSON_AddStringToObject(data, "name", s_device_name.c_str());
    cJSON_AddBoolToObject(data, "real", true);

    cJSON *exposes = cJSON_CreateArray();
    cJSON *options = cJSON_CreateObject();
    cJSON *bindings = cJSON_CreateObject();
    unsigned int switch_count = 0;

    for (const auto &cfg : configs) {
        if (!cfg.homed_discovery) continue;

        auto it = readings.find(cfg.id);
        const SensorDataMap *data_map = nullptr;
        if (it != readings.end()) data_map = &it->second;
        auto text_it = text_readings.find(cfg.id);
        const SensorTextDataMap *text_data_map = nullptr;
        if (text_it != text_readings.end()) text_data_map = &text_it->second;

        /* Список атрибутов: из текущих показаний, иначе из units конфига */
        std::vector<std::string> attrs;
        if (data_map) {
            for (const auto &kv : *data_map) attrs.push_back(kv.first);
        }
        if (text_data_map) {
            for (const auto &kv : *text_data_map) attrs.push_back(kv.first);
        }
        if (attrs.empty()) {
            for (const auto &uk : cfg.units) attrs.push_back(uk.first);
        }
        if (attrs.empty()) {
            attrs.push_back(cfg.driver == "virtual" && cfg.type == "INPUT" ? "value" : cfg.id);
        }

        bool multi = attrs.size() > 1;

        for (const auto &attr : attrs) {
            bool numeric = false;
            bool textual = false;
            double value = 0.0;
            if (data_map) {
                auto vit = data_map->find(attr);
                if (vit != data_map->end()) {
                    value = vit->second;
                    numeric = std::isfinite(value);
                }
            }
            if (text_data_map) textual = text_data_map->find(attr) != text_data_map->end();

            std::string title = expose_name(cfg.id, attr, multi);
            const char *type = expose_type(cfg);
            const bool toggle = strcmp(type, "toggle") == 0;
            const unsigned int switch_index = toggle ? ++switch_count : 0;
            std::string name = toggle ? "switch_" + std::to_string(switch_index) : title;
            std::string binding_name = toggle ? "status_" + std::to_string(switch_index) : name;

            cJSON_AddItemToArray(exposes, cJSON_CreateString(name.c_str()));

            const bool is_number = strcmp(type, "number") == 0;

            cJSON *opt = cJSON_CreateObject();
            cJSON_AddStringToObject(opt, "title", title.c_str());
            if (strcmp(type, "toggle") != 0)
                cJSON_AddStringToObject(opt, "type", type);
            if (is_number) {
                cJSON_AddNumberToObject(opt, "min", cfg.min);
                cJSON_AddNumberToObject(opt, "max", cfg.max);
                if (cfg.step > 0)
                    cJSON_AddNumberToObject(opt, "step", cfg.step);
            } else if (!textual) {
                std::string unit = infer_unit(attr, cfg.units);
                if (!unit.empty()) cJSON_AddStringToObject(opt, "unit", unit.c_str());
            }
            if (numeric && !is_number) {
                const auto precision = cfg.precision.find(attr);
                cJSON_AddNumberToObject(opt, "round",
                    precision == cfg.precision.end() ? SensorConfig::default_precision : precision->second);
            }
            if (!textual && !is_number) {
                std::string cls = expose_class(attr);
                if (!cls.empty()) cJSON_AddStringToObject(opt, "class", cls.c_str());
            }
            if (strcmp(type, "sensor") == 0 && numeric)
                cJSON_AddStringToObject(opt, "state", "measurement");
            cJSON_AddItemToObject(options, name.c_str(), opt);

            cJSON *bind = cJSON_CreateObject();
            cJSON_AddStringToObject(bind, "inTopic", s_fd_topic.c_str());

            std::string in_pattern, out_pattern;
            if (strcmp(type, "toggle") == 0 || strcmp(type, "binary") == 0) {
                in_pattern = "{{ on if json." + cfg.id + ".state == 1 else off }}";
                out_pattern = "{\"" + cfg.id + "\":{\"state\":{{ 1 if value == on else 0 }}}}";
            } else if (is_number) {
                in_pattern = "{{ json." + cfg.id + "." + attr + " }}";
                out_pattern = "{\"" + cfg.id + "\":{\"value\":{{ value }}}}";
            } else {
                in_pattern = "{{ json." + cfg.id + "." + attr + " }}";
                out_pattern = "{{ value }}";
            }
            cJSON_AddStringToObject(bind, "inPattern", in_pattern.c_str());

            bool controllable = (cfg.driver == "builtin" && cfg.type == "PIN") ||
                                (cfg.driver == "virtual" && cfg.type == "SWITCH") ||
                                (cfg.driver == "virtual" && cfg.type == "INPUT");
            if (controllable) {
                cJSON_AddStringToObject(bind, "outTopic", s_td_topic.c_str());
                cJSON_AddStringToObject(bind, "outPattern", out_pattern.c_str());
            }
            cJSON_AddItemToObject(bindings, binding_name.c_str(), bind);
        }
    }

    if (cJSON_GetArraySize(exposes) == 0) {
        cJSON_Delete(exposes);
        cJSON_Delete(options);
        cJSON_Delete(bindings);
        cJSON_Delete(data);
        cJSON_Delete(root);
        return;
    }

    cJSON_AddItemToObject(data, "exposes", exposes);
    cJSON_AddItemToObject(data, "options", options);
    cJSON_AddItemToObject(data, "bindings", bindings);
    cJSON_AddStringToObject(data, "availabilityTopic", s_state_topic.c_str());
    cJSON_AddStringToObject(data, "availabilityPattern", "{{ json.status }}");

    cJSON_AddItemToObject(root, "data", data);

    char *str = cJSON_PrintUnformatted(root);
    if (str) {
        ESP_LOGI(TAG, "publish layout to %s", s_homed_cmd_topic.c_str());
        mqtt_manager_publish(s_homed_cmd_topic, str);
        cJSON_free(str);
    }
    cJSON_Delete(root);
    s_layout_pending = false;
}

void homed_discovery_publish_telemetry(
    const std::map<std::string, SensorDataMap> &polled) {
    ensure_topics();
    if (!mqtt_connected()) return;
    if (!s_manager) return;

    const auto configs = s_manager->configs();
    const auto readings = s_manager->latestReadings();
    const auto text_readings = s_manager->latestTextReadings();
    track_text_layout(configs, text_readings);

    cJSON *root = cJSON_CreateObject();
    bool has_data = false;
    bool polled_has_data = false;

    for (const auto &cfg : configs) {
        if (!cfg.homed_discovery) continue;
        auto it = readings.find(cfg.id);
        if (it == readings.end()) continue;
        const bool was_polled = polled.find(cfg.id) != polled.end();

        const SensorDataMap &data_map = it->second;

        /* Вложенная структура: { "SCD40x": {"co2":..., "humidity":..., ...}, "lua": {...} } */
        cJSON *sensor_obj = cJSON_GetObjectItem(root, cfg.id.c_str());
        if (!sensor_obj) {
            sensor_obj = cJSON_CreateObject();
            cJSON_AddItemToObject(root, cfg.id.c_str(), sensor_obj);
        }

        for (const auto &kv : data_map) {
            cJSON_AddNumberToObject(sensor_obj, kv.first.c_str(),
                s_manager->roundForTelemetry(cfg.id, kv.first, kv.second));
            has_data = true;
            if (was_polled) polled_has_data = true;
        }
        auto text_it = text_readings.find(cfg.id);
        if (text_it != text_readings.end()) {
            for (const auto &kv : text_it->second) {
                cJSON_AddStringToObject(sensor_obj, kv.first.c_str(), kv.second.c_str());
                has_data = true;
                if (was_polled) polled_has_data = true;
            }
        }

        if (cfg.driver == "virtual" && cfg.type == "INPUT" &&
            data_map.find("value") == data_map.end()) {
            std::string raw;
            if (virtual_state_get(cfg.id, raw)) {
                cJSON_AddStringToObject(sensor_obj, "value", raw.c_str());
                has_data = true;
                if (was_polled) polled_has_data = true;
            }
        }
    }

    if (has_data && polled_has_data) {
        char *str = cJSON_PrintUnformatted(root);
        if (str) {
            mqtt_manager_publish(s_fd_topic, str);
            cJSON_free(str);
        }
    }
    cJSON_Delete(root);
}

void homed_discovery_publish_availability(bool online, bool retain) {
    ensure_topics();
    mqtt_manager_publish(s_state_topic, online ? "{\"status\":\"online\"}" : "{\"status\":\"offline\"}", retain);
}

void homed_discovery_handle_mqtt(const std::string &topic, const std::string &payload) {
    ensure_topics();
    if (topic != s_td_topic) return;

    cJSON *root = cJSON_Parse(payload.c_str());
    if (!root) {
        ESP_LOGW(TAG, "invalid JSON on control topic");
        return;
    }
    if (!s_manager) {
        cJSON_Delete(root);
        return;
    }

    const auto configs = s_manager->configs();
    cJSON *item = nullptr;
    cJSON_ArrayForEach(item, root) {
        if (!item->string) continue;
        std::string key = item->string;
        std::string attr;
        const SensorConfig *cfg = find_discovered_sensor(configs, key, attr);
        if (!cfg) continue;

        const bool controllable =
            (cfg->driver == "builtin" && cfg->type == "PIN") ||
            (cfg->driver == "virtual" && cfg->type == "SWITCH");
        const bool virtual_input = cfg->driver == "virtual" && cfg->type == "INPUT";
        if (!controllable && !virtual_input) continue;

        cJSON *value_item = item;
        if (cJSON_IsObject(item)) {
            const char *preferred[] = {
                controllable ? "state" : "value",
                controllable ? "value" : "state",
                attr.c_str()
            };
            value_item = nullptr;
            for (const char *field : preferred) {
                if (!field || !*field) continue;
                value_item = cJSON_GetObjectItem(item, field);
                if (value_item) break;
            }
            if (!value_item) {
                cJSON *field = nullptr;
                cJSON_ArrayForEach(field, item) {
                    if (cJSON_IsString(field) || cJSON_IsNumber(field) || cJSON_IsBool(field)) {
                        value_item = field;
                        break;
                    }
                }
            }
        }
        if (!value_item || cJSON_IsNull(value_item) || cJSON_IsObject(value_item) || cJSON_IsArray(value_item))
            continue;

        if (virtual_input) {
            if (!s_virtual_input_cb) continue;
            std::string raw;
            if (cJSON_IsString(value_item)) {
                raw = value_item->valuestring ? value_item->valuestring : "";
            } else if (cJSON_IsNumber(value_item)) {
                char buffer[40];
                snprintf(buffer, sizeof(buffer), "%.10g", value_item->valuedouble);
                raw = buffer;
            } else if (cJSON_IsBool(value_item)) {
                raw = cJSON_IsTrue(value_item) ? "1" : "0";
            }
            if (!s_virtual_input_cb(cfg->id, raw))
                ESP_LOGW(TAG, "failed to set virtual input %s", cfg->id.c_str());
            else
                ESP_LOGI(TAG, "virtual input %s updated from MQTT", cfg->id.c_str());
            continue;
        }

        if (!s_control_cb) continue;
        bool toggle = false;
        int value = 0;
        if (cJSON_IsNumber(value_item)) {
            value = value_item->valuedouble != 0 ? 1 : 0;
        } else if (cJSON_IsBool(value_item)) {
            value = cJSON_IsTrue(value_item) ? 1 : 0;
        } else if (cJSON_IsString(value_item)) {
            const std::string raw = value_item->valuestring ? value_item->valuestring : "";
            if (raw == "toggle") {
                toggle = true;
            } else if (raw == "1" || raw == "on" || raw == "true") {
                value = 1;
            } else if (raw == "0" || raw == "off" || raw == "false") {
                value = 0;
            } else {
                char *end = nullptr;
                double numeric = strtod(raw.c_str(), &end);
                if (!end || end == raw.c_str() || *end != '\0' || !std::isfinite(numeric)) continue;
                value = numeric != 0 ? 1 : 0;
            }
        }
        if (toggle) {
            auto readings = s_manager->latestReadings();
            auto it = readings.find(cfg->id);
            if (it != readings.end()) {
                auto state = it->second.find("state");
                if (state != it->second.end() && state->second != 0) value = 0;
                else value = 1;
            } else {
                value = 1;
            }
        }
        if (!s_control_cb(cfg->id, value))
            ESP_LOGW(TAG, "failed to control %s", cfg->id.c_str());
        else
            ESP_LOGI(TAG, "control: %s -> %d", cfg->id.c_str(), value);
    }
    cJSON_Delete(root);
}

void homed_discovery_set_control_callback(homed_control_cb_t cb) {
    s_control_cb = cb;
}

void homed_discovery_set_virtual_input_callback(homed_virtual_input_cb_t cb) {
    s_virtual_input_cb = cb;
}

void homed_discovery_request_layout_republish() {
    s_layout_pending = true;
}

static void service_timer_cb(void *arg) {
    (void)arg;
    bool connected = mqtt_connected();

    // Детектируем переход disconnected -> connected (включая переподключение)
    bool just_connected = connected && !s_mqtt_was_connected;

    if (connected) {
        if (!s_subscribed) {
            esp_err_t err = mqtt_manager_subscribe(s_td_topic);
            if (err == ESP_OK) {
                s_subscribed = true;
                /* При подключении/переподключении MQTT публикуем online с retain=1 */
                homed_discovery_publish_availability(true, true);
            } else {
                ESP_LOGW(TAG, "failed to subscribe to %s: %s", s_td_topic.c_str(), esp_err_to_name(err));
            }
        } else if (just_connected) {
            // Уже подписаны, но это переподключение — публикуем online с retain=1
            homed_discovery_publish_availability(true, true);
        }
        if (s_layout_pending) homed_discovery_publish_layout();
    } else {
        s_subscribed = false;
        homed_discovery_publish_availability(false, false);
    }
    s_mqtt_was_connected = connected;
}

static void availability_timer_cb(void *arg) {
    (void)arg;
    bool connected = mqtt_connected();

    if (connected) {
        // Периодическая публикация online УБРАНА — публикуем только layout если нужно
        if (s_layout_pending) homed_discovery_publish_layout();
    } else {
        s_subscribed = false;
        homed_discovery_publish_availability(false, false);
    }
    s_mqtt_was_connected = connected;
}

void homed_discovery_init(const SensorManager *manager, const HomedDiscoveryConfig &cfg) {
    s_manager = manager;
    s_cfg = cfg;
    ensure_topics();

    s_layout_pending = true;

    esp_timer_create_args_t service_args = {
        .callback = service_timer_cb,
        .arg = nullptr,
        .dispatch_method = ESP_TIMER_TASK,
        .name = "homed_service",
        .skip_unhandled_events = true,
    };
    if (esp_timer_create(&service_args, &s_service_timer) == ESP_OK) {
        esp_timer_start_periodic(s_service_timer, 5000000);
    }

    esp_timer_create_args_t availability_args = {
        .callback = availability_timer_cb,
        .arg = nullptr,
        .dispatch_method = ESP_TIMER_TASK,
        .name = "homed_availability",
        .skip_unhandled_events = true,
    };
    if (esp_timer_create(&availability_args, &s_availability_timer) == ESP_OK) {
        esp_timer_start_periodic(s_availability_timer, cfg.availability_interval_ms * 1000ULL);
    }

    ESP_LOGI(TAG, "HOMEd Discovery initialized, device: %s, fd: %s, td: %s",
             s_device_name.c_str(), s_fd_topic.c_str(), s_td_topic.c_str());
}

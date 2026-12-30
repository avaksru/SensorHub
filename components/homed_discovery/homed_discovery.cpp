#include "homed_discovery.h"
#include "app_config.h"
#include "lua_runtime.h"
#include "mqtt_manager.h"
#include "opentherm_protocol.h"
#include "opentherm_scheduler.h"
#include "cJSON.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "virtual_state.h"
#include "wifi_manager.h"

#include <map>
#include <set>
#include <string>
#include <vector>
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <cstdio>
#include <mutex>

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
static volatile bool s_mqtt_was_connected = false;  // РґР»СЏ РґРµС‚РµРєС‚РёСЂРѕРІР°РЅРёСЏ РїРµСЂРµС…РѕРґР° disconnected -> connected
static homed_virtual_input_cb_t s_virtual_input_cb;
struct OtPending {
    std::string sensor;
    std::string parameter;
    uint32_t ticket;
};
static std::mutex s_ot_pending_mutex;
static std::vector<OtPending> s_ot_pending;
/* Последнее успешно опубликованное состояние цифрового входа GPIO. */
static std::mutex s_gpio_state_mutex;
static std::map<std::string, bool> s_gpio_published_states;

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

    std::string service = s_cfg.service_name.empty() ? "custom" : s_cfg.service_name;
    s_device_name = make_device_name(s_cfg.device_name_prefix, s_chip_id);
    s_fd_topic = prefix + "/fd/" + service + "/" + s_device_id;
    s_td_topic = prefix + "/td/" + service + "/" + s_device_id;
    s_state_topic = prefix + "/device/" + service + "/" + s_device_id;
    s_homed_cmd_topic = prefix + "/command/custom";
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

static bool is_thermostat(const SensorConfig &cfg) {
    return cfg.driver == "virtual" &&
           (cfg.type == "THERMOSTAT_H" || cfg.type == "THERMOSTAT_W" || cfg.type == "THERMOSTAT_PID");
}

static const OpenThermParameterConfig *ot_writable(const SensorConfig &cfg,
                                                    const std::string &attr) {
    if (cfg.driver != "opentherm" || cfg.type != "OPENTHERM" ||
        !cfg.opentherm_write_enabled) return nullptr;
    for (const auto &p : cfg.opentherm_parameters)
        if (p.name == attr && p.write && p.id != 0) return &p;
    return nullptr;
}

static bool is_ot_status_attribute(const std::string &attr) {
    for (unsigned int i = 0; i < OPENTHERM_STATUS_ATTRIBUTE_COUNT; ++i)
        if (OPENTHERM_STATUS_ATTRIBUTES[i] == attr) return true;
    return false;
}

static int ot_status_flag_bit(const std::string &attr) {
    for (unsigned int i = 0; i < OPENTHERM_STATUS_ATTRIBUTE_COUNT; ++i)
        if (OPENTHERM_STATUS_ATTRIBUTES[i] == attr) return static_cast<int>(i);
    return -1;
}

static bool ot_status_flag_writable(const SensorConfig &cfg, const std::string &attr, int *bit = nullptr) {
    if (cfg.driver != "opentherm" || cfg.type != "OPENTHERM" || !cfg.opentherm_write_enabled) return false;
    int b = ot_status_flag_bit(attr);
    if (b < 0) return false;
    // Отопление (бит 0) и ГВС (бит 1) управляются всегда; остальные — только видимые в карточке.
    if (b > 1 && !(cfg.opentherm_status_visible & (1u << b))) return false;
    if (bit) *bit = b;
    return true;
}

static bool ot_status_flag_toggleable(const SensorConfig &cfg, const std::string &attr) {
    if (cfg.driver != "opentherm" || cfg.type != "OPENTHERM") return false;
    const int bit = ot_status_flag_bit(attr);
    if (bit < 0) return false;
    // В web статусные флаги отображаются как переключатели; видимость дополнительных флагов
    // контролируется настройкой карточки, а возможность записи — отдельно.
    return bit <= 1 || (cfg.opentherm_status_visible & (1u << bit));
}

static std::vector<std::string> thermostat_attr_list(const SensorConfig &cfg) {
    if (cfg.type == "THERMOSTAT_H")
        return {"temperature", "target", "hysteresis", "state", "running"};
    if (cfg.type == "THERMOSTAT_W") {
        std::vector<std::string> attrs = {"outdoor", "supply", "curve", "factor", "running"};
        if (!cfg.room_sensor_id.empty()) attrs.push_back("room");
        if (!cfg.setpoint_id.empty()) attrs.push_back("target");
        return attrs;
    }
    if (cfg.type == "THERMOSTAT_PID")
        return {"temperature", "setpoint", "output", "kp", "ki", "kd", "state", "running", "tuner", "tuner_state"};
    return {};
}

static bool thermostat_attr_controllable(const SensorConfig &cfg, const std::string &attr) {
    if (cfg.type == "THERMOSTAT_H")
        return attr == "running" || attr == "target" || attr == "hysteresis";
    if (cfg.type == "THERMOSTAT_W")
        return attr == "running" || attr == "curve" || attr == "factor";
    if (cfg.type == "THERMOSTAT_PID")
        return attr == "running" || attr == "setpoint" ||
               attr == "kp" || attr == "ki" || attr == "kd";
    return false;
}

static double thermostat_step(const SensorConfig &cfg, const std::string &attr) {
    const auto it = cfg.precision.find(attr);
    const int p = (it != cfg.precision.end() && it->second >= 0 && it->second <= SensorConfig::max_precision)
        ? it->second : SensorConfig::default_precision;
    return std::pow(10.0, -static_cast<double>(p));
}

static bool thermostat_attr_limits(const SensorConfig &cfg, const std::string &attr,
                                   double &min, double &max, double &step) {
    if (cfg.type == "THERMOSTAT_H") {
        if (attr == "target") { min = 0; max = 100; step = thermostat_step(cfg, attr); return true; }
        if (attr == "hysteresis") { min = 0; max = 10; step = thermostat_step(cfg, attr); return true; }
    } else if (cfg.type == "THERMOSTAT_W") {
        if (attr == "curve") { min = 0.1; max = 5.0; step = thermostat_step(cfg, attr); return true; }
        if (attr == "factor") { min = 0; max = 10; step = thermostat_step(cfg, attr); return true; }
    } else if (cfg.type == "THERMOSTAT_PID") {
        if (attr == "setpoint") { min = 0; max = 100; step = thermostat_step(cfg, attr); return true; }
        if (attr == "kp" || attr == "ki" || attr == "kd") {
            min = 0; max = 1000; step = thermostat_step(cfg, attr); return true;
        }
    }
    return false;
}

static const char *expose_type(const SensorConfig &cfg, const std::string &attr) {
    if (cfg.driver == "rgb" && cfg.type == "RGB_LED") {
        if (attr == "state") return "toggle";
        if (attr == "level") return "number";
        if (attr == "color") return "color";
    }
    if (ot_writable(cfg, attr)) return "number";
    if (ot_status_flag_toggleable(cfg, attr)) return "toggle";
    if (cfg.driver == "builtin" && cfg.type == "PIN") return "toggle";
    if (cfg.driver == "virtual" && cfg.type == "SWITCH") return "toggle";
    if (cfg.driver == "virtual" && cfg.type == "INPUT") return "number";
    if (cfg.driver == "builtin" && cfg.type == "GPIO_IN") return "binary";
    if (is_thermostat(cfg)) {
        if (attr == "running") return "toggle";
        if (attr == "state") return "binary";
        if (cfg.type == "THERMOSTAT_H" && (attr == "target" || attr == "hysteresis"))
            return "number";
        if (cfg.type == "THERMOSTAT_W" && (attr == "curve" || attr == "factor"))
            return "number";
        if (cfg.type == "THERMOSTAT_PID" &&
            (attr == "setpoint" || attr == "kp" || attr == "ki" || attr == "kd"))
            return "number";
        return "sensor";
    }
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

static bool is_rgb_led(const SensorConfig &cfg) {
    return cfg.driver == "rgb" && cfg.type == "RGB_LED";
}

static bool is_switch_like(const SensorConfig &cfg) {
    return (cfg.driver == "builtin" && cfg.type == "PIN") ||
           (cfg.driver == "virtual" && cfg.type == "SWITCH");
}

/* Имя light-endpoint'а: slot 1 → "light", slot >1 → "light_<slot>".
   slot — единый 1-based номер управляемого endpoint'а в порядке конфига. */
static std::string rgb_expose_name(unsigned int slot) {
    return slot == 1 ? "light" : "light_" + std::to_string(slot);
}

/* MQTT telemetry/control key с учётом slot: slot 1 → без суффикса, slot>1 → _<slot>. */
static std::string rgb_telemetry_key(const std::string &base, unsigned int slot) {
    return slot == 1 ? base : base + "_" + std::to_string(slot);
}

/* Единый 1-based slot среди управляемых endpoint'ов (switch/PIN + RGB LED).
   Порядок должен совпадать с порядком в publish_layout/publish_telemetry. */
static unsigned int controllable_slot(const std::vector<SensorConfig> &configs, const std::string &id) {
    unsigned int slot = 0;
    for (const auto &cfg : configs) {
        if (!cfg.homed_discovery) continue;
        if (is_switch_like(cfg) || is_rgb_led(cfg)) {
            ++slot;
            if (cfg.id == id) return slot;
        }
    }
    return 0;
}


static bool string_to_bool(const std::string &s) {
    if (s.empty()) return false;
    static const char *truthy[] = {"on", "true", "1", "yes", "open", "occupied", "detected", "low", "wet"};
    std::string l;
    for (char c : s) l += (char)tolower((unsigned char)c);
    for (auto t : truthy) if (l == t) return true;
    return false;
}

static esp_err_t publish_ot_result(const OtPending &pending, const char *status,
                                   bool complete, const RawCommandResult *result) {
    cJSON *root = cJSON_CreateObject();
    if (!root) return ESP_ERR_NO_MEM;
    cJSON_AddStringToObject(root, "sensor", pending.sensor.c_str());
    cJSON_AddStringToObject(root, "parameter", pending.parameter.c_str());
    cJSON_AddNumberToObject(root, "ticket", pending.ticket);
    cJSON_AddBoolToObject(root, "complete", complete);
    cJSON_AddStringToObject(root, "status", status);
    if (result && result->has_response) {
        cJSON_AddNumberToObject(root, "response", result->response);
        cJSON_AddNumberToObject(root, "data", result->response & 0xffffu);
    }
    char *payload = cJSON_PrintUnformatted(root);
    cJSON_Delete(root);
    if (!payload) return ESP_ERR_NO_MEM;
    esp_err_t err = mqtt_manager_publish(s_td_topic + "/opentherm/result", payload);
    cJSON_free(payload);
    return err;
}

static void publish_ot_pending() {
    if (!s_manager || !mqtt_connected()) return;
    std::vector<OtPending> pending;
    {
        std::lock_guard<std::mutex> lock(s_ot_pending_mutex);
        pending = s_ot_pending;
    }
    for (const auto &item : pending) {
        RawCommandResult result;
        auto *manager = const_cast<SensorManager *>(s_manager);
        bool found = manager->openThermResult(item.sensor, item.ticket, result, false);
        if (found && !result.complete) continue;
        const char *status = found ? result.status.c_str() : "lost_on_reload";
        if (publish_ot_result(item, status, true, found ? &result : nullptr) != ESP_OK) {
            ESP_LOGW(TAG, "failed to publish OpenTherm result for %s", item.sensor.c_str());
            continue;
        }
        if (found) manager->openThermResult(item.sensor, item.ticket, result, true);
        std::lock_guard<std::mutex> lock(s_ot_pending_mutex);
        auto it = std::find_if(s_ot_pending.begin(), s_ot_pending.end(),
            [&item](const OtPending &p) { return p.sensor == item.sensor && p.ticket == item.ticket; });
        if (it != s_ot_pending.end()) s_ot_pending.erase(it);
    }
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

    SensorManager::DiscoverySnapshot snapshot;
    if (!s_manager->discoverySnapshot(snapshot)) {
        ESP_LOGW(TAG, "layout snapshot allocation failed; will retry");
        s_layout_pending = true;
        return;
    }
    const auto &configs = snapshot.configs;
    const auto &readings = snapshot.readings;
    const auto &text_readings = snapshot.text_readings;

    /* Старые версии RGB-проброса могли оставлять retained-телеметрию
       в отдельном топике с ID сенсора. Удаляем такие записи: телеметрия
       должна жить только в общем /fd/custom/<MAC> топике устройства. */
    const size_t fd_topic_separator = s_fd_topic.rfind('/');
    if (fd_topic_separator != std::string::npos) {
        const std::string fd_device_prefix = s_fd_topic.substr(0, fd_topic_separator + 1);
        for (const auto &cfg : configs) {
            if (!cfg.homed_discovery || cfg.driver != "rgb" || cfg.type != "RGB_LED" ||
                cfg.id.empty() || cfg.id == s_device_id) continue;
            mqtt_manager_publish(fd_device_prefix + cfg.id, "", true);
        }
    }

    track_text_layout(configs, text_readings);

    cJSON *root = cJSON_CreateObject();
    if (!root) { ESP_LOGW(TAG, "layout JSON allocation failed; will retry"); s_layout_pending = true; return; }
    cJSON_AddStringToObject(root, "action", "updateDevice");
    cJSON_AddStringToObject(root, "device", s_device_id.c_str());

    cJSON *data = cJSON_CreateObject();
    cJSON_AddBoolToObject(data, "active", true);
    cJSON_AddBoolToObject(data, "cloud", false);
    cJSON_AddBoolToObject(data, "discovery", false);
    cJSON_AddStringToObject(data, "id", s_device_id.c_str());
    const WifiStatus wifi_status = wifi_manager_status();
    cJSON_AddStringToObject(data, "name", wifi_status.hostname.c_str());
    cJSON_AddBoolToObject(data, "real", true);

    cJSON *exposes = cJSON_CreateArray();
    cJSON *options = cJSON_CreateObject();
    cJSON *bindings = cJSON_CreateObject();
    unsigned int endpoint_index = 0;  /* общий индекс управляемых endpoint'ов: switch_N и light[_N] */

    for (const auto &cfg : configs) {
        if (!cfg.homed_discovery) continue;

        auto it = readings.find(cfg.id);
        const SensorDataMap *data_map = nullptr;
        if (it != readings.end()) data_map = &it->second;
        auto text_it = text_readings.find(cfg.id);
        const SensorTextDataMap *text_data_map = nullptr;
        if (text_it != text_readings.end()) text_data_map = &text_it->second;

        /* HOMEd custom: RGB LED — это light-endpoint с опциями level и color.
           slot — единый 1-based номер управляемого endpoint'а (switch + RGB LED)
           в порядке конфигурации. Это гарантирует уникальные MQTT-ключи
           status[_N]/level[_N]/color[_N] для переключателей и light. */
        if (is_rgb_led(cfg)) {
            const unsigned int slot = ++endpoint_index;
            std::string name = rgb_expose_name(slot);
            cJSON_AddItemToArray(exposes, cJSON_CreateString(name.c_str()));

            cJSON *light_options = cJSON_CreateArray();
            cJSON_AddItemToArray(light_options, cJSON_CreateString("level"));
            cJSON_AddItemToArray(light_options, cJSON_CreateString("color"));
            cJSON_AddItemToObject(options, name.c_str(), light_options);

            cJSON *bind = cJSON_CreateObject();
            cJSON_AddStringToObject(bind, "inTopic", s_fd_topic.c_str());
            cJSON_AddStringToObject(bind, "outTopic", s_td_topic.c_str());
            cJSON_AddItemToObject(bindings, name.c_str(), bind);
            continue;
        }

        /* Список атрибутов: из текущих показаний, иначе из units конфига.
           Для виртуальных термостатов используем фиксированный список атрибутов,
           чтобы каждый элемент термостата пробрасывался в HOMEd отдельно,
           как и у обычных сенсоров (sensor_id-attr). */
        std::vector<std::string> attrs;
        if (is_thermostat(cfg)) {
            attrs = thermostat_attr_list(cfg);
        }
        if (cfg.driver == "opentherm" && cfg.type == "OPENTHERM") {
            // Формируем список атрибутов строго по правилу локального дашборда web-UI:
            // 1) online + видимые статусные флаги;
            // 2) из текущих readings пропускаем _valid и _raw/_status для periodic_write;
            // 3) periodic_write параметры добавляем принудительно (их поле ввода всегда на карточке).
            attrs.push_back("online");
            attrs.push_back("ot-ch-active");
            attrs.push_back("ot-dhw-active");
            attrs.push_back("ot-flame");
            attrs.push_back("ot-oem-fault-code");
            for (unsigned int bit = 0; bit < OPENTHERM_STATUS_ATTRIBUTE_COUNT; ++bit) {
                // Отопление и ГВС всегда пробрасываются в HOMEd как переключатели.
                if (bit > 1 && !(cfg.opentherm_status_visible & (1u << bit))) continue;
                attrs.push_back(OPENTHERM_STATUS_ATTRIBUTES[bit]);
            }

            std::set<std::string> periodicNames;
            for (const auto &p : cfg.opentherm_parameters)
                if (p.periodic_write) periodicNames.insert(p.name);

            if (data_map) {
                for (const auto &kv : *data_map) {
                    const std::string &a = kv.first;
                    if (a.ends_with("_valid")) continue;
                    if ((a.ends_with("_raw") || a.ends_with("_status")) &&
                        periodicNames.count(a.substr(0, a.find_last_of('_')))) continue;
                    if (std::find(attrs.begin(), attrs.end(), a) == attrs.end())
                        attrs.push_back(a);
                }
            }
            if (text_data_map) {
                for (const auto &kv : *text_data_map) {
                    const std::string &a = kv.first;
                    if (a.ends_with("_valid")) continue;
                    if ((a.ends_with("_raw") || a.ends_with("_status")) &&
                        periodicNames.count(a.substr(0, a.find_last_of('_')))) continue;
                    if (std::find(attrs.begin(), attrs.end(), a) == attrs.end())
                        attrs.push_back(a);
                }
            }
            // periodic_write параметр всегда должен быть доступен для записи в HOMEd,
            // даже если ещё нет readings.
            for (const auto &p : cfg.opentherm_parameters) {
                if (!p.periodic_write) continue;
                if (std::find(attrs.begin(), attrs.end(), p.name) == attrs.end())
                    attrs.push_back(p.name);
                if (p.format == "bytes" || p.format == "flags") {
                    if (std::find(attrs.begin(), attrs.end(), p.name + "_high") == attrs.end())
                        attrs.push_back(p.name + "_high");
                    if (std::find(attrs.begin(), attrs.end(), p.name + "_low") == attrs.end())
                        attrs.push_back(p.name + "_low");
                }
            }
        }
        if (data_map && !(cfg.driver == "opentherm" && cfg.type == "OPENTHERM")) {
            for (const auto &kv : *data_map) {
                if (std::find(attrs.begin(), attrs.end(), kv.first) == attrs.end())
                    attrs.push_back(kv.first);
            }
        }
        if (text_data_map && !(cfg.driver == "opentherm" && cfg.type == "OPENTHERM")) {
            for (const auto &kv : *text_data_map) {
                if (std::find(attrs.begin(), attrs.end(), kv.first) == attrs.end())
                    attrs.push_back(kv.first);
            }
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
            const char *type = expose_type(cfg, attr);
            const bool toggle = strcmp(type, "toggle") == 0;
            const bool thermostat_cfg = is_thermostat(cfg);
            const bool use_switch_index = toggle && !thermostat_cfg && !is_ot_status_attribute(attr);
            const unsigned int switch_index = use_switch_index ? ++endpoint_index : 0;
            std::string name = use_switch_index ? "switch_" + std::to_string(switch_index) : title;
            std::string binding_name = use_switch_index ? "status_" + std::to_string(switch_index) : name;

            cJSON_AddItemToArray(exposes, cJSON_CreateString(name.c_str()));

            const bool is_number = strcmp(type, "number") == 0;

            cJSON *opt = cJSON_CreateObject();
            cJSON_AddStringToObject(opt, "title", title.c_str());
            cJSON_AddStringToObject(opt, "type", type);
            if (is_number) {
                double num_min = cfg.min, num_max = cfg.max, num_step = cfg.step;
                if (is_rgb_led(cfg) && attr == "level") {
                    num_min = 0; num_max = 100; num_step = 1;
                }
                if (thermostat_cfg) {
                    thermostat_attr_limits(cfg, attr, num_min, num_max, num_step);
                }
                if (const auto *p = ot_writable(cfg, attr)) {
                    if (p->format == "f8.8") { num_min = -128; num_max = 32767.0 / 256; num_step = 1.0 / 256; }
                    else if (p->format == "s16") { num_min = -32768; num_max = 32767; num_step = 1; }
                    else { num_min = 0; num_max = 65535; num_step = 1; }
                }
                cJSON_AddNumberToObject(opt, "min", num_min);
                cJSON_AddNumberToObject(opt, "max", num_max);
                if (num_step > 0)
                    cJSON_AddNumberToObject(opt, "step", num_step);
            } else if (!textual) {
                std::string unit = infer_unit(attr, cfg.units);
                if (!unit.empty()) cJSON_AddStringToObject(opt, "unit", unit.c_str());
            }
            if (numeric && !is_number && strcmp(type, "toggle") != 0 && strcmp(type, "binary") != 0) {
                const auto precision = cfg.precision.find(attr);
                cJSON_AddNumberToObject(opt, "round",
                    precision == cfg.precision.end() ? SensorConfig::default_precision : precision->second);
            }
            if (thermostat_cfg && is_number && strcmp(type, "toggle") != 0 && strcmp(type, "binary") != 0) {
                const auto precision = cfg.precision.find(attr);
                cJSON_AddNumberToObject(opt, "round",
                    precision == cfg.precision.end() ? SensorConfig::default_precision : precision->second);
            }
            if (!textual && !is_number && strcmp(type, "toggle") != 0 && strcmp(type, "binary") != 0) {
                std::string cls = expose_class(attr);
                if (!cls.empty()) cJSON_AddStringToObject(opt, "class", cls.c_str());
            }
            if (strcmp(type, "sensor") == 0 && numeric)
                cJSON_AddStringToObject(opt, "state", "measurement");
            cJSON_AddItemToObject(options, name.c_str(), opt);

            cJSON *bind = cJSON_CreateObject();
            cJSON_AddStringToObject(bind, "inTopic", s_fd_topic.c_str());

            /* telemetry_key совпадает с ключом, который публикуется в /fd/:
               status_N для toggle/binary, ID для одноатрибутных сенсоров,
               ID-attr для многоатрибутных сенсоров. */
            std::string telemetry_key = binding_name;

            std::string in_pattern, out_pattern;
            if (strcmp(type, "toggle") == 0 || strcmp(type, "binary") == 0) {
                in_pattern = "{{ on if json." + telemetry_key + " == on else off }}";
                out_pattern = "{\"" + telemetry_key + "\":\"{{ on if value == on else off }}\"}";
            } else if (is_number) {
                in_pattern = "{{ json." + telemetry_key + " }}";
                out_pattern = "{\"" + telemetry_key + "\":{{ value }}}";
            } else {
                in_pattern = "{{ json." + telemetry_key + " }}";
                out_pattern = "{{ value }}";
            }
            cJSON_AddStringToObject(bind, "inPattern", in_pattern.c_str());

            bool controllable = (cfg.driver == "builtin" && cfg.type == "PIN") ||
                                is_rgb_led(cfg) ||
                                (cfg.driver == "virtual" && cfg.type == "SWITCH") ||
                                (cfg.driver == "virtual" && cfg.type == "INPUT");
            if (thermostat_cfg && thermostat_attr_controllable(cfg, attr))
                controllable = true;
            if (ot_writable(cfg, attr)) controllable = true;
            if (ot_status_flag_writable(cfg, attr)) controllable = true;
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
    /* bindings больше не включаем в MQTT-сообщение (требование перехода на custom). */
    cJSON_Delete(bindings);
    cJSON_AddStringToObject(data, "availabilityTopic", "");
    cJSON_AddStringToObject(data, "availabilityPattern", "");

    cJSON_AddItemToObject(root, "data", data);

    char *str = cJSON_PrintUnformatted(root);
    if (str) {
        ESP_LOGI(TAG, "publish layout to %s", s_homed_cmd_topic.c_str());
        mqtt_manager_publish(s_homed_cmd_topic, str);
        cJSON_free(str);
        s_layout_pending = false;
    } else {
        ESP_LOGW(TAG, "layout JSON serialization failed; will retry");
        s_layout_pending = true;
    }
    cJSON_Delete(root);
}

void homed_discovery_publish_telemetry(
    const std::map<std::string, SensorDataMap> &polled) {
    ensure_topics();
    if (!mqtt_connected()) return;
    if (!s_manager) return;

    SensorManager::DiscoverySnapshot snapshot;
    if (!s_manager->discoverySnapshot(snapshot)) {
        ESP_LOGW(TAG, "telemetry snapshot allocation failed; skipping publish");
        return;
    }
    const auto &configs = snapshot.configs;
    const auto &readings = snapshot.readings;
    const auto &text_readings = snapshot.text_readings;

    track_text_layout(configs, text_readings);

    cJSON *root = cJSON_CreateObject();
    if (!root) { ESP_LOGW(TAG, "telemetry JSON allocation failed; skipping publish"); return; }
    bool has_data = false;
    bool polled_has_data = false;
    std::map<std::string, bool> gpio_state_updates;

    unsigned int endpoint_index = 0;  /* общий индекс управляемых endpoint'ов: switch_N и light[_N] */

    for (const auto &cfg : configs) {
        if (!cfg.homed_discovery) continue;
        const bool rgb_led = is_rgb_led(cfg);
        const bool switch_like = !rgb_led && is_switch_like(cfg);
        auto it = readings.find(cfg.id);
        if (it == readings.end()) continue;
        const bool was_polled = polled.find(cfg.id) != polled.end();

        const SensorDataMap &data_map = it->second;
        auto text_it = text_readings.find(cfg.id);
        const bool has_text = text_it != text_readings.end();

        if (switch_like) {
            const unsigned int slot = ++endpoint_index;
            bool state_on = false;
            auto sit = data_map.find("state");
            if (sit != data_map.end()) {
                state_on = sit->second != 0.0f;
            } else if (has_text) {
                auto tsit = text_it->second.find("state");
                if (tsit != text_it->second.end())
                    state_on = string_to_bool(tsit->second);
            }
            std::string key = "status_" + std::to_string(slot);
            cJSON_AddStringToObject(root, key.c_str(), state_on ? "on" : "off");
            has_data = true;
            if (was_polled) polled_has_data = true;
            continue;
        }

        if (rgb_led) {
            const unsigned int slot = ++endpoint_index;
            const std::string state_key = rgb_telemetry_key("status", slot);
            const std::string level_key = rgb_telemetry_key("level", slot);
            const std::string color_key = rgb_telemetry_key("color", slot);

            auto sit = data_map.find("state");
            if (sit != data_map.end()) {
                cJSON_AddStringToObject(root, state_key.c_str(), sit->second != 0.0f ? "on" : "off");
                has_data = true;
                if (was_polled) polled_has_data = true;
            }

            auto lit = data_map.find("level");
            if (lit != data_map.end()) {
                cJSON_AddNumberToObject(root, level_key.c_str(),
                    s_manager->roundForTelemetry(cfg.id, "level", lit->second));
                has_data = true;
                if (was_polled) polled_has_data = true;
            }

            auto r = data_map.find("red"), g = data_map.find("green"), b = data_map.find("blue");
            if (r != data_map.end() && g != data_map.end() && b != data_map.end()) {
                cJSON *color = cJSON_CreateArray();
                if (color) {
                    cJSON_AddItemToArray(color, cJSON_CreateNumber(r->second));
                    cJSON_AddItemToArray(color, cJSON_CreateNumber(g->second));
                    cJSON_AddItemToArray(color, cJSON_CreateNumber(b->second));
                    cJSON_AddItemToObject(root, color_key.c_str(), color);
                    has_data = true;
                    if (was_polled) polled_has_data = true;
                }
            }
            continue;
        }

        /* Собираем единый список атрибутов: numeric + text.
           Для OpenTherm применяем тот же фильтр, что и на дашборде web-UI. */
        std::vector<std::string> attrs;
        std::set<std::string> periodicNames;
        if (cfg.driver == "opentherm" && cfg.type == "OPENTHERM") {
            for (const auto &p : cfg.opentherm_parameters)
                if (p.periodic_write) periodicNames.insert(p.name);
        }
        for (const auto &kv : data_map) {
            const std::string &a = kv.first;
            if (cfg.driver == "opentherm" && cfg.type == "OPENTHERM") {
                if (a.ends_with("_valid")) continue;
                if ((a.ends_with("_raw") || a.ends_with("_status")) &&
                    periodicNames.count(a.substr(0, a.find_last_of('_')))) continue;
            }
            attrs.push_back(a);
        }
        if (has_text) {
            for (const auto &kv : text_it->second) {
                const std::string &a = kv.first;
                if (cfg.driver == "opentherm" && cfg.type == "OPENTHERM") {
                    if (a.ends_with("_valid")) continue;
                    if ((a.ends_with("_raw") || a.ends_with("_status")) &&
                        periodicNames.count(a.substr(0, a.find_last_of('_')))) continue;
                }
                if (std::find(attrs.begin(), attrs.end(), a) == attrs.end())
                    attrs.push_back(a);
            }
        }
        if (is_rgb_led(cfg))
            attrs = {};  /* RGB LED обрабатывается отдельно до этого места */
        if (cfg.driver == "opentherm" && cfg.type == "OPENTHERM") {
            static const char *OT_FORCED_ATTRS[] = {
                "online", "ot-ch-active", "ot-dhw-active", "ot-flame",
                "ot-oem-fault-code", "ot-fault-text"
            };
            for (const char *a : OT_FORCED_ATTRS)
                if (std::find(attrs.begin(), attrs.end(), a) == attrs.end())
                    attrs.push_back(a);
            for (const auto &p : cfg.opentherm_parameters)
                if (p.periodic_write &&
                    std::find(attrs.begin(), attrs.end(), p.name) == attrs.end())
                    attrs.push_back(p.name);
        }

        /* Виртуальный INPUT без числового value: значение берём из virtual_state как единственный атрибут */
        if (cfg.driver == "virtual" && cfg.type == "INPUT" && attrs.empty()) {
            std::string raw;
            if (virtual_state_get(cfg.id, raw) && !raw.empty()) {
                attrs.push_back("value");
            }
        }

        if (attrs.empty()) continue;

        const bool multi = attrs.size() > 1 ||
            (cfg.driver == "opentherm" && cfg.type == "OPENTHERM" &&
             (!cfg.opentherm_parameters.empty() || cfg.opentherm_status_visible));

        for (const auto &attr : attrs) {
            std::string key = multi ? cfg.id + "-" + attr : cfg.id;

            auto vit = data_map.find(attr);
            if (vit != data_map.end()) {
                if (cfg.driver == "builtin" && cfg.type == "GPIO_IN" && attr == "state") {
                    const bool state_on = vit->second != 0.0f;
                    bool changed = false;
                    {
                        std::lock_guard<std::mutex> lock(s_gpio_state_mutex);
                        auto previous = s_gpio_published_states.find(cfg.id);
                        changed = previous == s_gpio_published_states.end() || previous->second != state_on;
                    }
                    if (!changed) continue;
                    gpio_state_updates[cfg.id] = state_on;
                }
                if (cfg.driver == "opentherm" && cfg.type == "OPENTHERM" && is_ot_status_attribute(attr)) {
                    cJSON_AddStringToObject(root, key.c_str(), vit->second != 0.0f ? "on" : "off");
                } else {
                    cJSON_AddNumberToObject(root, key.c_str(),
                        s_manager->roundForTelemetry(cfg.id, attr, vit->second));
                }
                has_data = true;
                if (was_polled) polled_has_data = true;
                continue;
            }

            if (has_text) {
                auto tit = text_it->second.find(attr);
                if (tit != text_it->second.end()) {
                    cJSON_AddStringToObject(root, key.c_str(), tit->second.c_str());
                    has_data = true;
                    if (was_polled) polled_has_data = true;
                    continue;
                }
            }

            if (attr == "value" && cfg.driver == "virtual" && cfg.type == "INPUT") {
                std::string raw;
                if (virtual_state_get(cfg.id, raw)) {
                    char *end = nullptr;
                    double numeric = strtod(raw.c_str(), &end);
                    if (!raw.empty() && end && end != raw.c_str() && *end == '\0' && std::isfinite(numeric))
                        cJSON_AddNumberToObject(root, key.c_str(), numeric);
                    else
                        cJSON_AddStringToObject(root, key.c_str(), raw.c_str());
                    has_data = true;
                    if (was_polled) polled_has_data = true;
                }
            }
        }
    }

    if (has_data && polled_has_data) {
        char *str = cJSON_PrintUnformatted(root);
        if (str) {
            if (mqtt_manager_publish(s_fd_topic, str) == ESP_OK && !gpio_state_updates.empty()) {
                std::lock_guard<std::mutex> lock(s_gpio_state_mutex);
                for (const auto &state : gpio_state_updates)
                    s_gpio_published_states[state.first] = state.second;
            }
            cJSON_free(str);
        }
    }
    cJSON_Delete(root);
}

/* Проверяет, включён ли у сенсора флаг homed_discovery. */
static bool sensor_homed_enabled(const std::string &sensor_id) {
    if (!s_manager) return false;
    for (const auto &cfg : s_manager->configs()) {
        if (cfg.id == sensor_id) return cfg.homed_discovery;
    }
    return false;
}

/* Вспомогательная функция: публикует объект RGB LED с правильными ключами
   status[_N]/level[_N]/color[_N] в /fd/custom/<device>. */
static void publish_rgb_telemetry(const SensorConfig &cfg,
                                   const SensorDataMap &data_map,
                                   const SensorTextDataMap *text_data_map) {
    if (!mqtt_connected()) return;
    const auto configs = s_manager ? s_manager->configs() : std::vector<SensorConfig>{};
    const unsigned int slot = controllable_slot(configs, cfg.id);
    const std::string state_key = rgb_telemetry_key("status", slot);
    const std::string level_key = rgb_telemetry_key("level", slot);
    const std::string color_key = rgb_telemetry_key("color", slot);

    cJSON *root = cJSON_CreateObject();
    if (!root) return;

    auto sit = data_map.find("state");
    if (sit != data_map.end()) {
        cJSON_AddStringToObject(root, state_key.c_str(), sit->second != 0.0f ? "on" : "off");
    }

    auto lit = data_map.find("level");
    if (lit != data_map.end()) {
        cJSON_AddNumberToObject(root, level_key.c_str(),
            s_manager ? s_manager->roundForTelemetry(cfg.id, "level", lit->second) : lit->second);
    }

    auto r = data_map.find("red"), g = data_map.find("green"), b = data_map.find("blue");
    if (r != data_map.end() && g != data_map.end() && b != data_map.end()) {
        cJSON *color = cJSON_CreateArray();
        if (color) {
            cJSON_AddItemToArray(color, cJSON_CreateNumber(r->second));
            cJSON_AddItemToArray(color, cJSON_CreateNumber(g->second));
            cJSON_AddItemToArray(color, cJSON_CreateNumber(b->second));
            cJSON_AddItemToObject(root, color_key.c_str(), color);
        }
    }

    char *str = cJSON_PrintUnformatted(root);
    cJSON_Delete(root);
    if (str) {
        mqtt_manager_publish(s_fd_topic, str);
        cJSON_free(str);
    }
}

/* Публикация одного значения в топик /fd/.
   Используется, когда значение изменилось из web-UI или Lua, чтобы HOMEd
   получил обновление немедленно, не дожидаясь следующего цикла опроса. */
void homed_discovery_publish_single_value(
    const std::string &sensor_id, const std::string &attr, double value) {
    ensure_topics();
    if (!mqtt_connected()) return;
    if (!sensor_homed_enabled(sensor_id)) return;

    SensorConfig cfg;
    if (s_manager) {
        for (const auto &c : s_manager->configs()) {
            if (c.id == sensor_id) { cfg = c; break; }
        }
    }
    if (is_rgb_led(cfg)) {
        SensorDataMap data;
        auto readings = s_manager ? s_manager->latestReadings() : std::map<std::string, SensorDataMap>{};
        auto it = readings.find(sensor_id);
        if (it != readings.end()) data = it->second;
        data[attr] = (float)value;
        publish_rgb_telemetry(cfg, data, nullptr);
        return;
    }

    std::string key = attr.empty() ? sensor_id : sensor_id + "-" + attr;
    cJSON *root = cJSON_CreateObject();
    if (!root) return;
    if (s_manager)
        cJSON_AddNumberToObject(root, key.c_str(), s_manager->roundForTelemetry(sensor_id, attr, value));
    else
        cJSON_AddNumberToObject(root, key.c_str(), value);
    char *str = cJSON_PrintUnformatted(root);
    cJSON_Delete(root);
    if (str) {
        mqtt_manager_publish(s_fd_topic, str);
        cJSON_free(str);
    }
}

void homed_discovery_publish_single_value(
    const std::string &sensor_id, const std::string &attr, const std::string &value) {
    ensure_topics();
    if (!mqtt_connected()) return;
    if (!sensor_homed_enabled(sensor_id)) return;

    SensorConfig cfg;
    if (s_manager) {
        for (const auto &c : s_manager->configs()) {
            if (c.id == sensor_id) { cfg = c; break; }
        }
    }
    if (is_rgb_led(cfg) && attr == "state") {
        SensorDataMap data;
        auto readings = s_manager ? s_manager->latestReadings() : std::map<std::string, SensorDataMap>{};
        auto it = readings.find(sensor_id);
        if (it != readings.end()) data = it->second;
        data["state"] = (float)string_to_bool(value);
        publish_rgb_telemetry(cfg, data, nullptr);
        return;
    }

    std::string key = attr.empty() ? sensor_id : sensor_id + "-" + attr;
    cJSON *root = cJSON_CreateObject();
    if (!root) return;
    char *end = nullptr;
    double numeric = strtod(value.c_str(), &end);
    if (!value.empty() && end && end != value.c_str() && *end == '\0' && std::isfinite(numeric))
        cJSON_AddNumberToObject(root, key.c_str(), s_manager ? s_manager->roundForTelemetry(sensor_id, attr, numeric) : numeric);
    else
        cJSON_AddStringToObject(root, key.c_str(), value.c_str());
    char *str = cJSON_PrintUnformatted(root);
    cJSON_Delete(root);
    if (str) {
        mqtt_manager_publish(s_fd_topic, str);
        cJSON_free(str);
    }
}

void homed_discovery_publish_availability(bool online, bool retain) {
    ensure_topics();
    mqtt_manager_publish(s_state_topic, online ? "{\"status\":\"online\"}" : "{\"status\":\"offline\"}", retain);
}

void homed_discovery_handle_mqtt(const std::string &topic, const std::string &payload,
                                 bool retained, bool duplicate, bool complete) {
    ensure_topics();
    if (topic != s_td_topic) return;
    if (!complete) {
        ESP_LOGW(TAG, "fragmented HOMEd command rejected");
        return;
    }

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

        /* Все управляемые endpoint'ы (switch/PIN + RGB LED) имеют единый 1-based slot
           в порядке конфигурации. От него зависят MQTT-ключи:
           switch_N  -> status_N;  light[_N] -> status[_N]/level[_N]/color[_N]. */
        unsigned int target_slot = 0;
        bool rgb_command = false;

        if (!cfg && (key == "light" || key.rfind("light_", 0) == 0)) {
            target_slot = (key == "light") ? 1 :
                static_cast<unsigned int>(std::atoi(key.substr(6).c_str()));
            attr = "state";
            rgb_command = true;
            for (const auto &c : configs) {
                if (!c.homed_discovery) continue;
                if (is_switch_like(c) || is_rgb_led(c)) {
                    if (--target_slot == 0) {
                        if (is_rgb_led(c)) cfg = &c;
                        break;
                    }
                }
            }
        }

        if (!cfg && (key == "status" || key.rfind("status_", 0) == 0)) {
            target_slot = (key == "status") ? 1 :
                static_cast<unsigned int>(std::atoi(key.substr(7).c_str()));
            for (const auto &c : configs) {
                if (!c.homed_discovery) continue;
                if (is_switch_like(c) || is_rgb_led(c)) {
                    if (--target_slot == 0) {
                        cfg = &c;
                        attr = "state";
                        rgb_command = is_rgb_led(c);
                        break;
                    }
                }
            }
        }

        if (!cfg && (key == "level" || key.rfind("level_", 0) == 0 ||
                     key == "color" || key.rfind("color_", 0) == 0)) {
            size_t base_len = (key.rfind("level_", 0) == 0 || key.rfind("color_", 0) == 0) ? 6 : 5;
            bool is_level = key.rfind("level", 0) == 0;
            target_slot = (key == "level" || key == "color") ? 1 :
                static_cast<unsigned int>(std::atoi(key.substr(base_len).c_str()));
            attr = is_level ? "level" : "color";
            rgb_command = true;
            for (const auto &c : configs) {
                if (!c.homed_discovery) continue;
                if (is_switch_like(c) || is_rgb_led(c)) {
                    if (--target_slot == 0) {
                        if (is_rgb_led(c)) cfg = &c;
                        break;
                    }
                }
            }
        }

        if (!cfg) continue;

        const bool controllable =
            (cfg->driver == "builtin" && cfg->type == "PIN") ||
            (cfg->driver == "virtual" && cfg->type == "SWITCH") ||
            rgb_command;
        const bool virtual_input = cfg->driver == "virtual" && cfg->type == "INPUT";
        const bool thermostat = cfg->driver == "virtual" &&
                              (cfg->type == "THERMOSTAT_H" || cfg->type == "THERMOSTAT_W" ||
                               cfg->type == "THERMOSTAT_PID");
        const OpenThermParameterConfig *ot = ot_writable(*cfg, attr);
        int ot_status_bit = -1;
        const bool ot_status = ot_status_flag_writable(*cfg, attr, &ot_status_bit);
        if (!controllable && !virtual_input && !thermostat && !ot && !ot_status) continue;

        cJSON *value_item = item;
        if (!ot && cJSON_IsObject(item)) {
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
        const bool rgb_color_array = cfg->driver == "rgb" && cfg->type == "RGB_LED" &&
                                     attr == "color" && cJSON_IsArray(value_item);
        if (!ot && !ot_status && (!value_item || cJSON_IsNull(value_item) ||
                    cJSON_IsObject(value_item) || (cJSON_IsArray(value_item) && !rgb_color_array)))
            continue;

        if (ot) {
            if (retained || duplicate) {
                OtPending rejected{cfg->id, ot->name, 0};
                const char *reason = retained ? "retained_rejected" : "duplicate_rejected";
                if (publish_ot_result(rejected, reason, true, nullptr) != ESP_OK)
                    ESP_LOGW(TAG, "failed to publish OpenTherm rejection for %s", cfg->id.c_str());
                ESP_LOGW(TAG, "OpenTherm write %s/%s: %s", cfg->id.c_str(), ot->name.c_str(), reason);
                continue;
            }
            if (ot->periodic_write) {
                double actual = 0;
                std::string error = "invalid_value";
                bool updated = cJSON_IsNumber(value_item) &&
                    const_cast<SensorManager *>(s_manager)->setOpenThermParameter(
                        cfg->id, ot->name, value_item->valuedouble, actual, error);
                OtPending result{cfg->id, ot->name, 0};
                if (publish_ot_result(result, updated ? "updated" : error.c_str(), true, nullptr) != ESP_OK)
                    ESP_LOGW(TAG, "failed to publish OpenTherm update status for %s", cfg->id.c_str());
                continue;
            }
            uint16_t data = 0;
            bool valid = cJSON_IsNumber(value_item) && std::isfinite(value_item->valuedouble);
            double value = valid ? value_item->valuedouble : 0;
            if (valid && ot->format == "f8.8") valid = ot_encode_f88(value, &data);
            else if (valid && ot->format == "s16") {
                valid = value >= -32768 && value <= 32767 && std::floor(value) == value;
                if (valid) data = (uint16_t)(int32_t)value;
            } else if (valid) {
                valid = value >= 0 && value <= 65535 && std::floor(value) == value;
                if (valid) data = (uint16_t)value;
            }
            uint32_t ticket = 0;
            std::string error = "invalid_value";
            bool queued = false;
            {
                std::lock_guard<std::mutex> lock(s_ot_pending_mutex);
                if (s_ot_pending.size() >= OT_COMMAND_QUEUE_CAPACITY) error = "results_full";
                else if (valid) {
                    queued = const_cast<SensorManager *>(s_manager)->openThermRequest(
                        cfg->id, OT_WRITE_DATA, ot->id, data, ticket, error);
                    if (queued) s_ot_pending.push_back({cfg->id, ot->name, ticket});
                }
            }
            OtPending pending{cfg->id, ot->name, ticket};
            if (publish_ot_result(pending, queued ? "queued" : error.c_str(), !queued, nullptr) != ESP_OK)
                ESP_LOGW(TAG, "failed to publish OpenTherm queue status for %s", cfg->id.c_str());
            if (!queued) ESP_LOGW(TAG, "OpenTherm write %s/%s rejected: %s", cfg->id.c_str(), ot->name.c_str(), error.c_str());
            continue;
        }

        if (ot_status) {
            bool value = false;
            if (cJSON_IsBool(value_item)) {
                value = cJSON_IsTrue(value_item);
            } else if (cJSON_IsNumber(value_item)) {
                value = value_item->valuedouble != 0;
            } else if (cJSON_IsString(value_item)) {
                const char *str = value_item->valuestring ? value_item->valuestring : "";
                value = (strcmp(str, "on") == 0 || strcmp(str, "true") == 0 || strcmp(str, "1") == 0);
            }
            uint32_t ticket = 0;
            std::string error;
            bool ok = const_cast<SensorManager *>(s_manager)->openThermStatus(cfg->id, static_cast<unsigned int>(ot_status_bit), value, ticket, error);
            if (ok) {
                ESP_LOGI(TAG, "OpenTherm status flag %s/%s set to %d", cfg->id.c_str(), attr.c_str(), value ? 1 : 0);
                homed_discovery_publish_single_value(cfg->id, attr, value ? "on" : "off");
            } else {
                ESP_LOGW(TAG, "OpenTherm status flag %s/%s failed: %s", cfg->id.c_str(), attr.c_str(), error.c_str());
            }
            continue;
        }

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
            /* setVirtualInput() вызывает notifyChanged(), который публикует телеметрию в /fd/ */
            continue;
        }

        if (thermostat) {
            if (!s_manager) continue;
            bool running_set = false, running = false;
            bool curve_set = false; float curve = 0;
            bool factor_set = false; float factor = 0;
            bool target_set = false; float target = 0;
            bool hysteresis_set = false; float hysteresis = 0;
            bool pid_setpoint_set = false; float pid_setpoint = 0;
            bool pid_kp_set = false; float pid_kp = 0;
            bool pid_ki_set = false; float pid_ki = 0;
            bool pid_kd_set = false; float pid_kd = 0;

            /* HOMEd отправляет команды в виде {"sensor_id-attr": value},
               поэтому используем уже разобранный value_item и атрибут attr. */
            if (value_item) {
                if (attr == "running") {
                    running_set = true;
                    running = cJSON_IsTrue(value_item) || (cJSON_IsNumber(value_item) && value_item->valuedouble != 0);
                } else if (attr == "target") {
                    if (cfg->type == "THERMOSTAT_PID") {
                        if (cJSON_IsNumber(value_item) && std::isfinite(value_item->valuedouble)) {
                            pid_setpoint_set = true; pid_setpoint = (float)value_item->valuedouble;
                        }
                    } else if (cJSON_IsNumber(value_item)) { target_set = true; target = (float)value_item->valuedouble; }
                    else if (cJSON_IsString(value_item)) {
                        char *end = nullptr;
                        double d = strtod(value_item->valuestring, &end);
                        if (!value_item->valuestring || !*value_item->valuestring || end == value_item->valuestring || *end != '\0' || !std::isfinite(d)) {
                            target_set = false;
                        } else { target_set = true; target = (float)d; }
                    }
                } else if (attr == "hysteresis") {
                    if (cJSON_IsNumber(value_item)) { hysteresis_set = true; hysteresis = (float)value_item->valuedouble; }
                } else if (attr == "curve") {
                    if (cJSON_IsNumber(value_item)) { curve_set = true; curve = (float)value_item->valuedouble; }
                } else if (attr == "factor") {
                    if (cJSON_IsNumber(value_item)) { factor_set = true; factor = (float)value_item->valuedouble; }
                } else if (attr == "setpoint") {
                    if (cJSON_IsNumber(value_item) && std::isfinite(value_item->valuedouble)) {
                        pid_setpoint_set = true; pid_setpoint = (float)value_item->valuedouble;
                    }
                } else if (attr == "kp") {
                    if (cJSON_IsNumber(value_item) && std::isfinite(value_item->valuedouble)) {
                        pid_kp_set = true; pid_kp = (float)value_item->valuedouble;
                    }
                } else if (attr == "ki") {
                    if (cJSON_IsNumber(value_item) && std::isfinite(value_item->valuedouble)) {
                        pid_ki_set = true; pid_ki = (float)value_item->valuedouble;
                    }
                } else if (attr == "kd") {
                    if (cJSON_IsNumber(value_item) && std::isfinite(value_item->valuedouble)) {
                        pid_kd_set = true; pid_kd = (float)value_item->valuedouble;
                    }
                }
            }

            /* Также поддерживаем объектный формат {"target":21.5,"running":true}
               и HOMEd-совместимые поля targetTemperature/systemMode. */
            if (cJSON_IsObject(item)) {
                cJSON *v = cJSON_GetObjectItem(item, "running");
                if (cJSON_IsBool(v) || cJSON_IsNumber(v)) {
                    running_set = true;
                    running = cJSON_IsTrue(v) || (cJSON_IsNumber(v) && v->valuedouble != 0);
                }
                v = cJSON_GetObjectItem(item, "systemMode");
                if (cJSON_IsString(v)) {
                    running_set = true;
                    running = strcmp(v->valuestring, "off") != 0;
                }
                v = cJSON_GetObjectItem(item, "target");
                if (cJSON_IsNumber(v)) { target_set = true; target = (float)v->valuedouble; }
                v = cJSON_GetObjectItem(item, "targetTemperature");
                if (cJSON_IsNumber(v)) {
                    if (cfg->type == "THERMOSTAT_PID") {
                        pid_setpoint_set = true;
                        pid_setpoint = (float)v->valuedouble;
                    } else {
                        target_set = true;
                        target = (float)v->valuedouble;
                        if (cfg->type == "THERMOSTAT_W" && !cfg->setpoint_id.empty() && s_virtual_input_cb) {
                            char buffer[40];
                            snprintf(buffer, sizeof(buffer), "%.10g", v->valuedouble);
                            s_virtual_input_cb(cfg->setpoint_id, buffer);
                        }
                    }
                }
                v = cJSON_GetObjectItem(item, "hysteresis");
                if (cJSON_IsNumber(v)) { hysteresis_set = true; hysteresis = (float)v->valuedouble; }
                v = cJSON_GetObjectItem(item, "curve");
                if (cJSON_IsNumber(v)) { curve_set = true; curve = (float)v->valuedouble; }
                v = cJSON_GetObjectItem(item, "factor");
                if (cJSON_IsNumber(v)) { factor_set = true; factor = (float)v->valuedouble; }
                if (cfg->type == "THERMOSTAT_PID") {
                    v = cJSON_GetObjectItem(item, "setpoint");
                    if (cJSON_IsNumber(v) && std::isfinite(v->valuedouble)) {
                        pid_setpoint_set = true; pid_setpoint = (float)v->valuedouble;
                    }
                    v = cJSON_GetObjectItem(item, "kp");
                    if (cJSON_IsNumber(v) && std::isfinite(v->valuedouble)) {
                        pid_kp_set = true; pid_kp = (float)v->valuedouble;
                    }
                    v = cJSON_GetObjectItem(item, "ki");
                    if (cJSON_IsNumber(v) && std::isfinite(v->valuedouble)) {
                        pid_ki_set = true; pid_ki = (float)v->valuedouble;
                    }
                    v = cJSON_GetObjectItem(item, "kd");
                    if (cJSON_IsNumber(v) && std::isfinite(v->valuedouble)) {
                        pid_kd_set = true; pid_kd = (float)v->valuedouble;
                    }
                    v = cJSON_GetObjectItem(item, "target");
                    if (!pid_setpoint_set && cJSON_IsNumber(v) && std::isfinite(v->valuedouble)) {
                        pid_setpoint_set = true; pid_setpoint = (float)v->valuedouble;
                    }
                }
            }

            if (cfg->type == "THERMOSTAT_PID") {
                if (!running_set && !pid_setpoint_set && !pid_kp_set && !pid_ki_set && !pid_kd_set)
                    continue;
                if (!const_cast<SensorManager*>(s_manager)->setPidThermostatRuntime(
                    cfg->id, running_set, running,
                    pid_setpoint_set, pid_setpoint,
                    pid_kp_set, pid_kp,
                    pid_ki_set, pid_ki,
                    pid_kd_set, pid_kd,
                    false, false, false, 0)) {
                    ESP_LOGW(TAG, "failed to update PID thermostat %s from MQTT", cfg->id.c_str());
                }
            } else if (cfg->type == "THERMOSTAT_W") {
                const_cast<SensorManager*>(s_manager)->setWeatherThermostatRuntime(cfg->id, running_set, running, curve_set, curve, factor_set, factor);
            } else {
                const_cast<SensorManager*>(s_manager)->setThermostatRuntime(cfg->id, running_set, running, target_set, target, hysteresis_set, hysteresis);
            }
            /* Runtime setters вызывают notifyChanged(), который публикует телеметрию в /fd/. */
            continue;
        }

        if (rgb_command) {
            bool ok = false;
            if (attr == "state") {
                bool power = false;
                if (cJSON_IsBool(value_item)) power = cJSON_IsTrue(value_item);
                else if (cJSON_IsNumber(value_item)) power = value_item->valuedouble != 0;
                else if (cJSON_IsString(value_item)) {
                    const char *str = value_item->valuestring ? value_item->valuestring : "";
                    power = (strcmp(str, "on") == 0 || strcmp(str, "true") == 0 || strcmp(str, "1") == 0);
                }
                ok = const_cast<SensorManager *>(s_manager)->setRgbControl(
                    cfg->id, true, power, false, 0, false, 0, 0, 0);
            } else if (attr == "level" && cJSON_IsNumber(value_item) && std::isfinite(value_item->valuedouble)) {
                ok = const_cast<SensorManager *>(s_manager)->setRgbControl(
                    cfg->id, false, false, true, (float)value_item->valuedouble,
                    false, 0, 0, 0);
            } else if (attr == "color") {
                unsigned r = 0, g = 0, b = 0;
                if (cJSON_IsArray(value_item) && cJSON_GetArraySize(value_item) == 3) {
                    cJSON *rv = cJSON_GetArrayItem(value_item, 0);
                    cJSON *gv = cJSON_GetArrayItem(value_item, 1);
                    cJSON *bv = cJSON_GetArrayItem(value_item, 2);
                    if (cJSON_IsNumber(rv) && cJSON_IsNumber(gv) && cJSON_IsNumber(bv) &&
                        rv->valuedouble >= 0 && rv->valuedouble <= 255 &&
                        gv->valuedouble >= 0 && gv->valuedouble <= 255 &&
                        bv->valuedouble >= 0 && bv->valuedouble <= 255) {
                        r = (unsigned)rv->valueint; g = (unsigned)gv->valueint; b = (unsigned)bv->valueint;
                        ok = true;
                    }
                } else if (cJSON_IsString(value_item)) {
                    const char *hex = value_item->valuestring;
                    ok = strlen(hex) == 7 && hex[0] == '#' && sscanf(hex + 1, "%2x%2x%2x", &r, &g, &b) == 3;
                }
                if (ok) ok = const_cast<SensorManager *>(s_manager)->setRgbControl(
                    cfg->id, false, false, false, 0, true,
                    (uint8_t)r, (uint8_t)g, (uint8_t)b);
            }
            if (!ok) ESP_LOGW(TAG, "failed to update RGB LED %s/%s", cfg->id.c_str(), attr.c_str());
           // else ESP_LOGI(TAG, "RGB LED %s/%s updated from MQTT", cfg->id.c_str(), attr.c_str());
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
        /* setControl() вызывает notifyChanged(), который публикует телеметрию в /fd/ */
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

    // Р”РµС‚РµРєС‚РёСЂСѓРµРј РїРµСЂРµС…РѕРґ disconnected -> connected (РІРєР»СЋС‡Р°СЏ РїРµСЂРµРїРѕРґРєР»СЋС‡РµРЅРёРµ)
    bool just_connected = connected && !s_mqtt_was_connected;

    if (connected) {
        if (!s_subscribed) {
            esp_err_t err = mqtt_manager_subscribe(s_td_topic);
            if (err == ESP_OK) {
                s_subscribed = true;
                /* РџСЂРё РїРѕРґРєР»СЋС‡РµРЅРёРё/РїРµСЂРµРїРѕРґРєР»СЋС‡РµРЅРёРё MQTT РїСѓР±Р»РёРєСѓРµРј online СЃ retain=1 */
                homed_discovery_publish_availability(true, true);
            } else {
                ESP_LOGW(TAG, "failed to subscribe to %s: %s", s_td_topic.c_str(), esp_err_to_name(err));
            }
        } else if (just_connected) {
            // РЈР¶Рµ РїРѕРґРїРёСЃР°РЅС‹, РЅРѕ СЌС‚Рѕ РїРµСЂРµРїРѕРґРєР»СЋС‡РµРЅРёРµ вЂ” РїСѓР±Р»РёРєСѓРµРј online СЃ retain=1
            homed_discovery_publish_availability(true, true);
        }
        if (s_layout_pending) homed_discovery_publish_layout();
        publish_ot_pending();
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
        // РџРµСЂРёРѕРґРёС‡РµСЃРєР°СЏ РїСѓР±Р»РёРєР°С†РёСЏ online РЈР‘Р РђРќРђ вЂ” РїСѓР±Р»РёРєСѓРµРј С‚РѕР»СЊРєРѕ layout РµСЃР»Рё РЅСѓР¶РЅРѕ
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
    {
        std::lock_guard<std::mutex> lock(s_gpio_state_mutex);
        s_gpio_published_states.clear();
    }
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

#include "app_config.h"
#include "config_store.h"
#include "data_recorder.h"
#include "homed_discovery.h"
#include "http_api.h"
#include "local_automation.h"
#include "lua_runtime.h"
#include "mqtt_manager.h"
#include "sensor_manager.h"
#include "opentherm_state.h"
#include "storage_littlefs.h"
#include "storage_nvs.h"
#include "time_sync.h"
#include "virtual_state.h"
#include "web_console.h"
#include "wifi_manager.h"

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <ctime>

static const char *TAG = "app_main";

extern "C" void app_main(void)
{
    /* Захват esp_log с самого старта: serial-лог зеркалится в web-консоль браузера */
    ESP_ERROR_CHECK(web_console_init());
    ESP_ERROR_CHECK(storage_littlefs_init());
    ESP_ERROR_CHECK(storage_nvs_init());
    /* Значения виртуальных элементов (INPUT/SWITCH) из NVS — до manager.init():
       переключатели восстанавливают сохранённое состояние */
    ESP_ERROR_CHECK(virtual_state_init());
    /* Часовой пояс из NVS — до старта Lua: date_str()/os.date() сразу дают локальное время */
    config_store_apply_timezone();
    /* SNTP: обработчик IP_EVENT_STA_GOT_IP должен быть зарегистрирован до старта Wi-Fi —
       время синхронизируется автоматически сразу после подключения STA */
    ESP_ERROR_CHECK(time_sync_init());

    static SensorManager manager;
    /* Lua-среда стартует до manager.init(): регистрация скриптов
       адаптеров уходит в очередь Lua-задачи. */
    ESP_ERROR_CHECK(lua_runtime_init(&manager));

    SensorSystemConfig sensors_cfg;
    bool has_ot_state = true;
    esp_err_t state_err = opentherm_state_has_records(has_ot_state);
    if (state_err != ESP_OK) {
        has_ot_state = true;
        ESP_LOGE(TAG, "cannot inspect OpenTherm state: %s", esp_err_to_name(state_err));
    }
    bool used_defaults = false;
    bool sensors_loaded = config_store_load_sensors(sensors_cfg, has_ot_state, &used_defaults) == ESP_OK;
    if (!sensors_loaded) {
        ESP_LOGW(TAG, "failed to load sensors, using defaults");
    }
    /* Согласовать значения виртуальных элементов с конфигурацией: сохраняются
       только элементы с persist=true (переключатель «Сохранять состояние») */
    virtual_state_sync(sensors_cfg.sensors);

    if (!manager.init(sensors_cfg)) {
        ESP_LOGE(TAG, "sensor manager init failed");
        if (sensors_loaded && !used_defaults) manager.deferOpenThermApply();
    } else if (sensors_loaded && !used_defaults) {
        std::string error;
        if (!manager.syncOpenThermState(error))
            ESP_LOGE(TAG, "OpenTherm state cleanup deferred: %s", error.c_str());
    }

    if (data_recorder_init(&manager) != ESP_OK) {
        ESP_LOGW(TAG, "data recorder init failed");
    }

    static LocalAutomation automation;
    MqttConfig mqtt_cfg;
    config_store_load_mqtt(mqtt_cfg);
    WifiConfig wifi_cfg;
    config_store_load_wifi(wifi_cfg);
    std::string host = wifi_cfg.hostname;
    if (host.empty() || host == "SensorHUB") {
        std::string mac = mqtt_manager_effective_client_id();
        host = "SensorHUB_" + mac.substr(std::max(0, (int)mac.size() - 6));
    }
    automation.init(host, mqtt_cfg.topic_prefix,
        [](const std::string &topic, const std::string &payload, bool retain) {
            mqtt_manager_publish(topic, payload, retain);
        },
        [](const std::string &topic) {
            return mqtt_manager_subscribe(topic);
        },
        [](const std::string &id, const std::string &property, const AutomationValue &value) {
            if (property == "ot-status-heating" || property == "ot-status-hot-water") {
                uint32_t ticket = 0;
                std::string error;
                const unsigned int bit = property == "ot-status-heating" ? 0u : 1u;
                const bool enabled = value.type == AutomationValue::Bool
                    ? value.b : value.asNumber() != 0.0;
                return manager.openThermStatus(id, bit, enabled, ticket, error);
            }
            // OpenTherm параметры с periodic_write (например, CHset)
            for (const auto &cfg : manager.config().sensors) {
                if (cfg.id != id || cfg.driver != "opentherm" || cfg.type != "OPENTHERM")
                    continue;
                if (!cfg.opentherm_write_enabled)
                    continue;
                for (const auto &p : cfg.opentherm_parameters) {
                    if (p.name == property && p.id != 0 && p.periodic_write) {
                        double actual = 0.0;
                        std::string error;
                        return manager.setOpenThermParameter(id, property, value.asNumber(), actual, error);
                    }
                }
            }
            if (value.type == AutomationValue::String && manager.setVirtualInput(id, value.asString()))
                return true;
            return manager.setControl(id, value.type == AutomationValue::Bool
                ? (value.b ? 1 : 0)
                : (value.asNumber() != 0 ? 1 : 0));
        },
        [](const std::string &id) -> AutomationValue {
            auto r = manager.latestReadings();
            auto it = r.find(id);
            if (it != r.end() && !it->second.empty())
                return AutomationValue((double)it->second.begin()->second);
            return AutomationValue();
        },
        [](const std::string &id,
           bool running_set, bool running,
           bool target_set, float target,
           bool hysteresis_set, float hysteresis,
           bool curve_set, float curve,
           bool factor_set, float factor,
           bool pid_running_set, bool pid_running,
           bool pid_setpoint_set, float pid_setpoint,
           bool pid_kp_set, float pid_kp,
           bool pid_ki_set, float pid_ki,
           bool pid_kd_set, float pid_kd,
           bool pid_tuner_set, bool pid_tuner,
           bool pid_tuner_type_set, int pid_tuner_type) {
            if (pid_running_set || pid_setpoint_set || pid_kp_set || pid_ki_set || pid_kd_set ||
                pid_tuner_set || pid_tuner_type_set) {
                return manager.setPidThermostatRuntime(id, pid_running_set, pid_running,
                                                       pid_setpoint_set, pid_setpoint,
                                                       pid_kp_set, pid_kp,
                                                       pid_ki_set, pid_ki,
                                                       pid_kd_set, pid_kd,
                                                       pid_tuner_set, pid_tuner,
                                                       pid_tuner_type_set, pid_tuner_type);
            }
            if (curve_set || factor_set) {
                return manager.setWeatherThermostatRuntime(id, running_set, running,
                                                           curve_set, curve,
                                                           factor_set, factor);
            }
            return manager.setThermostatRuntime(id, running_set, running,
                                                target_set, target,
                                                hysteresis_set, hysteresis);
        }
    );
    sensor_manager_set_automation(&automation);
    http_api_set_automation(&automation);

    ESP_ERROR_CHECK(http_api_start(&manager));  /* регистрирует события сети до старта Wi-Fi */

    ESP_ERROR_CHECK(wifi_manager_init());
    if (mqtt_manager_init() != ESP_OK) ESP_LOGW(TAG, "MQTT is disabled or failed to start");

    /* HOMEd Discovery: публикация устройства и сенсоров в HOMEd-sensorhub. */
    homed_discovery_init(&manager);
    homed_discovery_set_control_callback([](const std::string &id, int value) {
        return manager.setControl(id, value);
    });
    homed_discovery_set_virtual_input_callback([](const std::string &id, const std::string &value) {
        return manager.setVirtualInput(id, value);
    });
    mqtt_manager_set_message_callback([] (const std::string &topic, const std::string &payload,
                                          bool retained, bool duplicate, bool complete) {
        automation.onMqttMessage(topic, payload);
        homed_discovery_handle_mqtt(topic, payload, retained, duplicate, complete);
        lua_runtime_on_mqtt_message(topic, payload);
    });

    sensor_manager_start_polling(&manager, homed_discovery_publish_telemetry);
    automation.onStartup();

    ESP_LOGI(TAG, "Sensor hub started");
    std::time_t lastAutomationTick = 0;
    for (;;) {
        const std::time_t now = std::time(nullptr);
        if (now >= 1577836800 && now != lastAutomationTick) {
            std::tm localTime{};
            if (localtime_r(&now, &localTime)) {
                automation.onSecondTick(localTime.tm_hour, localTime.tm_min, localTime.tm_sec);
                lastAutomationTick = now;
            }
        }
        vTaskDelay(pdMS_TO_TICKS(100));
    }
}

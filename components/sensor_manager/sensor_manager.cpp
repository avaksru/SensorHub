#include "sensor_manager.h"
#include "local_automation.h"
#include "mqtt_manager.h"
#include "weather_thermostat.h"
#include "thermostat_hysteresis.h"
#include "virtual_thermostat_pid.h"
#include "adapter_esp_iot_bme280.h"
#include "adapter_esp_iot_aht20.h"
#include "adapter_esp_iot_sht3x.h"
#include "adapter_scd4x.h"
#include "adapter_sht4x.h"
#include "adapter_jhm1200.h"
#include "adapter_esp_iot_ntc.h"
#include "adapter_builtin_esp_temp.h"
#include "adapter_builtin_adc.h"
#include "adapter_builtin_pin.h"
#include "adapter_builtin_gpio_in.h"
#include "adapter_ds18b20.h"
#include "adapter_lua.h"
#include "adapter_virtual.h"
#include "adapter_opentherm.h"
#include "adapter_rgb_led.h"
#include "opentherm_state.h"
#include "virtual_state.h"
#include "app_config.h"
#include "adc_shared.h"
#include "onewire_shared.h"
#include "bus_i2c.h"
#include "gpio_map.h"
#include "rgb_led.h"
#include "driver/gpio.h"
#include "config_store.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "lua_runtime.h"
#include "cJSON.h"

#include <cstdio>
#include <cstdlib>
#include <cmath>
#include <cfloat>
#include <memory>
#include <mutex>
#include <algorithm>
#include <set>

static const char *TAG = "sensor_manager";

static void save_rgb_state(const std::string &id, bool persist, const SensorDataMap &data) {
    if (!persist) return;
    auto value = [&data](const char *key, float fallback) {
        auto it = data.find(key);
        return it == data.end() ? fallback : it->second;
    };
    cJSON *saved = cJSON_CreateObject();
    if (!saved) return;
    cJSON_AddBoolToObject(saved, "power", value("state", 0) != 0);
    cJSON_AddNumberToObject(saved, "brightness", value("level", 100));
    cJSON_AddNumberToObject(saved, "red", value("red", 255));
    cJSON_AddNumberToObject(saved, "green", value("green", 255));
    cJSON_AddNumberToObject(saved, "blue", value("blue", 255));
    char *json = cJSON_PrintUnformatted(saved);
    cJSON_Delete(saved);
    if (!json) return;
    virtual_state_set(id, json, true);
    cJSON_free(json);
}

/* Такт цикла опроса, мс: с этой частотой проверяется, истёк ли период
   (poll_interval_ms) каждого датчика. Точность соблюдения периода — до 500 мс. */

static LocalAutomation *s_automation = nullptr;

void sensor_manager_set_automation(LocalAutomation *automation) {
    s_automation = automation;
}

#define POLL_TICK_MS 500

bool sensor_manager_validate_opentherm(const SensorSystemConfig &cfg, std::string &error) {
    const auto available = gpio_map_available();
    for (size_t i = 0; i < cfg.sensors.size(); ++i) {
        const auto &ot = cfg.sensors[i];
        if (ot.driver != "opentherm" || ot.type != "OPENTHERM") continue;
        const int rx = ot.opentherm_rx_gpio, tx = ot.opentherm_tx_gpio;
        if (rx == tx || !GPIO_IS_VALID_GPIO(rx) || !GPIO_IS_VALID_OUTPUT_GPIO(tx) ||
            std::find(available.begin(), available.end(), rx) == available.end() ||
            std::find(available.begin(), available.end(), tx) == available.end() ||
            rgb_led_owns_gpio(rx) || rgb_led_owns_gpio(tx)) {
            error = ot.id + ": invalid or unavailable OpenTherm GPIO";
            return false;
        }
        for (size_t j = 0; j < cfg.sensors.size(); ++j) {
            if (i == j) continue;
            const auto &other = cfg.sensors[j];
            if (ot.id == other.id) {
                error = ot.id + ": duplicate sensor ID";
                return false;
            }
            bool conflicts = false;
            if (other.driver == "opentherm" && other.type == "OPENTHERM") {
                conflicts = other.opentherm_rx_gpio == rx || other.opentherm_rx_gpio == tx ||
                            other.opentherm_tx_gpio == rx || other.opentherm_tx_gpio == tx;
            } else if (other.driver == "onewire" ||
                       (other.driver == "builtin" && other.type != "ESP_TEMP") ||
                       (other.driver == "esp_iot" && other.type == "NTC")) {
                conflicts = other.gpio == rx || other.gpio == tx;
            } else if ((other.driver == "esp_iot" && other.type != "NTC") ||
                       other.driver == "jhm1200") {
                conflicts = other.sda_gpio == rx || other.sda_gpio == tx ||
                            other.scl_gpio == rx || other.scl_gpio == tx;
            } else if (other.driver == "rgb" && other.type == "RGB_LED") {
                conflicts = other.rgb_mode == "pwm"
                    ? (other.rgb_r_gpio == rx || other.rgb_r_gpio == tx ||
                       other.rgb_g_gpio == rx || other.rgb_g_gpio == tx ||
                       other.rgb_b_gpio == rx || other.rgb_b_gpio == tx)
                    : (other.gpio == rx || other.gpio == tx);
            }
            if (conflicts) {
                error = ot.id + ": GPIO conflicts with " + other.id;
                return false;
            }
        }
    }
    return true;
}

static bool validate_rgb_led_pins(const SensorSystemConfig &cfg, std::string &error) {
    std::set<int> used;
    const auto available = gpio_map_available();
    for (const auto &sensor : cfg.sensors) {
        if (sensor.driver != "rgb" || sensor.type != "RGB_LED") continue;
        if ((sensor.rgb_mode != "pwm" && sensor.rgb_mode != "ws2812") ||
            sensor.rgb_count < 1 || sensor.rgb_count > RGB_LED_MAX_COUNT ||
            !std::isfinite(sensor.rgb_brightness) || sensor.rgb_brightness < 0 || sensor.rgb_brightness > 100) {
            error = sensor.id + ": invalid RGB configuration";
            return false;
        }
        const int pin_count = sensor.rgb_mode == "pwm" ? 3 : 1;
        const int actual[3] = {sensor.rgb_mode == "pwm" ? sensor.rgb_r_gpio : sensor.gpio,
                               sensor.rgb_mode == "pwm" ? sensor.rgb_g_gpio : -1,
                               sensor.rgb_mode == "pwm" ? sensor.rgb_b_gpio : -1};
        for (int i = 0; i < pin_count; ++i) {
            const int pin = actual[i];
            if (!GPIO_IS_VALID_OUTPUT_GPIO(pin) ||
                std::find(available.begin(), available.end(), pin) == available.end()) {
                error = sensor.id + ": invalid RGB GPIO";
                return false;
            }
            if (!used.insert(pin).second) {
                error = sensor.id + ": RGB GPIO conflicts with another RGB LED";
                return false;
            }
        }
    }
    return true;
}

static std::unique_ptr<GenericSensor> createSensor(const SensorConfig &cfg) {
    if (cfg.driver == "opentherm" && cfg.type == "OPENTHERM")
        return std::make_unique<OpenThermAdapter>();
    if (cfg.driver == "esp_iot") {
        if (cfg.type == "BME280") return std::make_unique<EspIotBme280Adapter>();
        if (cfg.type == "AHT20")  return std::make_unique<EspIotAht20Adapter>();
        if (cfg.type == "SHT3x")  return std::make_unique<EspIotSht3xAdapter>();
        /* Sensirion SCD40/SCD41 — один протокол, адаптер общий */
        if (cfg.type == "SCD40" || cfg.type == "SCD41")
            return std::make_unique<Scd4xAdapter>();
        /* Sensirion SHT40/SHT41/SHT43 — один протокол */
        if (cfg.type == "SHT4x")  return std::make_unique<Sht4xAdapter>();
        if (cfg.type == "JHM1200") return std::make_unique<Jhm1200Adapter>();
        if (cfg.type == "NTC")    return std::make_unique<EspIotNtcAdapter>();
    }
    if (cfg.driver == "jhm1200") {
        if (cfg.type == "JHM1200") return std::make_unique<Jhm1200Adapter>();
    }
    if (cfg.driver == "builtin") {
        if (cfg.type == "ESP_TEMP") return std::make_unique<BuiltinEspTempAdapter>();
        if (cfg.type == "ADC")      return std::make_unique<BuiltinAdcAdapter>();
        if (cfg.type == "PIN")      return std::make_unique<BuiltinPinAdapter>();   /* управление выходом */
        if (cfg.type == "GPIO_IN")  return std::make_unique<BuiltinGpioInAdapter>();/* чтение входа */
    }
    if (cfg.driver == "rgb" && cfg.type == "RGB_LED")
        return std::make_unique<RgbLedAdapter>();
    if (cfg.driver == "onewire") {
        if (cfg.type == "DS18B20") return std::make_unique<Ds18b20Adapter>();
    }
    if (cfg.driver == "lua") {
        if (cfg.type == "SCRIPT") return std::make_unique<LuaSensorAdapter>();
    }
    if (cfg.driver == "virtual") {
        /* Виртуальные элементы без GPIO: INPUT — поле ввода (переменная
           для Lua-скриптов), SWITCH — программный переключатель,
           THERMOSTAT_H — термостат с гистерезисом. */

    if (cfg.driver == "virtual") {
        /* Виртуальные элементы без GPIO: INPUT — поле ввода (переменная
           для Lua-скриптов), SWITCH — программный переключатель,
           THERMOSTAT_H — термостат с гистерезисом. */ 
        if (cfg.type == "INPUT")  return std::make_unique<VirtualInputAdapter>();
        if (cfg.type == "SWITCH") return std::make_unique<VirtualSwitchAdapter>();
        if (cfg.type == "THERMOSTAT_H") return std::make_unique<VirtualThermostatAdapter>();
        if (cfg.type == "THERMOSTAT_PID") return std::make_unique<VirtualThermostatPidAdapter>();
    }

        if (cfg.type == "INPUT")  return std::make_unique<VirtualInputAdapter>();
        if (cfg.type == "SWITCH") return std::make_unique<VirtualSwitchAdapter>();
        if (cfg.type == "THERMOSTAT_H") return std::make_unique<VirtualThermostatAdapter>();
        if (cfg.type == "THERMOSTAT_W") return std::make_unique<VirtualWeatherThermostatAdapter>();
    }
    ESP_LOGW(TAG, "unsupported sensor driver/type: %s/%s", cfg.driver.c_str(), cfg.type.c_str());
    return nullptr;
}

bool SensorManager::init(const SensorSystemConfig &cfg) {
    return reload(cfg);
}

void SensorManager::deferOpenThermApply() {
    std::lock_guard<std::recursive_mutex> lock(mtx_);
    ot_apply_pending_ = true;
    ot_state_pending_ = true;
}

bool SensorManager::needsOpenThermApply() const {
    std::lock_guard<std::recursive_mutex> lock(mtx_);
    return ot_apply_pending_;
}

bool SensorManager::syncOpenThermState(std::string &error) {
    std::lock_guard<std::recursive_mutex> lock(mtx_);
    ot_state_pending_ = true;
    for (const auto &cfg : cfg_.sensors) {
        if (cfg.driver != "opentherm" || cfg.type != "OPENTHERM") continue;
        bool ready = false;
        for (const auto &sensor : sensors_) {
            if (sensor->id() == cfg.id && sensor->isInitialized()) {
                ready = true;
                break;
            }
        }
        if (!ready) {
            ot_apply_pending_ = true;
            error = "sensor_not_initialized: " + cfg.id;
            return false;
        }
    }
    ot_apply_pending_ = false;
    esp_err_t err = opentherm_state_sync(cfg_.sensors);
    if (err != ESP_OK) {
        error = std::string("opentherm_state_sync: ") + esp_err_to_name(err);
        ESP_LOGE(TAG, "%s", error.c_str());
        return false;
    }
    ot_state_pending_ = false;
    return true;
}

bool SensorManager::finishPendingOpenThermState(std::string &error) {
    {
        std::lock_guard<std::recursive_mutex> lock(mtx_);
        if (!ot_state_pending_ || ot_apply_pending_) return true;
    }
    return syncOpenThermState(error);
}

SensorManager::~SensorManager() {
    std::lock_guard<std::mutex> reload_lock(reload_mutex_);
    std::vector<std::unique_ptr<GenericSensor>> old_sensors;
    {
        std::lock_guard<std::recursive_mutex> lock(mtx_);
        for (auto &sensor : sensors_) sensor->shutdown();
        old_sensors.swap(sensors_);
    }
    old_sensors.clear();
}

bool SensorManager::reload(const SensorSystemConfig &cfg) {
    const auto available_gpios = gpio_map_available();
    const auto valid_rgb_gpio = [&available_gpios](int pin) {
        return GPIO_IS_VALID_OUTPUT_GPIO(pin) &&
               std::find(available_gpios.begin(), available_gpios.end(), pin) != available_gpios.end();
    };
    for (const auto &sc : cfg.sensors) {
        if (sc.driver != "rgb" || sc.type != "RGB_LED") continue;
        if ((sc.rgb_mode != "pwm" && sc.rgb_mode != "ws2812") ||
            sc.rgb_count < 1 || sc.rgb_count > RGB_LED_MAX_COUNT ||
            !std::isfinite(sc.rgb_brightness) || sc.rgb_brightness < 0 || sc.rgb_brightness > 100 ||
            (sc.rgb_mode == "ws2812" && !valid_rgb_gpio(sc.gpio)) ||
            (sc.rgb_mode == "pwm" && (!valid_rgb_gpio(sc.rgb_r_gpio) || !valid_rgb_gpio(sc.rgb_g_gpio) || !valid_rgb_gpio(sc.rgb_b_gpio) ||
                                      sc.rgb_r_gpio == sc.rgb_g_gpio || sc.rgb_r_gpio == sc.rgb_b_gpio || sc.rgb_g_gpio == sc.rgb_b_gpio))) {
            ESP_LOGE(TAG, "invalid RGB LED configuration for %s", sc.id.c_str());
            return false;
        }
    }
    std::string error;
    if (!validate_rgb_led_pins(cfg, error)) {
        ESP_LOGE(TAG, "sensor configuration: %s", error.c_str());
        return false;
    }
    if (!sensor_manager_validate_opentherm(cfg, error)) {
        ESP_LOGE(TAG, "sensor configuration: %s", error.c_str());
        return false;
    }
    std::lock_guard<std::mutex> reload_lock(reload_mutex_);
    std::vector<std::unique_ptr<GenericSensor>> old_sensors;
    {
        std::lock_guard<std::recursive_mutex> lock(mtx_);
        for (auto &sensor : sensors_) sensor->shutdown();
        old_sensors.swap(sensors_);
        latest_.clear();
        latest_text_.clear();
        last_poll_ms_.clear();          /* новый список датчиков — расписание заново */
    }

    old_sensors.clear();

    std::lock_guard<std::recursive_mutex> lock(mtx_);
    cfg_ = cfg;
    /* Сброс шин выполняем до создания новых датчиков. Если на физически
       неподключённой шине i2c_del_master_bus вернул ошибку деинициализации пинов,
       bus_i2c_reset() теперь игнорирует её и очищает запись; новая шина будет
       создана при первом init() датчика. */
    bus_i2c_reset();
    adc_shared_reset();
    onewire_shared_reset();
    for (const auto &sc : cfg.sensors) {
        auto sensor = createSensor(sc);
        if (!sensor) continue;
        /* Добавляем датчик в список в любом случае, даже если init() не прошёл.
           poll() будет повторять инициализацию по расписанию — это позволяет
           "подхватить" датчики вроде SCD4x, которые сразу после прошивки
           не отвечают, но оживают через несколько секунд. */
        sensors_.push_back(std::move(sensor));
        if (!sensors_.back()->init(sc)) {
            ESP_LOGW(TAG, "failed to init sensor %s, will retry on poll", sc.id.c_str());
        }
    }
    /* Callbacks для виртуальных термостатов: чтение температуры из кэша
       latest_ и управление выходом через setControl. Устанавливаем здесь,
       чтобы адаптер мог использовать их на первом же poll(). */
    virtual_thermostat_set_callbacks(
        [this](const std::string &sensor_id, const std::string &sensor_attr, float &out) -> bool {
            auto it = latest_.find(sensor_id);
            if (it == latest_.end()) return false;
            if (!sensor_attr.empty()) {
                auto ait = it->second.find(sensor_attr);
                if (ait != it->second.end()) {
                    out = ait->second;
                    return std::isfinite(out);
                }
                return false;
            }
            static const char *attrs[] = {"temperature", "temp", "t", "value"};
            for (const char *attr : attrs) {
                auto ait = it->second.find(attr);
                if (ait != it->second.end()) {
                    out = ait->second;
                    return std::isfinite(out);
                }
            }
            return false;
        },
        [this](const std::string &actuator_id, const std::string &actuator_attr, int value) -> bool {
            if (actuator_attr == "ot-status-heating" || actuator_attr == "ot-status-hot-water") {
                uint32_t ticket = 0;
                std::string error;
                const unsigned int bit = actuator_attr == "ot-status-heating" ? 0u : 1u;
                return openThermStatus(actuator_id, bit, value != 0, ticket, error);
            }
            return setControl(actuator_id, value);
        }
    );

    /* Callbacks для THERMOSTAT_PID: та же структура чтения/управления,
       SensorManager уже хранит latest_ кэш температур для всех сенсоров. */ 
    virtual_pid_set_callbacks(
        [this](const std::string &sensor_id, const std::string &sensor_attr, float &out) -> bool {
            auto it = latest_.find(sensor_id);
            if (it == latest_.end()) return false;
            if (!sensor_attr.empty()) {
                auto ait = it->second.find(sensor_attr);
                if (ait != it->second.end()) {
                    out = ait->second;
                    return std::isfinite(out);
                }
                return false;
            }
            static const char *attrs[] = {"temperature", "temp", "t", "value"};
            for (const char *attr : attrs) {
                auto ait = it->second.find(attr);
                if (ait != it->second.end()) {
                    out = ait->second;
                    return std::isfinite(out);
                }
            }
            return false;
        },
        [this](const std::string &actuator_id, int value) -> bool {
            return setControl(actuator_id, value);
        },
        [this](const std::string &actuator_id, int value) -> bool {
            return setControlTransient(actuator_id, value);
        },
        [this](const std::string &actuator_id, const std::function<bool()> &should_turn_off) -> bool {
            std::lock_guard<std::recursive_mutex> callback_lock(mtx_);
            for (auto &sensor : sensors_) {
                if (sensor->id() != actuator_id || !sensor->isControllable()) continue;
                if (!should_turn_off()) return true;
                if (!sensor->setControlTransient(0)) return false;
                latest_[actuator_id]["state"] = 0.0f;
                notifyChanged(actuator_id);
                return true;
            }
            return false;
        }
    );
    for (const auto &sensor_cfg : cfg.sensors) {
        if (sensor_cfg.driver == "virtual" && sensor_cfg.type == "THERMOSTAT_PID" &&
            !sensor_cfg.actuator_id.empty() &&
            !setControlTransient(sensor_cfg.actuator_id, 0)) {
            ESP_LOGW(TAG, "не удалось безопасно выключить PID-актуатор %s",
                     sensor_cfg.actuator_id.c_str());
        }
    }
    VirtualWeatherThermostatAdapter::setReadCallback(
        [this](const std::string &sensor_id, const std::string &sensor_attr, float &out) -> bool {
            auto it = latest_.find(sensor_id);
            if (it == latest_.end()) return false;
            if (!sensor_attr.empty()) {
                auto ait = it->second.find(sensor_attr);
                if (ait != it->second.end()) {
                    out = ait->second;
                    return std::isfinite(out);
                }
                return false;
            }
            static const char *attrs[] = {"temperature", "temp", "t", "value"};
            for (const char *attr : attrs) {
                auto ait = it->second.find(attr);
                if (ait != it->second.end()) {
                    out = ait->second;
                    return std::isfinite(out);
                }
            }
            return false;
        }
    );
    return true;
}

/* Общий код опроса: readAll() — все датчики принудительно, pollDue() —
   только те, у кого истёк их poll_interval_ms. */
bool SensorManager::applySingleSensorDelta(const SensorSystemConfig &cfg,
                                           const std::string &id, bool added) {
    std::string error;
    if (!validate_rgb_led_pins(cfg, error) || !sensor_manager_validate_opentherm(cfg, error)) {
        ESP_LOGE(TAG, "sensor configuration: %s", error.c_str());
        return false;
    }

    std::lock_guard<std::mutex> reload_lock(reload_mutex_);
    std::unique_ptr<GenericSensor> removed;
    {
        std::lock_guard<std::recursive_mutex> lock(mtx_);
        auto sensor_it = std::find_if(sensors_.begin(), sensors_.end(),
            [&id](const std::unique_ptr<GenericSensor> &sensor) {
                return sensor->id() == id;
            });

        if (added) {
            if (sensor_it != sensors_.end()) return false;
            auto cfg_it = std::find_if(cfg.sensors.begin(), cfg.sensors.end(),
                [&id](const SensorConfig &sensor_cfg) { return sensor_cfg.id == id; });
            if (cfg_it == cfg.sensors.end()) return false;

            auto sensor = createSensor(*cfg_it);
            if (!sensor) return false;
            ESP_LOGI(TAG, "adding sensor %s without reloading existing sensors", id.c_str());
            cfg_ = cfg;
            sensors_.push_back(std::move(sensor));
            if (!sensors_.back()->init(*cfg_it)) {
                ESP_LOGW(TAG, "failed to init sensor %s, will retry on poll", id.c_str());
            }
        } else {
            if (sensor_it == sensors_.end()) return false;
            ESP_LOGI(TAG, "removing sensor %s without reloading existing sensors", id.c_str());
            (*sensor_it)->shutdown();
            removed = std::move(*sensor_it);
            sensors_.erase(sensor_it);
            cfg_ = cfg;
            latest_.erase(id);
            latest_text_.erase(id);
            last_poll_ms_.erase(id);
        }
    }

    if (removed) removed->waitForShutdown();
    return true;
}

bool SensorManager::poll(std::map<std::string, SensorDataMap> &out, bool only_due) const {
    {
        std::lock_guard<std::recursive_mutex> lock(mtx_);
        out.clear();
        /* Монотонное время в мс (esp_timer): не зависит от тиков и их переполнения */
        const int64_t now_ms = esp_timer_get_time() / 1000;
        for (const auto &s : sensors_) {
            /* Период опроса датчика из его конфигурации (poll_interval_ms);
               0 — опрашивать на каждом такте цикла */
            uint32_t interval = s->intervalMs();
            if (interval == 0) interval = POLL_TICK_MS;

            const auto lp = last_poll_ms_.find(s->id());
            const bool first = (lp == last_poll_ms_.end());
            const int64_t elapsed = first ? 0 : (now_ms - lp->second);
            if (only_due && !first && elapsed < (int64_t)interval)
                continue;               /* период не истёк — берём предыдущее значение из кэша */

            /* Датчик никогда не инициализировался — пробуем снова по расписанию.
               Это позволяет "оживить" SCD4x после программной перезагрузки,
               когда датчик не отвечает первые несколько секунд. */
            if (!s->isInitialized()) {
                const SensorConfig *scfg = nullptr;
                for (const auto &sc : cfg_.sensors) {
                    if (sc.id == s->id()) { scfg = &sc; break; }
                }
                if (!scfg) continue;

                if (!s->init(*scfg)) {
                    /* Сдвигаем расписание: повторная попытка через interval,
                       чтобы не спамить шину и лог на каждом такте. */
                    last_poll_ms_[s->id()] = now_ms;
                    continue;
                }
                ESP_LOGI(TAG, "sensor %s initialized on retry", s->id().c_str());
                last_poll_ms_.erase(s->id());   /* сразу попробуем опросить */
            }

            SensorDataMap data;
            SensorTextDataMap text_data;
            /* Сбой чтения не двигает расписание: кэш не трогаем, повтор — на
               следующем такте (свои повторы/диагностику ведёт сами адаптеры) */
            bool has_data = s->readData(data);
            bool has_text = s->readTextData(text_data);
            if (!has_data && !has_text) continue;

            out[s->id()] = data;
            latest_[s->id()] = data;
            if (has_text && !text_data.empty()) latest_text_[s->id()] = text_data;
            else latest_text_.erase(s->id());
            for (const auto &sc : cfg_.sensors) {
                if (sc.id == s->id() && sc.driver == "rgb" && sc.type == "RGB_LED") {
                    save_rgb_state(sc.id, sc.persist, data);
                    break;
                }
            }
            last_poll_ms_[s->id()] = now_ms;
        }
    }

    /* Callbacks can access SensorManager; invoke them after releasing mtx_. */
    if (s_automation) {
        for (const auto &[sensorId, data] : out) {
            for (const auto &kv : data) {
                s_automation->onSensorUpdate(sensorId, kv.first, AutomationValue((double)kv.second));
            }
        }
    }
    return true;
}

bool SensorManager::readAll(std::map<std::string, SensorDataMap> &out) const {
    return poll(out, false);
}

bool SensorManager::pollDue(std::map<std::string, SensorDataMap> &out) const {
    return poll(out, true);
}

bool SensorManager::setControl(const std::string &id, int value) {
    std::lock_guard<std::recursive_mutex> lock(mtx_);
    for (auto &s : sensors_) {
        if (s->id() != id || !s->isControllable()) continue;
        if (!s->setControl(value)) return false;
        /* сразу отражаем в кэше — телеметрия покажет состояние мгновенно */
        latest_[id]["state"] = (float)(value ? 1 : 0);
        for (const auto &cfg : cfg_.sensors) {
            if (cfg.id == id && cfg.driver == "rgb" && cfg.type == "RGB_LED") {
                auto rgb = static_cast<RgbLedAdapter *>(s.get());
                SensorDataMap state;
                rgb->readData(state);
                save_rgb_state(id, cfg.persist, state);
                break;
            }
        }
        notifyChanged(id);
        return true;
    }
    return false;
}

bool SensorManager::setRgbControl(const std::string &id, bool powerSet, bool power,
                                  bool brightnessSet, float brightness,
                                  bool colorSet, uint8_t red, uint8_t green, uint8_t blue) {
    std::lock_guard<std::recursive_mutex> lock(mtx_);
    bool configured = false;
    bool persist = false;
    for (const auto &cfg : cfg_.sensors) {
        if (cfg.id == id && cfg.driver == "rgb" && cfg.type == "RGB_LED") {
            configured = true;
            persist = cfg.persist;
            break;
        }
    }
    if (!configured) return false;
    for (auto &sensor : sensors_) {
        if (sensor->id() != id) continue;
        auto rgb = static_cast<RgbLedAdapter *>(sensor.get());
        if (!rgb->setRgbControl(powerSet, power, brightnessSet, brightness,
                                colorSet, red, green, blue)) return false;
        SensorDataMap data;
        SensorTextDataMap text;
        rgb->readData(data);
        rgb->readTextData(text);
        latest_[id] = data;
        latest_text_[id] = text;
        save_rgb_state(id, persist, data);
        notifyChanged(id);
        return true;
    }
    return false;
}

bool SensorManager::openThermRequest(const std::string &sensor_id, unsigned int type,
                                    unsigned int id, unsigned int data, uint32_t &ticket,
                                    std::string &error) {
    std::lock_guard<std::recursive_mutex> lock(mtx_);
    for (const auto &sensor : sensors_) {
        if (sensor->id() != sensor_id) continue;
        return sensor->requestRaw(type, id, data, ticket, error);
    }
    error = "not_found";
    return false;
}

bool SensorManager::openThermResult(const std::string &sensor_id, uint32_t ticket,
                                   RawCommandResult &result, bool consume) {
    std::lock_guard<std::recursive_mutex> lock(mtx_);
    for (const auto &sensor : sensors_) {
        if (sensor->id() != sensor_id) continue;
        if (!sensor->rawCommandResult(ticket, result, consume)) return false;
        if (!consume && result.complete && ((result.request >> 28) & 7u) == 0 &&
            ((result.request >> 16) & 0xffu) == 0) {
            SensorDataMap data;
            if (sensor->readData(data)) {
                latest_[sensor_id] = std::move(data);
                notifyChanged(sensor_id);
            }
        }
        return true;
    }
    return false;
}

bool SensorManager::openThermStatus(const std::string &sensor_id, unsigned int bit, bool value,
                                    uint32_t &ticket, std::string &error) {
    std::lock_guard<std::recursive_mutex> lock(mtx_);
    for (const auto &sensor : sensors_) {
        if (sensor->id() == sensor_id)
            return sensor->requestOpenThermStatus(bit, value, ticket, error);
    }
    error = "not_found";
    return false;
}

bool SensorManager::setOpenThermParameter(const std::string &sensor_id, const std::string &attribute,
                                          double value, double &actual, std::string &error) {
    std::lock_guard<std::recursive_mutex> lock(mtx_);
    for (const auto &sensor : sensors_) {
        if (sensor->id() != sensor_id) continue;
        if (!sensor->setOpenThermParameter(attribute, value, actual, error)) return false;
        SensorDataMap data;
        if (sensor->readData(data)) {
            latest_[sensor_id] = std::move(data);
            SensorTextDataMap text;
            if (sensor->readTextData(text) && !text.empty()) latest_text_[sensor_id] = std::move(text);
            else latest_text_.erase(sensor_id);
            notifyChanged(sensor_id);
        }
        return true;
    }
    error = "not_found";
    return false;
}

bool SensorManager::openThermClearResults(const std::string &sensor_id, size_t &count) {
    std::lock_guard<std::recursive_mutex> lock(mtx_);
    for (const auto &cfg : cfg_.sensors) {
        if (cfg.id != sensor_id || cfg.driver != "opentherm" || cfg.type != "OPENTHERM")
            continue;
        for (const auto &sensor : sensors_) {
            if (sensor->id() == sensor_id) {
                count = sensor->clearRawCommandResults();
                return true;
            }
        }
        break;
    }
    return false;
}

bool SensorManager::setControlTransient(const std::string &id, int value) {
    std::lock_guard<std::recursive_mutex> lock(mtx_);
    for (auto &sensor : sensors_) {
        if (sensor->id() != id || !sensor->isControllable()) continue;
        if (!sensor->setControlTransient(value)) return false;
        latest_[id]["state"] = (float)(value ? 1 : 0);
        notifyChanged(id);
        return true;
    }
    return false;
}

bool SensorManager::setVirtualInput(const std::string &id, const std::string &value) {
    std::lock_guard<std::recursive_mutex> lock(mtx_);
    const SensorConfig *cfg = nullptr;
    for (const auto &sensor_cfg : cfg_.sensors) {
        if (sensor_cfg.id == id && sensor_cfg.driver == "virtual" && sensor_cfg.type == "INPUT") {
            cfg = &sensor_cfg;
            break;
        }
    }
    if (!cfg) return false;

    esp_err_t err = virtual_state_set(id, value, cfg->persist);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "failed to set virtual input %s: %s", id.c_str(), esp_err_to_name(err));
        return false;
    }

    auto &data = latest_[id];
    data.erase("value");
    if (!value.empty()) {
        char *end = nullptr;
        float numeric_value = strtof(value.c_str(), &end);
        if (end && end != value.c_str() && *end == '\0' && std::isfinite(numeric_value))
            data["value"] = numeric_value;
    }
    if (data.empty()) latest_.erase(id);
    notifyChanged(id);
    return true;
}

bool SensorManager::setThermostatRuntime(const std::string &id,
                                         bool running_set, bool running,
                                         bool target_set, float target,
                                         bool hysteresis_set, float hysteresis) {
    std::lock_guard<std::recursive_mutex> lock(mtx_);
    const SensorConfig *cfg = nullptr;
    for (const auto &sc : cfg_.sensors) {
        if (sc.driver == "virtual" && sc.type == "THERMOSTAT_H" && sc.id == id) { cfg = &sc; break; }
    }
    if (!cfg) return false;

    float cur_target = cfg->target_temp;
    float cur_hysteresis = cfg->hysteresis;
    bool cur_running = true;
    std::string raw;
    if (virtual_state_get(id, raw) && !raw.empty()) {
        cJSON *st = cJSON_Parse(raw.c_str());
        if (st) {
            cJSON *v;
            if ((v = cJSON_GetObjectItem(st, "target")) && cJSON_IsNumber(v))
                cur_target = (float)v->valuedouble;
            if ((v = cJSON_GetObjectItem(st, "hysteresis")) && cJSON_IsNumber(v))
                cur_hysteresis = (float)v->valuedouble;
            if ((v = cJSON_GetObjectItem(st, "running")) && cJSON_IsBool(v))
                cur_running = cJSON_IsTrue(v);
            cJSON_Delete(st);
        }
    }
    if (running_set) cur_running = running;
    if (target_set) cur_target = std::round(target * 100.0f) / 100.0f;
    if (hysteresis_set) cur_hysteresis = std::round(hysteresis * 100.0f) / 100.0f;

    cJSON *st = cJSON_CreateObject();
    cJSON_AddNumberToObject(st, "target", cur_target);
    cJSON_AddNumberToObject(st, "hysteresis", cur_hysteresis);
    cJSON_AddBoolToObject(st, "running", cur_running);
    char *str = cJSON_PrintUnformatted(st);
    cJSON_Delete(st);
    if (!str) return false;
    std::string json(str);
    cJSON_free(str);

    esp_err_t e = virtual_state_set(id, json, cfg->persist);
    if (e != ESP_OK)
        ESP_LOGW(TAG, "thermostat '%s': не удалось сохранить состояние (%s)", id.c_str(), esp_err_to_name(e));

    latest_[id]["running"] = cur_running ? 1.0f : 0.0f;
    latest_[id]["target"] = std::round(cur_target * 100.0f) / 100.0f;
    latest_[id]["hysteresis"] = std::round(cur_hysteresis * 100.0f) / 100.0f;
    notifyChanged(id);
    return true;
}

bool SensorManager::setPidThermostatRuntime(const std::string &id,
                                            bool running_set, bool running,
                                            bool setpoint_set, float setpoint,
                                            bool kp_set, float kp,
                                            bool ki_set, float ki,
                                            bool kd_set, float kd,
                                            bool tuner_set, bool tuner_enabled, bool tuner_type_set, int tuner_type,
                                            bool out_min_set, int16_t out_min,
                                            bool out_max_set, int16_t out_max,
                                            bool direction_set, bool direction,
                                            bool mode_set, bool mode) {
    std::lock_guard<std::recursive_mutex> lock(mtx_);

    SensorConfig *cfg = nullptr;
    for (auto &sc : cfg_.sensors) {
        if (sc.driver == "virtual" && sc.type == "THERMOSTAT_PID" && sc.id == id) { cfg = &sc; break; }
    }
    if (!cfg) return false;

    bool cur_running = true;
    float cur_setpoint = cfg->pid_setpoint;
    float cur_kp = cfg->pid_kp;
    float cur_ki = cfg->pid_ki;
    float cur_kd = cfg->pid_kd;
    uint32_t cur_dt = cfg->pid_dt_ms;
    int16_t cur_out_min = cfg->pid_out_min;
    int16_t cur_out_max = cfg->pid_out_max;
    bool cur_direction = cfg->pid_direction;
    bool cur_mode = cfg->pid_mode;
    bool cur_tuner = cfg->pid_tuner_enabled;
    int cur_tuner_type = cfg->pid_tuner_type;

    std::string raw;
    if (virtual_state_get(id, raw) && !raw.empty()) {
        cJSON *st = cJSON_Parse(raw.c_str());
        if (st) {
            cJSON *v;
            if ((v = cJSON_GetObjectItem(st, "running")) && cJSON_IsBool(v)) cur_running = cJSON_IsTrue(v);
            if ((v = cJSON_GetObjectItem(st, "setpoint")) && cJSON_IsNumber(v)) cur_setpoint = (float)v->valuedouble;
            if ((v = cJSON_GetObjectItem(st, "kp")) && cJSON_IsNumber(v)) cur_kp = (float)v->valuedouble;
            if ((v = cJSON_GetObjectItem(st, "ki")) && cJSON_IsNumber(v)) cur_ki = (float)v->valuedouble;
            if ((v = cJSON_GetObjectItem(st, "kd")) && cJSON_IsNumber(v)) cur_kd = (float)v->valuedouble;
            if ((v = cJSON_GetObjectItem(st, "dt")) && cJSON_IsNumber(v)) cur_dt = (uint32_t)v->valuedouble;
            if ((v = cJSON_GetObjectItem(st, "out_min")) && cJSON_IsNumber(v)) cur_out_min = (int16_t)v->valuedouble;
            if ((v = cJSON_GetObjectItem(st, "out_max")) && cJSON_IsNumber(v)) cur_out_max = (int16_t)v->valuedouble;
            if ((v = cJSON_GetObjectItem(st, "direction")) && cJSON_IsBool(v)) cur_direction = cJSON_IsTrue(v);
            if ((v = cJSON_GetObjectItem(st, "mode")) && cJSON_IsBool(v)) cur_mode = cJSON_IsTrue(v);
            if ((v = cJSON_GetObjectItem(st, "tuner")) && cJSON_IsBool(v)) cur_tuner = cJSON_IsTrue(v);
            if ((v = cJSON_GetObjectItem(st, "tuner_type")) && cJSON_IsNumber(v)) cur_tuner_type = (int)v->valuedouble;
            cJSON_Delete(st);
        }
    }

    if (running_set) cur_running = running;
    if (setpoint_set) cur_setpoint = std::round(setpoint * 100.0f) / 100.0f;
    if (kp_set) cur_kp = kp;
    if (ki_set) cur_ki = ki;
    if (kd_set) cur_kd = kd;
    if (tuner_set) cur_tuner = tuner_enabled;
    if (tuner_type_set) cur_tuner_type = tuner_type;
    if (out_min_set) cur_out_min = out_min;
    if (out_max_set) cur_out_max = out_max;
    if (direction_set) cur_direction = direction;
    if (mode_set) cur_mode = mode;

    /* Сохраняем в конфиг (для persist) */
    cfg->pid_setpoint = cur_setpoint;
    cfg->pid_kp = cur_kp;
    cfg->pid_ki = cur_ki;
    cfg->pid_kd = cur_kd;
    cfg->pid_dt_ms = cur_dt;
    cfg->pid_out_min = cur_out_min;
    cfg->pid_out_max = cur_out_max;
    cfg->pid_direction = cur_direction;
    cfg->pid_mode = cur_mode;
    cfg->pid_tuner_enabled = cur_tuner;
    cfg->pid_tuner_type = cur_tuner_type;

    /* Собираем JSON-состояние */
    cJSON *st = cJSON_CreateObject();
    if (!st) return false;
    cJSON_AddBoolToObject(st, "running", cur_running);
    cJSON_AddNumberToObject(st, "setpoint", cur_setpoint);
    cJSON_AddNumberToObject(st, "kp", cur_kp);
    cJSON_AddNumberToObject(st, "ki", cur_ki);
    cJSON_AddNumberToObject(st, "kd", cur_kd);
    cJSON_AddNumberToObject(st, "dt", (double)cur_dt);
    cJSON_AddNumberToObject(st, "out_min", (double)cur_out_min);
    cJSON_AddNumberToObject(st, "out_max", (double)cur_out_max);
    cJSON_AddBoolToObject(st, "direction", cur_direction);
    cJSON_AddBoolToObject(st, "mode", cur_mode);
    cJSON_AddBoolToObject(st, "tuner", cur_tuner);
    cJSON_AddNumberToObject(st, "tuner_type", (double)cur_tuner_type);
    char *str = cJSON_PrintUnformatted(st);
    cJSON_Delete(st);
    if (!str) return false;
    std::string json(str);
    cJSON_free(str);

    esp_err_t e = virtual_state_set(id, json, cfg->persist);
    if (e != ESP_OK) {
        ESP_LOGW(TAG, "pid thermostat '%s': не удалось сохранить состояние (%s)", id.c_str(), esp_err_to_name(e));
        return false;
    }

    /* Обновляем кэш telemetry */
    latest_[id]["running"] = cur_running ? 1.0f : 0.0f;
    latest_[id]["setpoint"] = std::round(cur_setpoint * 100.0f) / 100.0f;
    latest_[id]["kp"] = cur_kp;
    latest_[id]["ki"] = cur_ki;
    latest_[id]["kd"] = cur_kd;
    latest_[id]["tuner"] = cur_tuner ? 1.0f : 0.0f;
    latest_[id]["tuner_state"] = (float)cfg->pid_tuner_type;
    notifyChanged(id);

    return true;
}

bool SensorManager::setWeatherThermostatRuntime(const std::string &id,
                                              bool running_set, bool running,
                                              bool curve_set, float curve,
                                              bool factor_set, float factor) {
    std::lock_guard<std::recursive_mutex> lock(mtx_);
    const SensorConfig *cfg = nullptr;
    for (const auto &sc : cfg_.sensors) {
        if (sc.driver == "virtual" && sc.type == "THERMOSTAT_W" && sc.id == id) { cfg = &sc; break; }
    }
    if (!cfg) return false;

    float cur_curve = cfg->curve;
    float cur_factor = 1.0f;
    bool cur_running = true;
    std::string raw;
    if (virtual_state_get(id, raw) && !raw.empty()) {
        cJSON *st = cJSON_Parse(raw.c_str());
        if (st) {
            cJSON *v;
            if ((v = cJSON_GetObjectItem(st, "curve")) && cJSON_IsNumber(v))
                cur_curve = (float)v->valuedouble;
            if ((v = cJSON_GetObjectItem(st, "factor")) && cJSON_IsNumber(v))
                cur_factor = (float)v->valuedouble;
            if ((v = cJSON_GetObjectItem(st, "running")) && cJSON_IsBool(v))
                cur_running = cJSON_IsTrue(v);
            cJSON_Delete(st);
        }
    }
    if (running_set) cur_running = running;
    if (curve_set) cur_curve = std::round(curve * 100.0f) / 100.0f;
    if (factor_set) cur_factor = std::round(factor * 100.0f) / 100.0f;

    if (cur_curve < 0.1f) cur_curve = 0.1f;
    if (cur_curve > 5.0f) cur_curve = 5.0f;
    if (cur_factor < 0.0f) cur_factor = 0.0f;
    if (cur_factor > 10.0f) cur_factor = 10.0f;

    cJSON *st = cJSON_CreateObject();
    cJSON_AddNumberToObject(st, "curve", cur_curve);
    cJSON_AddNumberToObject(st, "factor", cur_factor);
    cJSON_AddBoolToObject(st, "running", cur_running);
    char *str = cJSON_PrintUnformatted(st);
    cJSON_Delete(st);
    if (!str) return false;
    std::string json(str);
    cJSON_free(str);

    esp_err_t e = virtual_state_set(id, json, cfg->persist);
    if (e != ESP_OK)
        ESP_LOGW(TAG, "weather thermostat '%s': не удалось сохранить состояние (%s)", id.c_str(), esp_err_to_name(e));

    latest_[id]["running"] = cur_running ? 1.0f : 0.0f;
    latest_[id]["curve"] = std::round(cur_curve * 100.0f) / 100.0f;
    latest_[id]["factor"] = std::round(cur_factor * 100.0f) / 100.0f;
    notifyChanged(id);
    return true;
}

void SensorManager::notifyChanged(const std::string &id) const {
    if (!on_poll_ || id.empty()) return;
    /* Публикуем только если элемент проброшен в HOMEd; иначе on_poll_
       бесполезен и лишь спамит соседние датчики. */
    bool has_homed = false;
    {
        std::lock_guard<std::recursive_mutex> lock(mtx_);
        for (const auto &cfg : cfg_.sensors) {
            if (cfg.id == id && cfg.homed_discovery) { has_homed = true; break; }
        }
    }
    if (!has_homed) return;
    std::map<std::string, SensorDataMap> polled;
    polled[id] = {};
    on_poll_(polled);
}

bool SensorManager::reinitAndPollOne(const std::string &id, const SensorConfig &new_cfg) {
    std::lock_guard<std::mutex> reload_lock(reload_mutex_);
    GenericSensor *sensor = nullptr;
    bool is_lua = (new_cfg.driver == "lua");

    {
        std::lock_guard<std::recursive_mutex> lock(mtx_);
        /* Обновляем конфигурацию для этого id в cfg_, чтобы последующие
           опросы и notifyChanged() использовали новые параметры. */
        bool found_cfg = false;
        for (auto &sc : cfg_.sensors) {
            if (sc.id == id) { sc = new_cfg; found_cfg = true; break; }
        }
        if (!found_cfg) {
            ESP_LOGW(TAG, "reinitAndPollOne: config for %s not found", id.c_str());
            return false;
        }

        for (auto &s : sensors_) {
            if (s->id() != id) continue;
            sensor = s.get();
            sensor->shutdown();
            break;
        }
    }

    if (!sensor) {
        ESP_LOGW(TAG, "reinitAndPollOne: sensor %s not found", id.c_str());
        return false;
    }

    sensor->waitForShutdown();

    /* Переинициализация под mtx_: адаптер пересоздаёт свои ресурсы
       (I2C-дескриптор, ADC, Lua-регистрацию и т.п.). */
    {
        std::lock_guard<std::recursive_mutex> lock(mtx_);
        if (!sensor->init(new_cfg)) {
            ESP_LOGW(TAG, "reinitAndPollOne: failed to init sensor %s", id.c_str());
            return false;
        }
        ESP_LOGI(TAG, "reinitAndPollOne: sensor %s reinitialized", id.c_str());
    }

    SensorDataMap data;
    SensorTextDataMap text_data;
    bool has_data = false;
    bool has_text = false;

    if (is_lua) {
        /* Lua: отпускаем mtx_, чтобы Lua-задача могла читать sensors
           через ISensorDataSource, и принудительно выполняем on_update(). */
        std::string lua_err;
        has_data = lua_runtime_run_once(id, data, text_data, &lua_err);
        if (!has_data) {
            ESP_LOGW(TAG, "reinitAndPollOne: Lua sensor %s run_once failed: %s",
                     id.c_str(), lua_err.c_str());
            return false;
        }
        has_text = !text_data.empty();
    } else {
        std::lock_guard<std::recursive_mutex> lock(mtx_);
        has_data = sensor->readData(data);
        has_text = sensor->readTextData(text_data);
        if (!has_data && !has_text) {
            ESP_LOGW(TAG, "reinitAndPollOne: sensor %s readData failed", id.c_str());
            return false;
        }
    }

    {
        std::lock_guard<std::recursive_mutex> lock(mtx_);
        if (has_data) latest_[id] = data;
        if (has_text && !text_data.empty()) latest_text_[id] = text_data;
        else latest_text_.erase(id);
        last_poll_ms_[id] = esp_timer_get_time() / 1000;
    }

    if (s_automation) {
        for (const auto &kv : data) {
            s_automation->onSensorUpdate(id, kv.first, AutomationValue((double)kv.second));
        }
    }

    notifyChanged(id);
    return true;
}

std::map<std::string, SensorDataMap> SensorManager::latestReadings() const {
    std::lock_guard<std::recursive_mutex> lock(mtx_);
    return latest_;
}

std::map<std::string, SensorTextDataMap> SensorManager::latestTextReadings() const {
    std::lock_guard<std::recursive_mutex> lock(mtx_);
    return latest_text_;
}

std::vector<SensorConfig> SensorManager::configs() const {
    std::lock_guard<std::recursive_mutex> lock(mtx_);
    return cfg_.sensors;
}

bool SensorManager::discoverySnapshot(DiscoverySnapshot &out) const noexcept {
    try {
        std::lock_guard<std::recursive_mutex> lock(mtx_);
        DiscoverySnapshot snapshot;
        snapshot.configs = cfg_.sensors;
        snapshot.readings = latest_;
        snapshot.text_readings = latest_text_;
        out = std::move(snapshot);
        return true;
    } catch (const std::bad_alloc &) {
        return false;
    } catch (...) {
        return false;
    }
}

double SensorManager::roundForTelemetry(const std::string &sensor_id,
                                        const std::string &attribute,
                                        double value) const {
    int digits = SensorConfig::default_precision;
    {
        std::lock_guard<std::recursive_mutex> lock(mtx_);
        for (const auto &cfg : cfg_.sensors) {
            if (cfg.id != sensor_id) continue;
            const auto it = cfg.precision.find(attribute);
            if (it != cfg.precision.end()) digits = it->second;
            break;
        }
    }
    if (!std::isfinite(value) || digits < 0 || digits > SensorConfig::max_precision)
        return value;
    const double scale = std::pow(10.0, digits);
    const double rounded = std::round(value * scale) / scale;
    return rounded == 0.0 ? 0.0 : rounded;
}

struct PollingTaskArgs {
    SensorManager *manager;
    SensorPollCallback on_poll;
};

static PollingTaskArgs s_polling_task_args;

static void polling_task(void *arg) {
    PollingTaskArgs *args = (PollingTaskArgs *)arg;
    for (;;) {
        std::map<std::string, SensorDataMap> dummy;
        /* Каждый датчик опрашивается по своему poll_interval_ms; каждый
           фактический замер публикуется в лог (см. SensorManager::pollDue) */
        args->manager->pollDue(dummy);
        if (!dummy.empty() && args->on_poll) args->on_poll(dummy);
        vTaskDelay(pdMS_TO_TICKS(POLL_TICK_MS));
    }
}

void sensor_manager_start_polling(SensorManager *manager, SensorPollCallback on_poll) {
    s_polling_task_args = {manager, on_poll};
    manager->setPollCallback(on_poll);
    xTaskCreate(polling_task, "sensor_poll", 4096, &s_polling_task_args, 5, nullptr);
}

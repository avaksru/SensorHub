#include "weather_thermostat.h"
#include "virtual_state.h"
#include "esp_log.h"
#include "cJSON.h"
#include <cmath>

static const char *TAG = "weather_thermostat";

WeatherThermostatReadCb VirtualWeatherThermostatAdapter::s_read_cb;

void VirtualWeatherThermostatAdapter::setReadCallback(WeatherThermostatReadCb read_cb) {
    s_read_cb = read_cb;
}

VirtualWeatherThermostatAdapter::RuntimeState VirtualWeatherThermostatAdapter::loadRuntimeState() const {
    RuntimeState st;
    st.running = true;
    st.curve = cfg_.curve;
    st.factor = 1.0f;
    std::string raw;
    if (virtual_state_get(cfg_.id, raw) && !raw.empty()) {
        cJSON *root = cJSON_Parse(raw.c_str());
        if (root) {
            cJSON *v;
            if ((v = cJSON_GetObjectItem(root, "running")) && (cJSON_IsBool(v) || cJSON_IsNumber(v)))
                st.running = cJSON_IsTrue(v) || (cJSON_IsNumber(v) && v->valuedouble != 0);
            if ((v = cJSON_GetObjectItem(root, "curve")) && cJSON_IsNumber(v) && std::isfinite((float)v->valuedouble))
                st.curve = (float)v->valuedouble;
            if ((v = cJSON_GetObjectItem(root, "factor")) && cJSON_IsNumber(v) && std::isfinite((float)v->valuedouble))
                st.factor = (float)v->valuedouble;
            cJSON_Delete(root);
        }
    }
    /* Ограничения по диапазону */
    if (st.curve < 0.1f) st.curve = 0.1f;
    if (st.curve > 5.0f) st.curve = 5.0f;
    if (st.factor < 0.0f) st.factor = 0.0f;
    if (st.factor > 10.0f) st.factor = 10.0f;
    return st;
}

void VirtualWeatherThermostatAdapter::saveRuntimeState(const RuntimeState &st) const {
    cJSON *root = cJSON_CreateObject();
    if (!root) return;
    cJSON_AddBoolToObject(root, "running", st.running);
    cJSON_AddNumberToObject(root, "curve", std::round(st.curve * 100.0f) / 100.0f);
    cJSON_AddNumberToObject(root, "factor", std::round(st.factor * 100.0f) / 100.0f);
    char *str = cJSON_PrintUnformatted(root);
    cJSON_Delete(root);
    if (!str) return;
    std::string json(str);
    cJSON_free(str);
    esp_err_t e = virtual_state_set(cfg_.id, json, cfg_.persist);
    if (e != ESP_OK)
        ESP_LOGW(TAG, "%s: не удалось сохранить состояние (%s)", cfg_.id.c_str(), esp_err_to_name(e));
}

float VirtualWeatherThermostatAdapter::readSensor(const std::string &id, const std::string &attr) const {
    float out = NAN;
    if (!s_read_cb || id.empty() || attr.empty()) return out;
    if (s_read_cb(id, attr, out) && std::isfinite(out)) return out;
    return NAN;
}

bool VirtualWeatherThermostatAdapter::init(const SensorConfig &cfg) {
    online_ = false;
    initialized_ = false;
    cfg_ = cfg;
    RuntimeState st = loadRuntimeState();
    ESP_LOGI(TAG, "%s: погодозависимый термостат, curve=%.2f, factor=%.2f%s",
             cfg_.id.c_str(), st.curve, st.factor,
             st.running ? "" : " (остановлен)");
    online_ = true;
    initialized_ = true;
    return true;
}

bool VirtualWeatherThermostatAdapter::readData(SensorDataMap &outData) {
    RuntimeState st = loadRuntimeState();

    float t_outdoor = readSensor(cfg_.outdoor_sensor_id, cfg_.outdoor_sensor_attr);
    float t_room = NAN;
    float t_setpoint = NAN;

    if (!cfg_.room_sensor_id.empty() && !cfg_.room_sensor_attr.empty())
        t_room = readSensor(cfg_.room_sensor_id, cfg_.room_sensor_attr);

    if (!cfg_.setpoint_id.empty() && !cfg_.setpoint_attr.empty())
        t_setpoint = readSensor(cfg_.setpoint_id, cfg_.setpoint_attr);

    float t_supply = NAN;
    bool valid = std::isfinite(t_outdoor);

    /* Коэффициент влияния: приоритет у внешнего ввода (room_factor_id/attr),
       fallback — внутреннее runtime-состояние. */
    float factor = st.factor;
    if (!cfg_.room_factor_id.empty() && !cfg_.room_factor_attr.empty()) {
        float ext_factor = readSensor(cfg_.room_factor_id, cfg_.room_factor_attr);
        if (std::isfinite(ext_factor)) factor = ext_factor;
    }

    if (st.running && valid) {
        if (std::isfinite(t_setpoint)) {
            t_supply = t_setpoint + st.curve * (t_setpoint - t_outdoor);
            if (std::isfinite(t_room))
                t_supply += factor * (t_setpoint - t_room);
        } else {
            /* Без заданной температуры считаем по базовой кривой относительно 20 °C */
            const float t_base = 20.0f;
            t_supply = t_base + st.curve * (t_base - t_outdoor);
        }
        if (!std::isfinite(t_supply)) t_supply = NAN;
    }

    if (std::isfinite(t_outdoor)) outData["outdoor"] = t_outdoor;
    if (std::isfinite(t_room)) outData["room"] = t_room;
    if (std::isfinite(t_setpoint)) outData["target"] = t_setpoint;
    if (std::isfinite(t_supply)) outData["supply"] = t_supply;
    outData["curve"] = st.curve;
    outData["factor"] = factor;
    outData["running"] = st.running ? 1.0f : 0.0f;

    ESP_LOGI(TAG, "%s: supply=%.2f, outdoor=%.2f, room=%.2f, target=%.2f, curve=%.2f, factor=%.2f",
             cfg_.id.c_str(), t_supply, t_outdoor, t_room, t_setpoint, st.curve, factor);

    online_ = true;
    return true;
}

bool VirtualWeatherThermostatAdapter::setControl(int value) {
    RuntimeState st = loadRuntimeState();
    bool new_running = value ? true : false;
    if (st.running == new_running) return true;
    st.running = new_running;
    saveRuntimeState(st);
    ESP_LOGI(TAG, "%s: %s", cfg_.id.c_str(), st.running ? "запущен" : "остановлен");
    return true;
}

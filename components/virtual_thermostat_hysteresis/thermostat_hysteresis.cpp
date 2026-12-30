#include "thermostat_hysteresis.h"
#include "virtual_state.h"
#include "esp_log.h"
#include "cJSON.h"
#include <cmath>

static const char *TAG = "thermostat_hysteresis";

static VirtualThermostatReadCb s_thermostat_read_cb;
static VirtualThermostatControlCb s_thermostat_control_cb;

void virtual_thermostat_set_callbacks(VirtualThermostatReadCb read_cb,
                                      VirtualThermostatControlCb control_cb) {
    s_thermostat_read_cb = read_cb;
    s_thermostat_control_cb = control_cb;
}

VirtualThermostatAdapter::RuntimeState VirtualThermostatAdapter::loadRuntimeState() const {
    RuntimeState st;
    st.target = cfg_.target_temp;
    st.hysteresis = cfg_.hysteresis;
    st.running = true;
    std::string raw;
    if (virtual_state_get(cfg_.id, raw) && !raw.empty()) {
        cJSON *root = cJSON_Parse(raw.c_str());
        if (root) {
            cJSON *v;
            if ((v = cJSON_GetObjectItem(root, "target")) && cJSON_IsNumber(v))
                st.target = (float)v->valuedouble;
            if ((v = cJSON_GetObjectItem(root, "hysteresis")) && cJSON_IsNumber(v))
                st.hysteresis = (float)v->valuedouble;
            if ((v = cJSON_GetObjectItem(root, "running")) && cJSON_IsBool(v))
                st.running = cJSON_IsTrue(v);
            cJSON_Delete(root);
        }
    }
    return st;
}

void VirtualThermostatAdapter::saveRuntimeState(const RuntimeState &st) const {
    cJSON *root = cJSON_CreateObject();
    if (!root) return;
    cJSON_AddNumberToObject(root, "target", std::round(st.target * 100.0f) / 100.0f);
    cJSON_AddNumberToObject(root, "hysteresis", std::round(st.hysteresis * 100.0f) / 100.0f);
    cJSON_AddBoolToObject(root, "running", st.running);
    char *str = cJSON_PrintUnformatted(root);
    cJSON_Delete(root);
    if (!str) return;
    std::string json(str);
    cJSON_free(str);
    esp_err_t e = virtual_state_set(cfg_.id, json, cfg_.persist);
    if (e != ESP_OK)
        ESP_LOGW(TAG, "%s: не удалось сохранить состояние термостата (%s)",
                 cfg_.id.c_str(), esp_err_to_name(e));
}

bool VirtualThermostatAdapter::init(const SensorConfig &cfg) {
    online_ = false;
    initialized_ = false;
    cfg_ = cfg;
    output_state_ = 0;
    output_initialized_ = false;
    RuntimeState st = loadRuntimeState();
    ESP_LOGI(TAG, "%s: термостат гистерезис, цель %.2f ±%.2f, датчик %s, выход %s%s",
             cfg_.id.c_str(), st.target, st.hysteresis,
             cfg_.sensor_id.empty() ? "—" : cfg_.sensor_id.c_str(),
             cfg_.actuator_id.empty() ? "—" : cfg_.actuator_id.c_str(),
             st.running ? "" : " (остановлен)");
    online_ = true;
    initialized_ = true;
    return true;
}

bool VirtualThermostatAdapter::readData(SensorDataMap &outData) {
    RuntimeState st = loadRuntimeState();
    float temp = NAN;
    const bool has_temp = s_thermostat_read_cb && !cfg_.sensor_id.empty() &&
                          s_thermostat_read_cb(cfg_.sensor_id, cfg_.sensor_attr, temp) &&
                          std::isfinite(temp);

    if (!output_initialized_ && s_thermostat_read_cb && !cfg_.actuator_id.empty()) {
        float current_output = NAN;
        if (s_thermostat_read_cb(cfg_.actuator_id, "state", current_output) &&
            std::isfinite(current_output)) {
            output_state_ = current_output != 0.0f ? 1 : 0;
            output_initialized_ = true;
        }
    }

    int new_output = output_state_;
    bool can_control = false;
    if (!st.running) {
        new_output = 0;
        can_control = true;
    } else if (has_temp && std::isfinite(st.target) &&
               std::isfinite(st.hysteresis) && st.hysteresis >= 0.0f) {
        const float lower_bound = st.target - st.hysteresis;
        const float upper_bound = st.target + st.hysteresis;
        if (output_initialized_) {
            if (output_state_ && temp >= upper_bound) new_output = 0;
            else if (!output_state_ && temp <= lower_bound) new_output = 1;
            can_control = true;
        } else if (temp <= lower_bound) {
            new_output = 1;
            can_control = true;
        } else if (temp >= upper_bound) {
            new_output = 0;
            can_control = true;
        }
    }

    if (can_control && (new_output != output_state_ || !output_initialized_)) {
        if (s_thermostat_control_cb && !cfg_.actuator_id.empty() &&
            s_thermostat_control_cb(cfg_.actuator_id, cfg_.actuator_attr, new_output)) {
            output_state_ = new_output;
            output_initialized_ = true;
            ESP_LOGI(TAG, "%s: выход %d (T=%.2f, target=%.2f, h=%.2f)",
                     cfg_.id.c_str(), output_state_, temp, st.target, st.hysteresis);
        } else {
            ESP_LOGW(TAG, "%s: не удалось управлять выходом %s",
                     cfg_.id.c_str(), cfg_.actuator_id.empty() ? "—" : cfg_.actuator_id.c_str());
        }
    }

    if (has_temp) outData["temperature"] = temp;
    outData["target"] = st.target;
    outData["hysteresis"] = st.hysteresis;
    outData["state"] = (float)output_state_;
    outData["running"] = st.running ? 1.0f : 0.0f;
    online_ = true;
    return true;
}

bool VirtualThermostatAdapter::setControl(int value) {
    RuntimeState st = loadRuntimeState();
    bool new_running = value ? true : false;
    if (st.running == new_running) return true;
    st.running = new_running;
    saveRuntimeState(st);
    ESP_LOGI(TAG, "%s: %s", cfg_.id.c_str(), st.running ? "запущен" : "остановлен");
    return true;
}

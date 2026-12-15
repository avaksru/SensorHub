#include "adapter_virtual.h"
#include "virtual_state.h"
#include "esp_log.h"
#include "cJSON.h"
#include <cstdlib>
#include <cerrno>
#include <cmath>

static const char *TAG = "adapter_virtual";

/* ------------------------------------------------------------------ */
/* INPUT: поле ввода «Сенсоры» — переменная для Lua-скриптов            */
/* ------------------------------------------------------------------ */

bool VirtualInputAdapter::init(const SensorConfig &cfg) {
    online_ = false;
    initialized_ = false;
    cfg_ = cfg;
    ESP_LOGI(TAG, "%s: виртуальное поле ввода", cfg_.id.c_str());
    online_ = true;
    initialized_ = true;
    return true;
}

bool VirtualInputAdapter::readData(SensorDataMap &outData) {
    /* Значение может быть текстом (время, строка): числовое публикуем в
       телеметрию/таблицу sensors (value), текст — только через virtual_get. */
    std::string raw;
    if (virtual_state_get(cfg_.id, raw)) {
        char *end = nullptr;
        errno = 0;
        float v = strtof(raw.c_str(), &end);
        if (!raw.empty() && end && *end == '\0' && errno == 0) {
            outData["value"] = v;
        }
    }
    online_ = true;
    return true;
}

/* ------------------------------------------------------------------ */
/* SWITCH: программный переключатель без GPIO                           */
/* ------------------------------------------------------------------ */

bool VirtualSwitchAdapter::init(const SensorConfig &cfg) {
    online_ = false;
    initialized_ = false;
    cfg_ = cfg;
    /* Состояние сохранено в NVS (persist=true) — переживает перезагрузку;
       без persist элемент после загрузки выключен */
    std::string raw;
    state_ = (cfg_.persist && virtual_state_get(cfg_.id, raw) && raw == "1") ? 1 : 0;
    /* При persist=true сразу синхронизируем RAM/NVS: если значение уже есть —
       запись идемпотентна и NVS не трогается; если persist только включили
       или блоб пуст — текущее состояние (0/1) сохранится и переживёт reboot. */
    if (cfg_.persist) {
        esp_err_t e = virtual_state_set(cfg_.id, state_ ? "1" : "0", true);
        if (e != ESP_OK)
            ESP_LOGW(TAG, "%s: не удалось сохранить начальное состояние (%s)",
                     cfg_.id.c_str(), esp_err_to_name(e));
    }
    ESP_LOGI(TAG, "%s: виртуальный переключатель, состояние %d%s", cfg_.id.c_str(), state_,
             cfg_.persist ? ", сохраняется" : ", без сохранения");
    online_ = true;
    initialized_ = true;
    return true;
}

bool VirtualSwitchAdapter::readData(SensorDataMap &outData) {
    outData["state"] = (float)state_;
    online_ = true;
    return true;
}

bool VirtualSwitchAdapter::setControl(int value) {
    return applyControl(value, false);
}

bool VirtualSwitchAdapter::setControlTransient(int value) {
    return applyControl(value, true);
}

bool VirtualSwitchAdapter::applyControl(int value, bool transient) {
    const int next_state = value ? 1 : 0;
    if (cfg_.persist || !transient) {
        const std::string persisted_value = transient ? "0" : (next_state ? "1" : "0");
        esp_err_t e = virtual_state_set(cfg_.id, persisted_value, cfg_.persist);
        if (e != ESP_OK)
            ESP_LOGW(TAG, "%s: не удалось сохранить состояние (%s)", cfg_.id.c_str(), esp_err_to_name(e));
    }
    if (state_ == next_state) return true;
    state_ = next_state;
    ESP_LOGI(TAG, "%s: переключено в %d", cfg_.id.c_str(), state_);
    return true;
}

/* ------------------------------------------------------------------ */
/* THERMOSTAT_H реализован в отдельном компоненте virtual_thermostat_hysteresis */
/* ------------------------------------------------------------------ */


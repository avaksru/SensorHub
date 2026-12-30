#include "virtual_thermostat_pid.h"
#include "gyverpid/GyverPID.h"
#include "gyverpid/PIDtuner.h"
#include "gyverpid/PIDtuner2.h"
#include "virtual_state.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "cJSON.h"
#include "freertos/FreeRTOS.h"
#include <cmath>
#include <algorithm>
#include <cstdlib>

static const char *TAG = "virtual_thermostat_pid";
static constexpr uint64_t PULSE_OFF_RETRY_US = 1000000;

VirtualPidReadCb VirtualThermostatPidAdapter::s_read_cb = nullptr;
VirtualPidControlCb VirtualThermostatPidAdapter::s_control_cb = nullptr;
VirtualPidPulseControlCb VirtualThermostatPidAdapter::s_pulse_control_cb = nullptr;
VirtualPidPulseOffCb VirtualThermostatPidAdapter::s_pulse_off_cb = nullptr;

void virtual_pid_set_callbacks(VirtualPidReadCb read_cb, VirtualPidControlCb control_cb,
                               VirtualPidPulseControlCb pulse_control_cb,
                               VirtualPidPulseOffCb pulse_off_cb) {
    VirtualThermostatPidAdapter::s_read_cb = read_cb;
    VirtualThermostatPidAdapter::s_control_cb = control_cb;
    VirtualThermostatPidAdapter::s_pulse_control_cb = pulse_control_cb;
    VirtualThermostatPidAdapter::s_pulse_off_cb = pulse_off_cb;
}

VirtualThermostatPidAdapter::~VirtualThermostatPidAdapter() {
    shutdown();
    if (!pulse_timer_) return;

    waitForShutdown();
    esp_err_t err = esp_timer_delete(pulse_timer_);
    if (err != ESP_OK)
        ESP_LOGW(TAG, "%s: не удалось удалить таймер импульса (%s)",
                 cfg_.id.c_str(), esp_err_to_name(err));
    pulse_timer_ = nullptr;
}

void VirtualThermostatPidAdapter::pulseTimerCallback(void *arg) {
    auto *self = static_cast<VirtualThermostatPidAdapter *>(arg);
    if (!self || self->stopping_.load()) return;
    const uint32_t generation = self->pulse_generation_.load();

    std::string actuator_id;
    {
        std::lock_guard<std::mutex> lock(self->pulse_config_mutex_);
        actuator_id = self->pulse_actuator_id_;
    }
    if (actuator_id.empty() || !s_pulse_off_cb) return;

    const bool ok = s_pulse_off_cb(actuator_id, [self, generation]() {
        if (self->stopping_.load() || self->pulse_generation_.load() != generation ||
            !self->pulse_active_.load()) return false;
        const int64_t end_us = self->pulse_end_us_.load();
        if (end_us <= 0 || esp_timer_get_time() < end_us) return false;
        self->pulse_end_us_.store(0);
        return self->pulse_active_.exchange(false);
    });
    if (!ok && !self->stopping_.load() &&
        self->pulse_generation_.load() == generation) {
        ESP_LOGW(TAG, "не удалось выключить PID-выход %s", actuator_id.c_str());
        self->pulse_active_.store(true);
        self->pulse_end_us_.store(esp_timer_get_time() + PULSE_OFF_RETRY_US);
        if (self->pulse_timer_) esp_timer_start_once(self->pulse_timer_, PULSE_OFF_RETRY_US);
    }
}

void VirtualThermostatPidAdapter::shutdown() {
    const bool was_stopping = stopping_.exchange(true);
    pulse_generation_.fetch_add(1);
    if (pulse_timer_) esp_timer_stop(pulse_timer_);
    pulse_end_us_.store(0);
    pulse_active_.store(false);

    if (!was_stopping && !cfg_.actuator_id.empty() && s_control_cb &&
        !s_control_cb(cfg_.actuator_id, 0)) {
        ESP_LOGW(TAG, "%s: не удалось выключить выход %s при остановке",
                 cfg_.id.c_str(), cfg_.actuator_id.c_str());
    }
}

void VirtualThermostatPidAdapter::waitForShutdown() {
    if (!pulse_timer_) return;
    const esp_err_t err = esp_timer_stop_blocking(pulse_timer_, portMAX_DELAY);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "%s: не удалось дождаться завершения таймера импульса (%s)",
                 cfg_.id.c_str(), esp_err_to_name(err));
        std::abort();
    }
}

static float json_get_float(cJSON *root, const char *key, float def) {
    cJSON *v = cJSON_GetObjectItem(root, key);
    if (v && cJSON_IsNumber(v)) return (float)v->valuedouble;
    return def;
}

static bool json_get_bool(cJSON *root, const char *key, bool def) {
    cJSON *v = cJSON_GetObjectItem(root, key);
    if (v && cJSON_IsBool(v)) return cJSON_IsTrue(v);
    return def;
}

static int json_get_int(cJSON *root, const char *key, int def) {
    cJSON *v = cJSON_GetObjectItem(root, key);
    if (v && cJSON_IsNumber(v)) return (int)v->valuedouble;
    return def;
}


VirtualThermostatPidAdapter::RuntimeState VirtualThermostatPidAdapter::loadRuntimeState() const {
    RuntimeState st;
    std::string raw;
    if (virtual_state_get(cfg_.id, raw) && !raw.empty()) {
        cJSON *root = cJSON_Parse(raw.c_str());
        if (root) {
            st.running = json_get_bool(root, "running", true);
            st.setpoint = json_get_float(root, "setpoint", cfg_.pid_setpoint);
            st.kp = json_get_float(root, "kp", cfg_.pid_kp);
            st.ki = json_get_float(root, "ki", cfg_.pid_ki);
            st.kd = json_get_float(root, "kd", cfg_.pid_kd);
            st.dt = (uint32_t)json_get_int(root, "dt", (int)cfg_.pid_dt_ms);
            st.out_min = (int16_t)json_get_int(root, "out_min", (int)cfg_.pid_out_min);
            st.out_max = (int16_t)json_get_int(root, "out_max", (int)cfg_.pid_out_max);
            st.direction = json_get_bool(root, "direction", cfg_.pid_direction);
            st.mode = json_get_bool(root, "mode", cfg_.pid_mode);
            st.tuner = json_get_bool(root, "tuner", cfg_.pid_tuner_enabled);
            st.tuner_type = json_get_int(root, "tuner_type", (int)cfg_.pid_tuner_type);
            st.tuner_state = json_get_int(root, "tuner_state", 0);
            cJSON_Delete(root);
        }
    }
    return st;
}

void VirtualThermostatPidAdapter::saveRuntimeState() const {
    cJSON *root = cJSON_CreateObject();
    if (!root) return;
    cJSON_AddBoolToObject(root, "running", st_.running);
    cJSON_AddNumberToObject(root, "setpoint", std::round(st_.setpoint * 100.0) / 100.0);
    cJSON_AddNumberToObject(root, "kp", std::round(st_.kp * 100.0) / 100.0);
    cJSON_AddNumberToObject(root, "ki", std::round(st_.ki * 100.0) / 100.0);
    cJSON_AddNumberToObject(root, "kd", std::round(st_.kd * 100.0) / 100.0);
    /* dt больше не настраивается через UI, но оставляем в JSON для совместимости */
    cJSON_AddNumberToObject(root, "dt", (double)cfg_.poll_interval_ms);
    cJSON_AddNumberToObject(root, "out_min", (double)st_.out_min);
    cJSON_AddNumberToObject(root, "out_max", (double)st_.out_max);
    cJSON_AddBoolToObject(root, "direction", st_.direction);
    cJSON_AddBoolToObject(root, "mode", st_.mode);
    cJSON_AddBoolToObject(root, "tuner", st_.tuner);
    cJSON_AddNumberToObject(root, "tuner_type", (double)st_.tuner_type);
    cJSON_AddNumberToObject(root, "tuner_state", (double)st_.tuner_state);
    char *str = cJSON_PrintUnformatted(root);
    cJSON_Delete(root);
    if (!str) return;
    std::string json(str);
    cJSON_free(str);
    esp_err_t e = virtual_state_set(cfg_.id, json, cfg_.persist);
    if (e != ESP_OK)
        ESP_LOGW(TAG, "%s: не удалось сохранить состояние PID-термостата (%s)",
                 cfg_.id.c_str(), esp_err_to_name(e));
}



bool VirtualThermostatPidAdapter::init(const SensorConfig &cfg) {
    online_ = false;
    initialized_ = false;
    stopping_.store(true);
    pulse_generation_.fetch_add(1);
    if (pulse_timer_) esp_timer_stop(pulse_timer_);
    pulse_end_us_.store(0);
    const bool pulse_was_active = pulse_active_.exchange(false);
    if (pulse_was_active && !cfg_.actuator_id.empty() && s_control_cb)
        s_control_cb(cfg_.actuator_id, 0);
    cfg_ = cfg;
    {
        std::lock_guard<std::mutex> lock(pulse_config_mutex_);
        pulse_actuator_id_ = cfg_.actuator_id;
    }
    if (!cfg_.actuator_id.empty() && !pulse_timer_) {
        esp_timer_create_args_t timer_args = {
            .callback = pulseTimerCallback,
            .arg = this,
            .dispatch_method = ESP_TIMER_TASK,
            .name = "pid_pulse",
            .skip_unhandled_events = true,
        };
        esp_err_t err = esp_timer_create(&timer_args, &pulse_timer_);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "%s: не удалось создать таймер импульса (%s)",
                     cfg_.id.c_str(), esp_err_to_name(err));
            if (s_control_cb) s_control_cb(cfg_.actuator_id, 0);
            return false;
        }
    }
    stopping_.store(false);
    output_ = 0;
    output_initialized_ = false;
    tuner1_configured_ = false;
    tuner2_configured_ = false;
    tuner_was_enabled_ = false;
    tuner_last_type_ = -1;
    tuner_last_state_ = -1;
    tuner_next_log_us_ = 0;

    /* Runtime-состояние берём из virtual_state; дефолты уже подставлены
       в loadRuntimeState() из cfg_.  Конфиг формы не перезаписывает runtime,
       чтобы изменения через API/LUI/автоматизации сохранялись. */
    st_ = loadRuntimeState();
    uint32_t dt_ms = cfg_.poll_interval_ms > 0 ? cfg_.poll_interval_ms : 1000;
    if (st_.dt != dt_ms) {
        st_.dt = dt_ms;
        saveRuntimeState();
    }

    ESP_LOGI(TAG, "%s: PID-термостат, setpoint=%.2f, Kp=%.2f Ki=%.2f Kd=%.2f, dt=%u, lim=%d..%d, dir=%d, mode=%d, tuner=%d%s",
             cfg_.id.c_str(), st_.setpoint, st_.kp, st_.ki, st_.kd, st_.dt,
             st_.out_min, st_.out_max, st_.direction ? 1 : 0, st_.mode ? 1 : 0, st_.tuner ? 1 : 0,
             st_.running ? "" : " (остановлен)");
    online_ = true;
    initialized_ = true;
    return true;
}


bool VirtualThermostatPidAdapter::readData(SensorDataMap &outData) {
    RuntimeState st = loadRuntimeState();
    st_ = st;

    /* dt всегда равен периоду опроса (poll_interval_ms) */
    uint32_t dt_ms = cfg_.poll_interval_ms > 0 ? cfg_.poll_interval_ms : 1000;
    if (st.dt != dt_ms) { st.dt = dt_ms; }

    float input = NAN;
    bool has_input = s_read_cb && !cfg_.sensor_id.empty() &&
                     s_read_cb(cfg_.sensor_id, cfg_.sensor_attr, input) &&
                     std::isfinite(input);

    int new_output = 0;

    if (!st.running || !has_input) {
        new_output = 0;
        st.tuner_state = 0;
        if (tuner_was_enabled_) {
            ESP_LOGI(TAG, "%s: автокалибровка прервана (нет входа/остановлен)", cfg_.id.c_str());
            tuner1_.reset(); tuner2_.reset();
            tuner1_configured_ = false; tuner2_configured_ = false;
            tuner_was_enabled_ = false;
            tuner_last_type_ = -1; tuner_last_state_ = -1; tuner_next_log_us_ = 0;
        }
    } else if (st.tuner) {
        bool tuner_restarting = (!tuner_was_enabled_ || st.tuner_type != tuner_last_type_);
        if (tuner_restarting) {
            tuner1_.reset(); tuner2_.reset();
            tuner1_configured_ = false; tuner2_configured_ = false;
            ESP_LOGI(TAG, "%s: запуск автокалибровки (метод=%s, dir=%s, limits=%d..%d, dt=%u ms)",
                     cfg_.id.c_str(),
                     st.tuner_type == 0 ? "PIDtuner реле" : "PIDtuner2 Cohen-Coon",
                     st.direction ? "REVERSE" : "NORMAL",
                     st.out_min, st.out_max, dt_ms);
        }
        if (st.tuner_type == 0) {
            if (!tuner1_configured_) {
                tuner1_.setParameters(st.direction,
                                      (int)std::round((st.out_min + st.out_max) / 2.0),
                                      10, (int)dt_ms, 0.5f, 5000, (int)dt_ms);
                tuner1_configured_ = true;
            }
            tuner1_.setInput(input); tuner1_.compute();
            new_output = tuner1_.getOutput();
            st.tuner_state = tuner1_.getState();
            uint8_t accuracy = tuner1_.getAccuracy();
            bool state_changed = (st.tuner_state != tuner_last_state_);
            bool periodic_log = (esp_timer_get_time() >= tuner_next_log_us_);
            if (tuner_restarting || state_changed || periodic_log) {
                ESP_LOGI(TAG, "%s: PIDtuner in=%.2f out=%d state=%d acc=%d",
                         cfg_.id.c_str(), input, new_output, st.tuner_state, accuracy);
                if (periodic_log) tuner_next_log_us_ = esp_timer_get_time() + 5000000ULL;
            } else {
                ESP_LOGD(TAG, "%s: PIDtuner in=%.2f out=%d state=%d acc=%d",
                         cfg_.id.c_str(), input, new_output, st.tuner_state, accuracy);
            }
            if (st.tuner_state == 3 && accuracy >= 90) {
                st.kp = tuner1_.getPID_p();
                st.ki = tuner1_.getPID_i();
                st.kd = tuner1_.getPID_d();
                st.tuner = false;
                ESP_LOGI(TAG, "%s: автокалибровка (PIDtuner) завершена Kp=%.4f Ki=%.4f Kd=%.4f (acc=%d)",
                         cfg_.id.c_str(), st.kp, st.ki, st.kd, accuracy);
            }
        } else {
            if (!tuner2_configured_) {
                tuner2_.setParameters(st.direction,
                                      (int)std::round((st.out_min + st.out_max) / 2.0),
                                      (int)std::round(st.out_max),
                                      30000, 0.5f, (unsigned int)dt_ms);
                tuner2_configured_ = true;
            }
            tuner2_.setInput(input); tuner2_.compute();
            new_output = tuner2_.getOutput();
            st.tuner_state = tuner2_.getState();
            bool state_changed = (st.tuner_state != tuner_last_state_);
            bool periodic_log = (esp_timer_get_time() >= tuner_next_log_us_);
            if (tuner_restarting || state_changed || periodic_log) {
                ESP_LOGI(TAG, "%s: PIDtuner2 in=%.2f out=%d state=%d",
                         cfg_.id.c_str(), input, new_output, st.tuner_state);
                if (periodic_log) tuner_next_log_us_ = esp_timer_get_time() + 5000000ULL;
            } else {
                ESP_LOGD(TAG, "%s: PIDtuner2 in=%.2f out=%d state=%d",
                         cfg_.id.c_str(), input, new_output, st.tuner_state);
            }
            if (st.tuner_state == 7) {
                st.kp = tuner2_.getPID_p();
                st.ki = tuner2_.getPID_i();
                st.kd = tuner2_.getPID_d();
                st.tuner = false;
                ESP_LOGI(TAG, "%s: автокалибровка (Cohen-Coon) завершена Kp=%.4f Ki=%.4f Kd=%.4f",
                         cfg_.id.c_str(), st.kp, st.ki, st.kd);
            }
        }
        tuner_was_enabled_ = true;
        tuner_last_type_ = st.tuner_type;
        tuner_last_state_ = st.tuner_state;
    } else {
        if (tuner_was_enabled_) {
            ESP_LOGI(TAG, "%s: автокалибровка отключена, переход в обычный PID", cfg_.id.c_str());
            tuner1_.reset(); tuner2_.reset();
            tuner1_configured_ = false; tuner2_configured_ = false;
            tuner_was_enabled_ = false;
            tuner_last_type_ = -1; tuner_last_state_ = -1; tuner_next_log_us_ = 0;
        }
        /* Обычный PID-режим: пересчёт на каждый poll */
        pid_.setDirection(st.direction ? REVERSE : NORMAL);
        pid_.setMode(st.mode ? ON_RATE : ON_ERROR);
        pid_.setLimits(st.out_min, st.out_max);
        pid_.setDt(dt_ms);
        pid_.Kp = st.kp; pid_.Ki = st.ki; pid_.Kd = st.kd;
        pid_.setpoint = st.setpoint; pid_.input = input;
        new_output = pid_.getResult();
        st.tuner_state = 0;
    }

    /* Ограничиваем выход лимитами и приводим к int */
    new_output = std::clamp(new_output, (int)st.out_min, (int)st.out_max);

    st_ = st;
    saveRuntimeState();

    /* Управление реле пропорционально выходу PID за период опроса */
    if (s_control_cb) {
        if (cfg_.actuator_id.empty()) {
            /* actuator не задан — просто запоминаем выход для телеметрии */
            output_ = new_output;
            output_initialized_ = true;
        } else {
            if (new_output <= 0) {
                if (pulse_timer_) esp_timer_stop(pulse_timer_);
                if (pulse_active_.load()) {
                    if (s_pulse_control_cb && s_pulse_control_cb(cfg_.actuator_id, 0)) {
                        pulse_active_.store(false);
                        pulse_end_us_.store(0);
                    } else {
                        pulse_end_us_.store(esp_timer_get_time() + PULSE_OFF_RETRY_US);
                        if (pulse_timer_) esp_timer_start_once(pulse_timer_, PULSE_OFF_RETRY_US);
                        ESP_LOGW(TAG, "%s: не удалось выключить выход %s",
                                 cfg_.id.c_str(), cfg_.actuator_id.c_str());
                    }
                } else {
                    pulse_end_us_.store(0);
                }
                output_ = 0;
                output_initialized_ = true;
            } else {
                const int64_t pulse_us = std::min<int64_t>(
                    static_cast<int64_t>(new_output) * dt_ms * 10,
                    static_cast<int64_t>(dt_ms) * 1000);
                if (!pulse_timer_) {
                    ESP_LOGW(TAG, "%s: таймер PID-импульса отсутствует", cfg_.id.c_str());
                    output_ = 0;
                    output_initialized_ = true;
                } else if (!pulse_active_.load() && s_pulse_control_cb &&
                    s_pulse_control_cb(cfg_.actuator_id, 1)) {
                    pulse_active_.store(true);
                }
                if (pulse_active_.load()) {
                    pulse_end_us_.store(esp_timer_get_time() + pulse_us);
                    bool timer_started = true;
                    if (pulse_timer_) {
                        esp_timer_stop(pulse_timer_);
                        esp_err_t err = esp_timer_start_once(pulse_timer_, pulse_us);
                        if (err != ESP_OK) {
                            ESP_LOGW(TAG, "%s: не удалось запустить таймер импульса (%s)",
                                     cfg_.id.c_str(), esp_err_to_name(err));
                            if (s_pulse_control_cb && s_pulse_control_cb(cfg_.actuator_id, 0)) {
                                pulse_active_.store(false);
                                pulse_end_us_.store(0);
                            } else {
                                pulse_end_us_.store(esp_timer_get_time() + PULSE_OFF_RETRY_US);
                                esp_timer_start_once(pulse_timer_, PULSE_OFF_RETRY_US);
                            }
                            timer_started = false;
                        }
                    }
                    output_ = timer_started ? new_output : 0;
                    output_initialized_ = true;
                } else if (!pulse_active_.load()) {
                    ESP_LOGW(TAG, "%s: не удалось включить выход %s",
                             cfg_.id.c_str(), cfg_.actuator_id.c_str());
                }
            }
        }
    }

    if (has_input) outData["temperature"] = input;
    outData["setpoint"] = st.setpoint;
    outData["output"] = (float)new_output;
    outData["state"] = (float)(new_output != 0 ? 1 : 0);
    outData["running"] = st.running ? 1.0f : 0.0f;
    outData["kp"] = st.kp;
    outData["ki"] = st.ki;
    outData["kd"] = st.kd;
    outData["tuner"] = st.tuner ? 1.0f : 0.0f;
    outData["tuner_state"] = (float)st.tuner_state;
    online_ = true;
    return true;
}

bool VirtualThermostatPidAdapter::setControl(int value) {
    RuntimeState st = loadRuntimeState();
    bool new_running = value ? true : false;
    if (st.running == new_running) return true;
    st.running = new_running;
    st_ = st;
    saveRuntimeState();
    if (!new_running) {
        output_ = 0;
        output_initialized_ = false;
        pulse_end_us_.store(0);
        if (pulse_timer_) esp_timer_stop(pulse_timer_);
        if (pulse_active_.load()) {
            if (s_pulse_control_cb && !cfg_.actuator_id.empty() &&
                s_pulse_control_cb(cfg_.actuator_id, 0)) {
                pulse_active_.store(false);
                pulse_end_us_.store(0);
            } else {
                pulse_end_us_.store(esp_timer_get_time() + PULSE_OFF_RETRY_US);
                if (pulse_timer_) esp_timer_start_once(pulse_timer_, PULSE_OFF_RETRY_US);
                ESP_LOGW(TAG, "%s: не удалось выключить выход %s при остановке PID",
                         cfg_.id.c_str(), cfg_.actuator_id.c_str());
            }
        }
    }
    ESP_LOGI(TAG, "%s: %s", cfg_.id.c_str(), st.running ? "запущен" : "остановлен");
    return true;
}

#ifndef VIRTUAL_THERMOSTAT_PID_H
#define VIRTUAL_THERMOSTAT_PID_H

/* Виртуальный PID-термостат (driver="virtual", type="THERMOSTAT_PID").
   Читает входной сигнал (температуру) из другого элемента (sensor_id),
   управляет выходом (actuator_id) алгоритмом PID (GyverPID) с периодом dt.
   Поддерживает несколько независимых экземпляров по ID.
   Управление: старт/стоп, изменение setpoint/Kp/Ki/Kd/лимитов/направления/режима,
   включение автокалибровки коэффициентов (PIDtuner / PIDtuner2).
   Состояние хранится в virtual_state (RAM + NVS при persist=true).
   Выход — относительная мощность 0..100 (по умолчанию лимиты 0 и 100). */

#include "sensor_abstraction.h"
#include "app_config.h"
#include "gyverpid/GyverPID.h"
#include "gyverpid/PIDtuner.h"
#include "gyverpid/PIDtuner2.h"
#include "esp_timer.h"
#include <atomic>
#include <functional>
#include <mutex>
#include <string>

using VirtualPidReadCb = std::function<bool(const std::string &sensor_id, const std::string &sensor_attr, float &out)>;
using VirtualPidControlCb = std::function<bool(const std::string &actuator_id, int value)>; /* 0..100 */
using VirtualPidPulseControlCb = std::function<bool(const std::string &actuator_id, int value)>;
using VirtualPidPulseOffCb = std::function<bool(const std::string &actuator_id, const std::function<bool()> &should_turn_off)>;

void virtual_pid_set_callbacks(VirtualPidReadCb read_cb, VirtualPidControlCb control_cb,
                               VirtualPidPulseControlCb pulse_control_cb,
                               VirtualPidPulseOffCb pulse_off_cb);

class VirtualThermostatPidAdapter : public GenericSensor {
public:
    ~VirtualThermostatPidAdapter() override;
    bool init(const SensorConfig &cfg) override;
    bool readData(SensorDataMap &outData) override;
    bool isControllable() const override { return true; }
    bool setControl(int value) override;
    void shutdown() override;
    void waitForShutdown() override;
    std::string id() const override { return cfg_.id; }
    uint32_t intervalMs() const override { return cfg_.poll_interval_ms; }
    bool isOnline() const override { return online_; }
    bool isInitialized() const override { return initialized_; }

    /* Глобальные callbacks чтения/управления для всех PID-термостатов.
       Public, чтобы функция virtual_pid_set_callbacks могла их установить. */
    static VirtualPidReadCb s_read_cb;
    static VirtualPidControlCb s_control_cb;
    static VirtualPidPulseControlCb s_pulse_control_cb;
    static VirtualPidPulseOffCb s_pulse_off_cb;

private:
    static void pulseTimerCallback(void *arg);

    SensorConfig cfg_;
    int output_ = 0;                 /* текущий выход PID, 0..100 */
    bool output_initialized_ = false;
    bool online_ = false;
    bool initialized_ = false;
    std::atomic<bool> pulse_active_{false};
    std::atomic<bool> stopping_{false};
    std::atomic<uint32_t> pulse_generation_{0};
    std::atomic<int64_t> pulse_end_us_{0};
    std::mutex pulse_config_mutex_;
    std::string pulse_actuator_id_;
    esp_timer_handle_t pulse_timer_ = nullptr;

    GyverPID pid_;                   /* экземпляр PID для этого термостата */
    gyverpid::PIDtuner tuner1_;        /* экземпляр тюнера реле для автокалибровки */
    gyverpid::PIDtuner2 tuner2_;     /* экземпляр тюнера Cohen-Coon */
    bool tuner1_configured_ = false;
    bool tuner2_configured_ = false;

    /* Отслеживание переходов автокалибровки. Тюнеры хранят внутреннее
       состояние конечного автомата; при повторном включении или смене
       типа тюнера их нужно сбрасывать, иначе старые данные портят расчёт. */
    bool tuner_was_enabled_ = false;
    int tuner_last_type_ = -1;
    int tuner_last_state_ = -1;
    int64_t tuner_next_log_us_ = 0;

    struct RuntimeState {
        bool running = true;
        float setpoint = 22.0f;
        float kp = 10.0f;
        float ki = 0.02f;
        float kd = 8.0f;
        uint32_t dt = 1000;          /* мс, устарело: используется poll_interval_ms */
        int16_t out_min = 0;
        int16_t out_max = 100;
        bool direction = false;      /* 0=NORMAL, 1=REVERSE */
        bool mode = false;           /* 0=ON_ERROR, 1=ON_RATE */
        bool tuner = false;          /* автокалибровка */
        int tuner_type = 0;          /* 0=PIDtuner, 1=PIDtuner2 */
        int tuner_state = 0;         /* внутренний этап тюнера для телеметрии */
    } st_;

    RuntimeState loadRuntimeState() const;
    void saveRuntimeState() const;
};

#endif

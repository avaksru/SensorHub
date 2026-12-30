#ifndef THERMOSTAT_HYSTERESIS_H
#define THERMOSTAT_HYSTERESIS_H

#include "sensor_abstraction.h"
#include "app_config.h"
#include <functional>
#include <string>

/* Виртуальный термостат с гистерезисом (driver="virtual", type="THERMOSTAT_H").
   Читает температуру из другого элемента (sensor_id), управляет выходом
   (actuator_id) по алгоритму гистерезиса вокруг target_temp ± hysteresis.
   Поддерживает управление: старт/стоп и изменение target/hysteresis
   через virtual_state, POST /api/thermostat и Lua thermostat_set().
   Значения хранит компонент virtual_state (RAM + NVS). */

/* Callback для чтения температуры из другого элемента.
   sensor_id — ID датчика, sensor_attr — конкретный атрибут (например "temperature").
   Возвращает true и пишет значение в out, если элемент и атрибут найдены. */
using VirtualThermostatReadCb = std::function<bool(const std::string &sensor_id, const std::string &sensor_attr, float &out)>;

/* Callback для управления выходом (PIN или виртуальный SWITCH).
   value: 1 = вкл, 0 = выкл. */
using VirtualThermostatControlCb = std::function<bool(const std::string &actuator_id, const std::string &actuator_attr, int value)>;

/* Установить callbacks для всех термостатов. Вызывается из SensorManager. */
void virtual_thermostat_set_callbacks(VirtualThermostatReadCb read_cb,
                                      VirtualThermostatControlCb control_cb);

class VirtualThermostatAdapter : public GenericSensor {
public:
    bool init(const SensorConfig &cfg) override;
    bool readData(SensorDataMap &outData) override;
    bool isControllable() const override { return true; }
    bool setControl(int value) override;
    std::string id() const override { return cfg_.id; }
    uint32_t intervalMs() const override { return cfg_.poll_interval_ms; }
    bool isOnline() const override { return online_; }
    bool isInitialized() const override { return initialized_; }
private:
    SensorConfig cfg_;
    int output_state_ = 0; /* текущее состояние выхода: 0 = выкл, 1 = вкл */
    bool output_initialized_ = false;
    bool online_ = false;
    bool initialized_ = false;

    struct RuntimeState {
        float target = 0.0f;
        float hysteresis = 1.0f;
        bool running = true;
    };
    RuntimeState loadRuntimeState() const;
    void saveRuntimeState(const RuntimeState &st) const;
};

#endif

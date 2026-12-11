#ifndef WEATHER_THERMOSTAT_H
#define WEATHER_THERMOSTAT_H

#include "sensor_abstraction.h"
#include "app_config.h"
#include <functional>
#include <string>

/* Погодозависимый виртуальный термостат (driver="virtual", type="THERMOSTAT_W").
   Рассчитывает температуру теплоносителя по эквитермической кривой:

       T_supply = T_setpoint + curve*(T_setpoint - T_outdoor) + factor*(T_setpoint - T_room)

   T_setpoint  — заданная температура в помещении (опционально, из виртуального INPUT).
   T_outdoor   — уличная температура (обязательно).
   T_room      — комнатная температура (опционально).
   curve       — величина эквитермической кривой (0.1..5.0).
   factor      — коэффициент влияния разности заданной и комнатной температур (0..10).

   Термостат не управляет оборудованием, а только публикует рассчитанную
   температуру теплоносителя и параметры в телеметрию.
   Поддерживает runtime-управление: running, curve, factor. */

/* Callback для чтения температуры из другого элемента.
   sensor_id — ID датчика, sensor_attr — конкретный атрибут (например "temperature").
   Возвращает true и пишет значение в out, если элемент и атрибут найдены. */
using WeatherThermostatReadCb = std::function<bool(const std::string &sensor_id, const std::string &sensor_attr, float &out)>;

class VirtualWeatherThermostatAdapter : public GenericSensor {
public:
    bool init(const SensorConfig &cfg) override;
    bool readData(SensorDataMap &outData) override;
    bool isControllable() const override { return true; }
    bool setControl(int value) override;
    std::string id() const override { return cfg_.id; }
    uint32_t intervalMs() const override { return cfg_.poll_interval_ms; }
    bool isOnline() const override { return online_; }
    bool isInitialized() const override { return initialized_; }

    /* Установить callback для чтения температур из телеметрии других элементов.
       Вызывается из SensorManager один раз. */
    static void setReadCallback(WeatherThermostatReadCb read_cb);

private:
    SensorConfig cfg_;
    bool online_ = false;
    bool initialized_ = false;

    struct RuntimeState {
        bool running = true;
        float curve = 1.0f;
        float factor = 1.0f;
    };

    RuntimeState loadRuntimeState() const;
    void saveRuntimeState(const RuntimeState &st) const;
    float readSensor(const std::string &id, const std::string &attr) const;

    static WeatherThermostatReadCb s_read_cb;
};

#endif

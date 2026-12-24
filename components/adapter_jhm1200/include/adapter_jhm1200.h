#ifndef ADAPTER_JHM1200_H
#define ADAPTER_JHM1200_H

#include "sensor_abstraction.h"
#include "app_config.h"
#include <string>

/* Датчик давления JHM1200 (KY-3V3-IIC-16Bar) на произвольных GPIO.
   В отличие от других I2C-датчиков, здесь используется software/bit-bang I2C,
   чтобы можно было назначить любые пины из конфигурации (sda_gpio/scl_gpio).
   Адаптер возвращает атрибуты:
     - pressure        — давление в единицах max_val (по умолчанию бар);
     - pressure_raw    — сырой 24-битный код АЦП;
     - temperature     — температура, °C;
     - temperature_raw — сырое 16-битное значение.
   Дополнительные параметры задаются в SensorConfig:
     - zero_offset — сырой код нулевого давления;
     - max_val     — диапазон датчика (например, 16 бар);
     - raw_mode    — при true pressure = pressure_raw (как в IoTManager JHM1200p rawData=1);
     - i2c_speed_hz — период такта software-I2C в кГц (не частота шины!). */
class Jhm1200Adapter : public GenericSensor {
public:
    bool init(const SensorConfig &cfg) override;
    bool readData(SensorDataMap &outData) override;
    std::string id() const override { return cfg_.id; }
    uint32_t intervalMs() const override { return cfg_.poll_interval_ms; }
    bool isOnline() const override { return online_; }
    bool isInitialized() const override { return initialized_; }
private:
    void cleanup();
    SensorConfig cfg_;
    bool online_ = false;
    bool initialized_ = false;
};

#endif

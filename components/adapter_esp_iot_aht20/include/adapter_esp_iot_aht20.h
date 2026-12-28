#ifndef ADAPTER_ESP_IOT_AHT20_H
#define ADAPTER_ESP_IOT_AHT20_H

#include "sensor_abstraction.h"
#include "app_config.h"
#include "aht20.h"
#include "bus_i2c.h"

class EspIotAht20Adapter : public GenericSensor {
public:
    ~EspIotAht20Adapter() override;
    bool init(const SensorConfig &cfg) override;
    bool readData(SensorDataMap &outData) override;
    std::string id() const override { return cfg_.id; }
    uint32_t intervalMs() const override { return cfg_.poll_interval_ms; }
    bool isOnline() const override { return online_; }
    bool isInitialized() const override { return initialized_; }
private:
    SensorConfig cfg_;
    aht20_dev_handle_t dev_ = nullptr;
    bool online_ = false;
    bool initialized_ = false;
};

#endif

#pragma once

#include "sensor_abstraction.h"
#include <mutex>

class RgbLedAdapter final : public GenericSensor {
public:
    ~RgbLedAdapter() override;
    bool init(const SensorConfig &cfg) override;
    bool readData(SensorDataMap &outData) override;
    bool readTextData(SensorTextDataMap &outData) override;
    std::string id() const override { return cfg_.id; }
    uint32_t intervalMs() const override { return cfg_.poll_interval_ms; }
    bool isOnline() const override { return initialized_; }
    bool isInitialized() const override { return initialized_; }
    bool isControllable() const override { return true; }
    bool setControl(int value) override;
    bool setRgbControl(bool powerSet, bool power, bool brightnessSet, float brightness,
                       bool colorSet, uint8_t red, uint8_t green, uint8_t blue);
private:
    SensorConfig cfg_;
    bool initialized_ = false;
    bool power_ = false;
    float brightness_ = 100.0f;
    uint8_t red_ = 255, green_ = 255, blue_ = 255;
    int pwm_channels_[3] = {-1, -1, -1};
    int pwm_timer_ = -1, pwm_bits_ = 0;
    void *rmt_channel_ = nullptr;
    void *rmt_encoder_ = nullptr;
    uint8_t *ws_frame_ = nullptr;
    std::mutex state_mutex_;
    bool apply();
    void releaseHardware();
};

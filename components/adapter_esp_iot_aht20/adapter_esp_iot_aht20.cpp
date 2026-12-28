#include "adapter_esp_iot_aht20.h"
#include "esp_log.h"

EspIotAht20Adapter::~EspIotAht20Adapter() {
    if (dev_) aht20_del_sensor(dev_);
}

bool EspIotAht20Adapter::init(const SensorConfig &cfg) {
    /* Идемпотентность: чистим старое состояние перед повторной инициализацией */
    if (dev_) {
        aht20_del_sensor(dev_);
    }
    online_ = false;
    initialized_ = false;

    cfg_ = cfg;
    const BusDescriptor *bus = bus_i2c_ensure(cfg);
    if (!bus) return false;
    aht20_i2c_config_t conf = { .bus_inst = bus->handle, .i2c_addr = cfg.i2c_addr };
    if (aht20_new_sensor(&conf, &dev_) != ESP_OK) {
        dev_ = nullptr;
        online_ = false;
        initialized_ = false;
        return false;
    }
    online_ = true;
    initialized_ = true;
    return true;
}

bool EspIotAht20Adapter::readData(SensorDataMap &outData) {
    if (!dev_) return false;
    uint32_t raw_t=0, raw_h=0;
    float t=0, h=0;
    if (aht20_read_temperature_humidity(dev_, &raw_t, &t, &raw_h, &h) != ESP_OK) { online_=false; return false; }
    outData["temperature"] = t;
    outData["humidity"] = h;
    online_ = true;
    return true;
}

#include "adapter_jhm1200.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "driver/gpio.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <cmath>
#include <algorithm>
#include <new>

static const char *TAG = "jhm1200";

/* JHM1200 device address (7-bit) */
static constexpr uint8_t JHM1200_ADDR = 0x78;


/* Software I2C bit-bang helper.
   Holds its own SDA/SCL pins so multiple sensors can live on different GPIO pairs. */
class Jhm1200I2c {
public:
    Jhm1200I2c(int sda, int scl, uint32_t period_us = 2)
        : sda_pin_(sda), scl_pin_(scl), half_period_us_(std::max((uint32_t)1, period_us / 2)) {}

    bool begin() {
        if (sda_pin_ < 0 || scl_pin_ < 0) return false;
        gpio_reset_pin((gpio_num_t)sda_pin_);
        gpio_reset_pin((gpio_num_t)scl_pin_);
        setSdaIn();
        setSclHigh();
        return true;
    }

    void end() {
        if (sda_pin_ >= 0) gpio_reset_pin((gpio_num_t)sda_pin_);
        if (scl_pin_ >= 0) gpio_reset_pin((gpio_num_t)scl_pin_);
    }

    bool readMeasurement(uint32_t &press_raw, uint16_t &temp_raw, uint8_t addr = JHM1200_ADDR) {
        uint8_t buffer[6] = {0};
        buffer[0] = 0xAC;
        if (write(addr << 1, buffer, 1) != 0) return false;

        /* Wait for conversion; datasheet recommends ~5 ms, use 10 ms safety margin */
        delayUs(10000);
        while (isBusy(addr)) {
            delayUs(1000);
        }

        if (read(addr << 1, buffer, 6) != 0) return false;

        press_raw = ((uint32_t)buffer[1] << 16) | ((uint32_t)buffer[2] << 8) | buffer[3];
        temp_raw = ((uint16_t)buffer[4] << 8) | buffer[5];
        return true;
    }

private:
    int sda_pin_;
    int scl_pin_;
    uint32_t half_period_us_;

    bool isBusy(uint8_t addr) {
        uint8_t status = 0;
        read(addr << 1, &status, 1);
        return (status >> 5) & 0x01;
    }

    void delayUs(uint32_t us) {
        if (us == 0) return;
        esp_rom_delay_us(us);
    }

    void setSdaHigh() {
        gpio_set_direction((gpio_num_t)sda_pin_, GPIO_MODE_INPUT);
    }
    void setSdaLow() {
        gpio_set_direction((gpio_num_t)sda_pin_, GPIO_MODE_OUTPUT);
        gpio_set_level((gpio_num_t)sda_pin_, 0);
    }
    void setSclHigh() {
        gpio_set_direction((gpio_num_t)scl_pin_, GPIO_MODE_INPUT);
    }
    void setSclLow() {
        gpio_set_direction((gpio_num_t)scl_pin_, GPIO_MODE_OUTPUT);
        gpio_set_level((gpio_num_t)scl_pin_, 0);
    }
    void setSdaIn() {
        gpio_set_direction((gpio_num_t)sda_pin_, GPIO_MODE_INPUT);
    }
    bool readSda() {
        return gpio_get_level((gpio_num_t)sda_pin_) != 0;
    }

    void start() {
        setSdaHigh();
        delayUs(half_period_us_);
        setSclHigh();
        delayUs(half_period_us_);
        setSdaLow();
        delayUs(half_period_us_);
        setSclLow();
        delayUs(half_period_us_);
    }

    void stop() {
        setSdaLow();
        delayUs(half_period_us_);
        setSclHigh();
        delayUs(half_period_us_);
        setSdaHigh();
        delayUs(half_period_us_);
    }

    bool checkAck() {
        bool ack;
        setSdaIn();
        delayUs(half_period_us_);
        setSclHigh();
        delayUs(half_period_us_);
        ack = !readSda();  /* ACK = SDA low */
        setSclLow();
        delayUs(half_period_us_);
        return ack;
    }

    void sendAck() {
        setSdaLow();
        delayUs(half_period_us_);
        setSclHigh();
        delayUs(half_period_us_);
        setSclLow();
        delayUs(half_period_us_);
    }

    void sendByte(uint8_t byte) {
        for (int i = 0; i < 8; i++) {
            if (byte & 0x80) setSdaHigh();
            else setSdaLow();
            byte <<= 1;
            delayUs(half_period_us_);
            setSclHigh();
            delayUs(half_period_us_);
            setSclLow();
            delayUs(half_period_us_);
        }
    }

    uint8_t receiveByte() {
        uint8_t tmp = 0;
        setSdaIn();
        for (int i = 0; i < 8; i++) {
            tmp <<= 1;
            setSclHigh();
            delayUs(half_period_us_);
            if (readSda()) tmp |= 1;
            setSclLow();
            delayUs(half_period_us_);
        }
        return tmp;
    }

    int write(uint8_t address, uint8_t *buf, uint8_t count) {
        address &= 0xFE;
        start();
        delayUs(half_period_us_);
        sendByte(address);
        if (!checkAck()) {
            stop();
            return 1;
        }
        while (count--) {
            sendByte(*buf);
            if (!checkAck()) {
                stop();
                return 2;
            }
            buf++;
        }
        stop();
        return 0;
    }

    int read(uint8_t address, uint8_t *buf, uint8_t count) {
        address |= 0x01;
        start();
        sendByte(address);
        if (!checkAck()) {
            stop();
            return 1;
        }
        delayUs(half_period_us_);
        while (count) {
            *buf = receiveByte();
            count--;
            if (count) sendAck();
            buf++;
        }
        stop();
        return 0;
    }
};


/* -------------------------------------------------------------------- */
/* Adapter implementation                                               */
/* -------------------------------------------------------------------- */

static Jhm1200I2c *s_i2c = nullptr;

void Jhm1200Adapter::cleanup() {
    if (s_i2c) {
        s_i2c->end();
        delete s_i2c;
        s_i2c = nullptr;
    }
    online_ = false;
    initialized_ = false;
}

bool Jhm1200Adapter::init(const SensorConfig &cfg) {
    cleanup();
    cfg_ = cfg;

    int sda = cfg_.sda_gpio;
    int scl = cfg_.scl_gpio;
    if (sda < 0 || scl < 0) {
        ESP_LOGW(TAG, "%s: не заданы SDA/SCL", cfg_.id.c_str());
        return false;
    }

    uint32_t period_us = 1000000 / std::max((uint32_t)1, cfg_.i2c_speed_hz);
    s_i2c = new (std::nothrow) Jhm1200I2c(sda, scl, period_us);
    if (!s_i2c || !s_i2c->begin()) {
        cleanup();
        ESP_LOGW(TAG, "%s: не удалось инициализировать software-I2C на GPIO %d/%d",
                 cfg_.id.c_str(), sda, scl);
        return false;
    }

    uint32_t press_raw = 0;
    uint16_t temp_raw = 0;
    if (!s_i2c->readMeasurement(press_raw, temp_raw, cfg_.i2c_addr ? cfg_.i2c_addr : JHM1200_ADDR)) {
        cleanup();
        ESP_LOGW(TAG, "%s: нет ответа JHM1200 (адрес 0x%02X)",
                 cfg_.id.c_str(), cfg_.i2c_addr ? cfg_.i2c_addr : JHM1200_ADDR);
        return false;
    }

    ESP_LOGI(TAG, "%s: JHM1200 инициализирован (SDA=%d SCL=%d) press_raw=%lu temp_raw=%u",
             cfg_.id.c_str(), sda, scl, (unsigned long)press_raw, (unsigned)temp_raw);
    online_ = true;
    initialized_ = true;
    return true;
}

bool Jhm1200Adapter::readData(SensorDataMap &outData) {
    if (!s_i2c) return false;

    uint32_t press_raw = 0;
    uint16_t temp_raw = 0;
    uint8_t addr = cfg_.i2c_addr ? cfg_.i2c_addr : JHM1200_ADDR;

    if (!s_i2c->readMeasurement(press_raw, temp_raw, addr)) {
        online_ = false;
        return false;
    }

    /* Temperature: same formula as IoTManager original:
       normalized = 1 - temp_raw / 65535
       T = normalized * 80 - 2  (°C) */
    float normalized_temp = 1.0f - (float)temp_raw / 65535.0f;
    float temperature = normalized_temp * 80.0f - 2.0f;

    outData["temperature_raw"] = (float)temp_raw;
    outData["temperature"] = temperature;
    outData["pressure_raw"] = (float)press_raw;

    if (cfg_.raw_mode) {
        outData["pressure"] = (float)press_raw;
    } else {
        /* Pressure: subtract zero offset, scale to max_val */
        uint32_t corrected = (press_raw > (uint32_t)cfg_.zero_offset)
                             ? (press_raw - (uint32_t)cfg_.zero_offset)
                             : 0;
        double scaled = (double)corrected / 16777216.0;
        double pressure = scaled * (double)std::max(1, cfg_.max_val);
        outData["pressure"] = (float)pressure;
    }

    online_ = true;
    return true;
}

